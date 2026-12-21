/**
 * @file trajectory_gles.cpp
 * @brief Render trajectory and map geometry into NV12 DMA-BUF planes using GLES.
 */
#include "trajectory_gles.h"

#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>

#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLES3/gl3.h>
#include <GLES2/gl2ext.h>
#include <drm/drm_fourcc.h>

namespace rtsp_preview
{
namespace
{

constexpr char kVertexShader[] = R"(#version 300 es
layout(location = 0) in vec2 position;
layout(location = 1) in vec3 color;
uniform vec2 size;
out vec3 yuv;
void main() {
    yuv = color;
    gl_Position = vec4(position * (2.0 / size) - 1.0, 0.0, 1.0);
}
)";

constexpr char kPointVertexShader[] = R"(#version 300 es
layout(location = 0) in vec3 position;
uniform mat4 clip_from_map;
uniform vec3 color;
out vec3 yuv;
void main() {
    yuv = color;
    gl_Position = clip_from_map * vec4(position, 1.0);
    gl_Position.y = -gl_Position.y;
    gl_PointSize = 1.0;
}
)";

constexpr char kFragmentShader[] = R"(#version 300 es
precision mediump float;
in vec3 yuv;
uniform int chroma;
out vec4 pixel;
void main() {
    pixel = chroma == 0 ? vec4(yuv.x, 0.0, 0.0, 1.0) : vec4(yuv.yz, 0.0, 1.0);
}
)";

void CheckGl(const char* operation)
{
    const GLenum error = glGetError();
    if (error != GL_NO_ERROR)
    {
        throw std::runtime_error(std::string(operation) + ": GL error " + std::to_string(error));
    }
}

GLuint Compile(GLenum type, const char* source)
{
    const GLuint shader = glCreateShader(type);
    glShaderSource(shader, 1, &source, nullptr);
    glCompileShader(shader);
    GLint compiled = GL_FALSE;
    glGetShaderiv(shader, GL_COMPILE_STATUS, &compiled);
    if (compiled == GL_TRUE)
        return shader;
    std::array<char, 1024> log{};
    glGetShaderInfoLog(shader, log.size(), nullptr, log.data());
    glDeleteShader(shader);
    throw std::runtime_error(std::string("trajectory shader: ") + log.data());
}

void Link(GLuint program, const char* vertex_source)
{
    for (const auto& [type, source] :
        {std::pair<GLenum, const char*>{GL_VERTEX_SHADER, vertex_source},
            std::pair<GLenum, const char*>{GL_FRAGMENT_SHADER, kFragmentShader}})
    {
        const auto shader = Compile(type, source);
        glAttachShader(program, shader);
        glDeleteShader(shader);
    }
    glLinkProgram(program);
    GLint linked = GL_FALSE;
    glGetProgramiv(program, GL_LINK_STATUS, &linked);
    if (linked != GL_TRUE)
    {
        std::array<char, 1024> log{};
        glGetProgramInfoLog(program, log.size(), nullptr, log.data());
        throw std::runtime_error(std::string("trajectory GLES program: ") + log.data());
    }
}

// ROS may dispatch consecutive image callbacks on different executor threads.
class CurrentContext
{
public:
    CurrentContext(EGLDisplay display, EGLSurface surface, EGLContext context) : display_(display)
    {
        if (eglMakeCurrent(display, surface, surface, context) != EGL_TRUE)
        {
            throw std::runtime_error("cannot bind the trajectory EGL context");
        }
    }

    ~CurrentContext()
    {
        (void)eglMakeCurrent(display_, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
    }

    CurrentContext(const CurrentContext&) = delete;
    CurrentContext& operator=(const CurrentContext&) = delete;

private:
    EGLDisplay display_;
};

}  // namespace

void TrajectoryMesh::Quad(Vertex a, Vertex b, Vertex c, Vertex d)
{
    vertices_.insert(vertices_.end(), {a, b, c, c, b, d});
}

void TrajectoryMesh::Rectangle(float x, float y, float width, float height, YuvColor color)
{
    const std::array<std::uint8_t, 4> c{color.y, color.u, color.v, 0};
    Quad({x, y, c}, {x + width, y, c}, {x, y + height, c}, {x + width, y + height, c});
}

void TrajectoryMesh::Line(float x1, float y1, float x2, float y2, float width, YuvColor color)
{
    const float length = std::hypot(x2 - x1, y2 - y1);
    if (length < 0.5F)
    {
        Rectangle(x1 - width * 0.5F, y1 - width * 0.5F, width, width, color);
        return;
    }
    const float scale = width * 0.5F / length;
    const float dx = -(y2 - y1) * scale;
    const float dy = (x2 - x1) * scale;
    const std::array<std::uint8_t, 4> c{color.y, color.u, color.v, 0};
    Quad(
        {x1 + dx, y1 + dy, c}, {x1 - dx, y1 - dy, c}, {x2 + dx, y2 + dy, c}, {x2 - dx, y2 - dy, c});
}

class TrajectoryGles::Implementation
{
public:
    Implementation(int fd, int width, int height, int stride, int chroma_offset)
        : width_(width), height_(height)
    {
        try
        {
            InitializeContext();
            CurrentContext current(display_, surface_, context_);
            InitializeProgram();
            ImportPlanes(fd, stride, chroma_offset);
        }
        catch (...)
        {
            Release();
            throw;
        }
    }

    ~Implementation() { Release(); }

    void SetStaticPoints(const std::vector<float>& xyz)
    {
        CurrentContext current(display_, surface_, context_);
        InitializeCloudProgram();
        static_count_ = UploadPoints(kStaticPoints, xyz, GL_STATIC_DRAW);
    }

    void Draw(const TrajectoryMesh& mesh, YuvColor background, const TrajectoryCloudView* clouds)
    {
        CurrentContext current(display_, surface_, context_);
        if (clouds && clouds->live_points)
        {
            InitializeCloudProgram();
            live_count_ = UploadPoints(kLivePoints, *clouds->live_points, GL_STREAM_DRAW);
        }
        glBindBuffer(GL_ARRAY_BUFFER, buffer_);
        glBufferData(GL_ARRAY_BUFFER, mesh.vertices_.size() * sizeof(TrajectoryMesh::Vertex),
            mesh.vertices_.data(), GL_STREAM_DRAW);
        for (int plane = 0; plane < 2; ++plane)
        {
            glBindFramebuffer(GL_FRAMEBUFFER, frames_[plane]);
            glViewport(0, 0, width_ >> plane, height_ >> plane);
            if (plane == 0)
            {
                glClearColor(background.y / 255.0F, 0.0F, 0.0F, 1.0F);
            }
            else
            {
                glClearColor(background.u / 255.0F, background.v / 255.0F, 0.0F, 1.0F);
            }
            glClear(GL_COLOR_BUFFER_BIT);
            if (clouds && cloud_program_)
            {
                glUseProgram(cloud_program_);
                glUniformMatrix4fv(cloud_matrix_, 1, GL_FALSE, clouds->clip_from_map_points.data());
                glUniform1i(cloud_chroma_, plane);
                if (clouds->show_map)
                {
                    DrawPoints(kStaticPoints, static_count_, clouds->map_color);
                }
                if (clouds->show_live)
                {
                    glUniformMatrix4fv(cloud_matrix_, 1, GL_FALSE, clouds->clip_from_live.data());
                    DrawPoints(kLivePoints, live_count_, clouds->live_color);
                }
            }
            glUseProgram(program_);
            glBindVertexArray(vao_);
            glUniform1i(chroma_, plane);
            glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(mesh.vertices_.size()));
        }
        // V2D reads the same DMA-BUF immediately after drawing.
        glFinish();
        CheckGl("drawing the trajectory DMA-BUF");
    }

    const std::string& Renderer() const { return renderer_; }

private:
    enum PointBuffer
    {
        kStaticPoints,
        kLivePoints
    };

    void InitializeCloudProgram()
    {
        if (cloud_program_)
            return;
        const GLuint program = glCreateProgram();
        try
        {
            Link(program, kPointVertexShader);
            glGenVertexArrays(cloud_vaos_.size(), cloud_vaos_.data());
            glGenBuffers(cloud_buffers_.size(), cloud_buffers_.data());
            for (std::size_t index = 0; index < cloud_buffers_.size(); ++index)
            {
                glBindVertexArray(cloud_vaos_[index]);
                glBindBuffer(GL_ARRAY_BUFFER, cloud_buffers_[index]);
                glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 0, nullptr);
                glEnableVertexAttribArray(0);
            }
            cloud_matrix_ = glGetUniformLocation(program, "clip_from_map");
            cloud_color_ = glGetUniformLocation(program, "color");
            cloud_chroma_ = glGetUniformLocation(program, "chroma");
            CheckGl("initializing navigation cloud buffers");
            cloud_program_ = program;
        }
        catch (...)
        {
            glDeleteBuffers(cloud_buffers_.size(), cloud_buffers_.data());
            glDeleteVertexArrays(cloud_vaos_.size(), cloud_vaos_.data());
            cloud_buffers_.fill(0);
            cloud_vaos_.fill(0);
            glDeleteProgram(program);
            throw;
        }
    }

    GLsizei UploadPoints(PointBuffer target, const std::vector<float>& xyz, GLenum usage)
    {
        constexpr std::size_t kCoordinates = 3;
        if (xyz.size() % kCoordinates != 0 ||
            xyz.size() / kCoordinates >
                static_cast<std::size_t>(std::numeric_limits<GLsizei>::max()) ||
            xyz.size() >
                static_cast<std::size_t>(std::numeric_limits<GLsizeiptr>::max()) / sizeof(float))
        {
            throw std::invalid_argument("navigation point buffer requires complete XYZ triples");
        }
        if (!xyz.empty())
        {
            glBindBuffer(GL_ARRAY_BUFFER, cloud_buffers_[target]);
            glBufferData(GL_ARRAY_BUFFER, xyz.size() * sizeof(float), xyz.data(), usage);
            CheckGl("uploading navigation points");
        }
        return static_cast<GLsizei>(xyz.size() / kCoordinates);
    }

    void DrawPoints(PointBuffer target, GLsizei count, YuvColor color)
    {
        if (count == 0)
            return;
        glBindVertexArray(cloud_vaos_[target]);
        glUniform3f(cloud_color_, color.y / 255.0F, color.u / 255.0F, color.v / 255.0F);
        glDrawArrays(GL_POINTS, 0, count);
    }

    void InitializeContext()
    {
        const auto query =
            reinterpret_cast<PFNEGLQUERYDEVICESEXTPROC>(eglGetProcAddress("eglQueryDevicesEXT"));
        const auto platform = reinterpret_cast<PFNEGLGETPLATFORMDISPLAYEXTPROC>(
            eglGetProcAddress("eglGetPlatformDisplayEXT"));
        std::array<EGLDeviceEXT, 8> devices{};
        EGLint count = 0;
        if (!query || !platform || !query(devices.size(), devices.data(), &count))
        {
            throw std::runtime_error("EGL device platform is unavailable for trajectory");
        }
        for (int index = 0; index < count; ++index)
        {
            const EGLDisplay device = platform(EGL_PLATFORM_DEVICE_EXT, devices[index], nullptr);
            if (device != EGL_NO_DISPLAY && eglInitialize(device, nullptr, nullptr))
            {
                display_ = device;
                break;
            }
        }
        if (display_ == EGL_NO_DISPLAY || !eglBindAPI(EGL_OPENGL_ES_API))
        {
            throw std::runtime_error("cannot initialize trajectory EGL display");
        }
        const EGLint config_args[] = {EGL_SURFACE_TYPE, EGL_PBUFFER_BIT, EGL_RENDERABLE_TYPE,
            EGL_OPENGL_ES3_BIT, EGL_RED_SIZE, 8, EGL_GREEN_SIZE, 8, EGL_BLUE_SIZE, 8, EGL_NONE};
        EGLConfig config{};
        if (!eglChooseConfig(display_, config_args, &config, 1, &count) || count != 1)
        {
            throw std::runtime_error("no GLES 3 configuration for trajectory");
        }
        const EGLint surface_args[] = {EGL_WIDTH, 1, EGL_HEIGHT, 1, EGL_NONE};
        const EGLint context_args[] = {EGL_CONTEXT_MAJOR_VERSION, 3, EGL_NONE};
        surface_ = eglCreatePbufferSurface(display_, config, surface_args);
        context_ = eglCreateContext(display_, config, EGL_NO_CONTEXT, context_args);
        if (surface_ == EGL_NO_SURFACE || context_ == EGL_NO_CONTEXT)
        {
            throw std::runtime_error("cannot create trajectory GLES context");
        }
    }

    void InitializeProgram()
    {
        const auto name = reinterpret_cast<const char*>(glGetString(GL_RENDERER));
        renderer_ = name ? name : "";
        if (renderer_.empty() || renderer_.find("llvmpipe") != std::string::npos ||
            renderer_.find("softpipe") != std::string::npos ||
            renderer_.find("Software Rasterizer") != std::string::npos)
        {
            throw std::runtime_error("trajectory requires hardware GLES: " + renderer_);
        }
        program_ = glCreateProgram();
        Link(program_, kVertexShader);
        glUseProgram(program_);
        glUniform2f(glGetUniformLocation(program_, "size"), width_, height_);
        chroma_ = glGetUniformLocation(program_, "chroma");
        glGenVertexArrays(1, &vao_);
        glBindVertexArray(vao_);
        glGenBuffers(1, &buffer_);
        glBindBuffer(GL_ARRAY_BUFFER, buffer_);
        glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, sizeof(TrajectoryMesh::Vertex), nullptr);
        glVertexAttribPointer(1, 3, GL_UNSIGNED_BYTE, GL_TRUE, sizeof(TrajectoryMesh::Vertex),
            reinterpret_cast<const void*>(offsetof(TrajectoryMesh::Vertex, color)));
        glEnableVertexAttribArray(0);
        glEnableVertexAttribArray(1);
        glDisable(GL_DITHER);
        CheckGl("initializing trajectory mesh");
    }

    void ImportPlanes(int fd, int stride, int chroma_offset)
    {
        const auto target = reinterpret_cast<PFNGLEGLIMAGETARGETTEXTURE2DOESPROC>(
            eglGetProcAddress("glEGLImageTargetTexture2DOES"));
        if (!target)
            throw std::runtime_error("EGLImage texture import is unavailable");
        glGenTextures(textures_.size(), textures_.data());
        glGenFramebuffers(frames_.size(), frames_.data());
        for (int plane = 0; plane < 2; ++plane)
        {
            const EGLAttrib args[] = {EGL_WIDTH, width_ >> plane, EGL_HEIGHT, height_ >> plane,
                EGL_LINUX_DRM_FOURCC_EXT, plane == 0 ? DRM_FORMAT_R8 : DRM_FORMAT_GR88,
                EGL_DMA_BUF_PLANE0_FD_EXT, fd, EGL_DMA_BUF_PLANE0_OFFSET_EXT,
                plane == 0 ? 0 : chroma_offset, EGL_DMA_BUF_PLANE0_PITCH_EXT, stride, EGL_NONE};
            images_[plane] =
                eglCreateImage(display_, EGL_NO_CONTEXT, EGL_LINUX_DMA_BUF_EXT, nullptr, args);
            if (images_[plane] == EGL_NO_IMAGE)
            {
                throw std::runtime_error("cannot import trajectory NV12 DMA-BUF plane");
            }
            glBindTexture(GL_TEXTURE_2D, textures_[plane]);
            target(GL_TEXTURE_2D, images_[plane]);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
            glBindFramebuffer(GL_FRAMEBUFFER, frames_[plane]);
            glFramebufferTexture2D(
                GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, textures_[plane], 0);
            if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE)
            {
                throw std::runtime_error("trajectory NV12 plane is not renderable");
            }
        }
        CheckGl("importing trajectory DMA-BUF");
    }

    void Release() noexcept
    {
        if (display_ == EGL_NO_DISPLAY)
            return;
        if (context_ != EGL_NO_CONTEXT && surface_ != EGL_NO_SURFACE &&
            eglMakeCurrent(display_, surface_, surface_, context_) == EGL_TRUE)
        {
            glDeleteFramebuffers(frames_.size(), frames_.data());
            glDeleteTextures(textures_.size(), textures_.data());
            glDeleteBuffers(1, &buffer_);
            glDeleteVertexArrays(1, &vao_);
            if (cloud_program_)
            {
                glDeleteBuffers(cloud_buffers_.size(), cloud_buffers_.data());
                glDeleteVertexArrays(cloud_vaos_.size(), cloud_vaos_.data());
                glDeleteProgram(cloud_program_);
            }
            if (program_)
                glDeleteProgram(program_);
            (void)eglMakeCurrent(display_, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
        }
        for (auto image : images_)
        {
            if (image != EGL_NO_IMAGE)
                (void)eglDestroyImage(display_, image);
        }
        if (context_ != EGL_NO_CONTEXT)
            (void)eglDestroyContext(display_, context_);
        if (surface_ != EGL_NO_SURFACE)
            (void)eglDestroySurface(display_, surface_);
        (void)eglTerminate(display_);
    }

    int width_;
    int height_;
    EGLDisplay display_{EGL_NO_DISPLAY};
    EGLContext context_{EGL_NO_CONTEXT};
    EGLSurface surface_{EGL_NO_SURFACE};
    std::array<EGLImage, 2> images_{EGL_NO_IMAGE, EGL_NO_IMAGE};
    std::array<GLuint, 2> textures_{};
    std::array<GLuint, 2> frames_{};
    GLuint program_{0};
    GLuint vao_{0};
    GLuint buffer_{0};
    GLint chroma_{-1};
    GLuint cloud_program_{0};
    std::array<GLuint, 2> cloud_vaos_{};
    std::array<GLuint, 2> cloud_buffers_{};
    GLint cloud_matrix_{-1};
    GLint cloud_color_{-1};
    GLint cloud_chroma_{-1};
    GLsizei static_count_{0};
    GLsizei live_count_{0};
    std::string renderer_;
};

TrajectoryGles::TrajectoryGles(int fd, int width, int height, int stride, int chroma_offset)
    : implementation_(std::make_unique<Implementation>(fd, width, height, stride, chroma_offset))
{
}

TrajectoryGles::~TrajectoryGles() = default;

void TrajectoryGles::SetStaticPoints(const std::vector<float>& xyz)
{
    implementation_->SetStaticPoints(xyz);
}

void TrajectoryGles::Draw(
    const TrajectoryMesh& mesh, YuvColor background, const TrajectoryCloudView* clouds)
{
    implementation_->Draw(mesh, background, clouds);
}

const std::string& TrajectoryGles::Renderer() const
{
    return implementation_->Renderer();
}

}  // namespace rtsp_preview
