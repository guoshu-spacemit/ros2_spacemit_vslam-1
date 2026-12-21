/**
 * @file trajectory_gles.h
 * @brief Render trajectory and map geometry into NV12 DMA-BUF planes using GLES.
 */
#ifndef TRAJECTORY_GLES_H
#define TRAJECTORY_GLES_H

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace rtsp_preview
{

struct YuvColor
{
    std::uint8_t y, u, v;
};

struct TrajectoryCloudView
{
    // OpenGL column-major transform from XYZ to clip space.
    std::array<float, 16> clip_from_map;
    std::array<float, 16> clip_from_live;
    YuvColor map_color;
    YuvColor live_color;
    std::array<float, 16> clip_from_map_points{};
    // Null retains the previous GPU buffer. An empty vector clears it.
    const std::vector<float>* live_points = nullptr;
    bool show_map = true;
    bool show_live = true;
};

class TrajectoryMesh
{
public:
    void Rectangle(float x, float y, float width, float height, YuvColor color);
    void Line(float x1, float y1, float x2, float y2, float width, YuvColor color);

    void Clear() { vertices_.clear(); }

private:
    struct Vertex
    {
        float x, y;
        std::array<std::uint8_t, 4> color;
    };

    void Quad(Vertex a, Vertex b, Vertex c, Vertex d);
    std::vector<Vertex> vertices_;
    friend class TrajectoryGles;
};

class TrajectoryGles
{
public:
    TrajectoryGles(int fd, int width, int height, int stride, int chroma_offset);
    ~TrajectoryGles();
    TrajectoryGles(const TrajectoryGles&) = delete;
    TrajectoryGles& operator=(const TrajectoryGles&) = delete;
    // xyz contains consecutive float32 x, y, z triples. The GPU retains a copy.
    void SetStaticPoints(const std::vector<float>& xyz);
    void Draw(const TrajectoryMesh& mesh, YuvColor background,
        const TrajectoryCloudView* clouds = nullptr);
    const std::string& Renderer() const;

private:
    class Implementation;
    std::unique_ptr<Implementation> implementation_;
};

}  // namespace rtsp_preview

#endif  // TRAJECTORY_GLES_H
