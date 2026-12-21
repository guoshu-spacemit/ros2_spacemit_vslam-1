/**
 * @file performance_hud.h
 * @brief Draw tracking mode and throughput statistics on the mapping preview.
 */
#ifndef PERFORMANCE_HUD_H
#define PERFORMANCE_HUD_H

#include "mapping/performance_stats.h"

#include <GLES3/gl3.h>
#include <string>
#include <vector>

namespace mapping_ros
{
// Render-thread-only GLES resources. No scanout readback or CPU frame copy.
class PerformanceHud
{
public:
    bool Initialize(std::string& error);
    void Shutdown();
    void Draw(int width, int height, const PerformanceStats& stats);

private:
    struct Vertex
    {
        float x, y, shade;
    };

    void Rectangle(float x, float y, float w, float h, float shade);
    void Text(float x, float y, const char* value);
    GLuint program_ = 0, vao_ = 0, vbo_ = 0;
    GLint size_location_ = -1;
    std::vector<Vertex> vertices_;
    EventWindow::Clock::time_point next_update_{};
};
}  // namespace mapping_ros

#endif  // PERFORMANCE_HUD_H
