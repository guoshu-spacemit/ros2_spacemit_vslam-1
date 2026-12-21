/**
 * @file trajectory_touch.h
 * @brief Receive local touch events and update the trajectory panel view.
 */
#ifndef TRAJECTORY_TOUCH_H
#define TRAJECTORY_TOUCH_H

#include <chrono>
#include <cstdint>
#include <string>

namespace rtsp_preview
{

struct TrajectoryView
{
    double azimuth{0.0};
    double elevation_offset{0.0};
};

class TrajectoryTouch
{
public:
    explicit TrajectoryTouch(const std::string& path);
    ~TrajectoryTouch();
    TrajectoryTouch(const TrajectoryTouch&) = delete;
    TrajectoryTouch& operator=(const TrajectoryTouch&) = delete;

    void Receive(int canvas_width, int canvas_height, int x, int y, int width, int height,
        std::chrono::steady_clock::time_point now);

    const TrajectoryView& View() const { return view_; }

private:
    std::string path_;
    int fd_{-1};
    std::uint64_t peer_{0};
    double last_x_{0.0};
    double last_y_{0.0};
    std::chrono::steady_clock::time_point last_event_{};
    TrajectoryView view_;
};

}  // namespace rtsp_preview

#endif  // TRAJECTORY_TOUCH_H
