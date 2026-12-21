/**
 * @file trajectory_touch.cpp
 * @brief Receive local touch events and update the trajectory panel view.
 */
#include "trajectory_touch.h"

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <system_error>

#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

namespace rtsp_preview
{

TrajectoryTouch::TrajectoryTouch(const std::string& path) : path_(path)
{
    sockaddr_un address{};
    if (path.empty() || path.size() >= sizeof(address.sun_path))
    {
        throw std::invalid_argument("invalid trajectory touch socket path");
    }
    address.sun_family = AF_UNIX;
    std::memcpy(address.sun_path, path.c_str(), path.size() + 1);
    fd_ = socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    if (fd_ < 0)
        throw std::system_error(errno, std::generic_category(), "trajectory touch socket");
    if (bind(fd_, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) < 0)
    {
        const int error = errno;
        close(fd_);
        throw std::system_error(error, std::generic_category(), "bind " + path);
    }
    if (chmod(path.c_str(), S_IRUSR | S_IWUSR) < 0)
    {
        const int error = errno;
        unlink(path.c_str());
        close(fd_);
        throw std::system_error(error, std::generic_category(), "chmod " + path);
    }
}

TrajectoryTouch::~TrajectoryTouch()
{
    unlink(path_.c_str());
    close(fd_);
}

void TrajectoryTouch::Receive(int canvas_width, int canvas_height, int x, int y, int width,
    int height, std::chrono::steady_clock::time_point now)
{
    constexpr double kPi = 3.14159265358979323846;
    const double default_elevation = std::atan2(3.7, 4.4);
    if (now - last_event_ > std::chrono::seconds(3))
        peer_ = 0;
    for (int count = 0; count < 16; ++count)
    {
        // Network order: peer ID (8), normalized X/Y (2 each), gesture phase (1).
        std::array<std::uint8_t, 14> bytes{};
        const auto length = recv(fd_, bytes.data(), bytes.size(), MSG_DONTWAIT);
        if (length < 0)
            break;
        if (length != 13 || bytes[12] < 1 || bytes[12] > 4)
            continue;

        std::uint64_t peer = 0;
        for (int i = 0; i < 8; ++i)
            peer = (peer << 8) | bytes[i];
        if (peer == 0)
            continue;
        const double px = (256 * bytes[8] + bytes[9]) * canvas_width / 65535.0;
        const double py = (256 * bytes[10] + bytes[11]) * canvas_height / 65535.0;
        if (bytes[12] == 1)
        {
            if ((peer_ == 0 || peer_ == peer) && px >= x && px < x + width && py >= y &&
                py < y + height)
            {
                peer_ = peer;
                last_x_ = px;
                last_y_ = py;
                last_event_ = now;
            }
            else if (peer_ == peer)
            {
                peer_ = 0;
            }
        }
        else if (peer_ == peer)
        {
            if (bytes[12] == 2 || bytes[12] == 3)
            {
                view_.azimuth =
                    std::remainder(view_.azimuth + kPi * (px - last_x_) / width, 2 * kPi);
                view_.elevation_offset =
                    std::clamp(view_.elevation_offset - 1.2 * (py - last_y_) / height,
                        12 * kPi / 180 - default_elevation, 80 * kPi / 180 - default_elevation);
                last_x_ = px;
                last_y_ = py;
                last_event_ = now;
            }
            if (bytes[12] != 2)
                peer_ = 0;
        }
    }
}

}  // namespace rtsp_preview
