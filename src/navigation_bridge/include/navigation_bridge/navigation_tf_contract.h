/**
 * @file navigation_tf_contract.h
 * @brief Derive body, odometry and sensor transforms for the navigation bridge.
 */
#ifndef NAVIGATION_TF_CONTRACT_H
#define NAVIGATION_TF_CONTRACT_H

#include <initializer_list>
#include <stdexcept>
#include <string>

namespace navigation_bridge
{

inline void ValidateLeftCameraFrame(
    const std::string& camera_frame, std::initializer_list<std::string> occupied_frames)
{
    if (camera_frame.empty())
        return;  // Disabled unless the deployment opts in.
    if (camera_frame.front() == '/' || camera_frame.find_first_of(" \t\r\n") != std::string::npos)
        throw std::invalid_argument("left_camera_frame must be a valid relative TF frame name");
    for (const auto& frame : occupied_frames)
        if (camera_frame == frame)
            throw std::invalid_argument(
                "left_camera_frame aliases an existing TF child or ancestor");
}

}  // namespace navigation_bridge

#endif  // NAVIGATION_TF_CONTRACT_H
