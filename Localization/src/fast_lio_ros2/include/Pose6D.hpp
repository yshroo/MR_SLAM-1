// Pose6D structure for FAST-LIO ROS 2
// Replaces the ROS 1 message dependency

#ifndef POSE6D_HPP
#define POSE6D_HPP

#include <array>

/**
 * @brief Pose6D structure representing 6-DOF pose with IMU data
 *
 * This structure replaces the fast_lio/Pose6D message from ROS 1
 * Contains position, rotation, velocity, acceleration and angular velocity
 */
struct Pose6D
{
    double offset_time = 0.0;      // Offset time from frame start
    std::array<double, 3> acc;     // Linear acceleration
    std::array<double, 3> gyr;     // Angular velocity
    std::array<double, 3> vel;     // Linear velocity
    std::array<double, 3> pos;     // Position
    std::array<double, 9> rot;     // Rotation matrix (row-major)

    Pose6D()
    {
        acc.fill(0.0);
        gyr.fill(0.0);
        vel.fill(0.0);
        pos.fill(0.0);
        rot.fill(0.0);
        rot[0] = rot[4] = rot[8] = 1.0;  // Identity matrix
    }
};

#endif // POSE6D_HPP
