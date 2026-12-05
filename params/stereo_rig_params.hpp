#pragma once
// Parameters of the stereo_rig block (algorithms/stereo_rig): what a camera_info does not say. The frames, each
// sensor's pose in the body frame (translation in metres, then roll, pitch, yaw in degrees, applied as
// Rz(yaw) * Ry(pitch) * Rx(roll), as URDF's rpy), and the IMU's noise.
#include <string>

#include "fw/fw.hpp"

struct StereoRigParams {
    std::string body_frame = "base_link";
    std::string imu_frame = "imu_link";
    double left_x = 0, left_y = 0, left_z = 0, left_roll = 0, left_pitch = 0, left_yaw = 0;
    double right_x = 0, right_y = 0, right_z = 0, right_roll = 0, right_pitch = 0, right_yaw = 0;
    double imu_x = 0, imu_y = 0, imu_z = 0, imu_roll = 0, imu_pitch = 0, imu_yaw = 0;
    double gyro_noise = 1.7e-4;   // rad / s / sqrt(Hz)
    double gyro_walk = 1.9e-5;    // rad / s^2 / sqrt(Hz)
    double accel_noise = 2.0e-3;  // m / s^2 / sqrt(Hz)
    double accel_walk = 3.0e-3;   // m / s^3 / sqrt(Hz)
};
FW_PARAMS(StereoRigParams,
    FIELD(body_frame, DEFAULT("base_link"), DESC("the frame the extrinsics are in, and the pose is of")),
    FIELD(imu_frame, DEFAULT("imu_link"), DESC("the IMU's frame")),
    FIELD(left_x, DEFAULT(0.0), DESC("left camera, m")), FIELD(left_y, DEFAULT(0.0)), FIELD(left_z, DEFAULT(0.0)),
    FIELD(left_roll, DEFAULT(0.0), DESC("left camera, deg")), FIELD(left_pitch, DEFAULT(0.0)), FIELD(left_yaw, DEFAULT(0.0)),
    FIELD(right_x, DEFAULT(0.0), DESC("right camera, m")), FIELD(right_y, DEFAULT(0.0)), FIELD(right_z, DEFAULT(0.0)),
    FIELD(right_roll, DEFAULT(0.0), DESC("right camera, deg")), FIELD(right_pitch, DEFAULT(0.0)), FIELD(right_yaw, DEFAULT(0.0)),
    FIELD(imu_x, DEFAULT(0.0), DESC("IMU, m")), FIELD(imu_y, DEFAULT(0.0)), FIELD(imu_z, DEFAULT(0.0)),
    FIELD(imu_roll, DEFAULT(0.0), DESC("IMU, deg")), FIELD(imu_pitch, DEFAULT(0.0)), FIELD(imu_yaw, DEFAULT(0.0)),
    FIELD(gyro_noise, DEFAULT(1.7e-4), RANGE(0.0, 1.0), DESC("rad/s/sqrt(Hz)")),
    FIELD(gyro_walk, DEFAULT(1.9e-5), RANGE(0.0, 1.0), DESC("rad/s^2/sqrt(Hz)")),
    FIELD(accel_noise, DEFAULT(2.0e-3), RANGE(0.0, 10.0), DESC("m/s^2/sqrt(Hz)")),
    FIELD(accel_walk, DEFAULT(3.0e-3), RANGE(0.0, 10.0), DESC("m/s^3/sqrt(Hz)")));
