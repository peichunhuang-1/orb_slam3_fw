// stereo_rig: the rig's calibration (calib/StereoImuRig, the SLAM sub-graph's calib input) from a live stereo pair:
// the cameras' intrinsics from their camera_info, the extrinsics and the IMU's noise from parameters. It stands where
// euroc_mcap_driver's calib port stands when the images come from a simulator or a camera driver rather than a bag
// with /tf_static. It sends the calibration once both camera_infos are in, and again only when one changes.
#include <cmath>

#include <Eigen/Geometry>

#include "fw/fw.hpp"
#include "fw/ros/msgs/sensor.hpp"
#include "params/stereo_rig_params.hpp"
#include "types/calib/stereo_imu_rig.hpp"

namespace {
calib::PinholeCamera camera_of(const fw::CameraInfo& m) {
    calib::PinholeCamera c;
    c.frame_id = m.frame_id;
    c.width = static_cast<int>(m.width);
    c.height = static_cast<int>(m.height);
    c.fx = m.k[0], c.fy = m.k[4], c.cx = m.k[2], c.cy = m.k[5];
    c.distortion_model = m.distortion_model.empty() ? "plumb_bob" : m.distortion_model;
    c.d = m.d;
    if (c.d.empty()) c.d.assign(5, 0.0);  // a simulator's ideal pinhole
    return c;
}

Eigen::Isometry3d pose(double x, double y, double z, double roll, double pitch, double yaw) {
    const double k = M_PI / 180;
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.linear() = (Eigen::AngleAxisd(yaw * k, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(pitch * k, Eigen::Vector3d::UnitY()) *
                  Eigen::AngleAxisd(roll * k, Eigen::Vector3d::UnitX())).toRotationMatrix();
    T.translation() = Eigen::Vector3d(x, y, z);
    return T;
}

bool same(const calib::PinholeCamera& a, const calib::PinholeCamera& b) {
    return a.frame_id == b.frame_id && a.width == b.width && a.height == b.height && a.fx == b.fx && a.fy == b.fy &&
           a.cx == b.cx && a.cy == b.cy && a.distortion_model == b.distortion_model && a.d == b.d;
}

class StereoRig {
  public:
    void operator()(const fw::CameraInfo& left, fw::Optional<const fw::CameraInfo&> right, const StereoRigParams& p,
                    fw::Optional<calib::StereoImuRig>& out) {
        if (!right) return;
        calib::StereoImuRig rig;
        rig.body_frame = p.body_frame;
        rig.imu_frame = p.imu_frame;
        rig.left = camera_of(left);
        rig.right = camera_of(*right);
        rig.T_body_left = pose(p.left_x, p.left_y, p.left_z, p.left_roll, p.left_pitch, p.left_yaw);
        rig.T_body_right = pose(p.right_x, p.right_y, p.right_z, p.right_roll, p.right_pitch, p.right_yaw);
        rig.T_body_imu = pose(p.imu_x, p.imu_y, p.imu_z, p.imu_roll, p.imu_pitch, p.imu_yaw);
        rig.imu = {p.gyro_noise, p.gyro_walk, p.accel_noise, p.accel_walk};
        if (sent_ && same(rig.left, last_.left) && same(rig.right, last_.right) &&
            rig.T_body_left.isApprox(last_.T_body_left) && rig.T_body_right.isApprox(last_.T_body_right) &&
            rig.T_body_imu.isApprox(last_.T_body_imu) && rig.imu.gyro_noise == last_.imu.gyro_noise &&
            rig.imu.gyro_walk == last_.imu.gyro_walk && rig.imu.accel_noise == last_.imu.accel_noise &&
            rig.imu.accel_walk == last_.imu.accel_walk && rig.body_frame == last_.body_frame &&
            rig.imu_frame == last_.imu_frame)
            return;
        last_ = rig, sent_ = true;
        out = rig;
    }

    void on_activate() { sent_ = false; }

  private:
    bool sent_ = false;
    calib::StereoImuRig last_;
};
}  // namespace

FW_REGISTER_ALGORITHM_CLASS(StereoRig,
    INPUTS(("left_info", fw::CameraInfo, trigger), ("right_info", fw::CameraInfo, latest),
           ("params", StereoRigParams, latest)),
    OUTPUTS(("calib", calib::StereoImuRig)), ON_ACTIVATE(&StereoRig::on_activate));
