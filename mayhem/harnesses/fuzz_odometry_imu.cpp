// LiDAR-IMU odometry: raw IMU samples go to glim::OdometryEstimationCPU::insert_imu (initial state
// estimation, IMU preintegration) and raw frames go through CloudPreprocessor::preprocess and then
// insert_frame (IMU-predicted GICP over an iVox map, fixed-lag smoother), as glim's odometry thread
// does with interleaved sensor data.
// Input: a sequence of records, each starting with a u8 tag:
//   even tag -> IMU sample [f64 stamp][3 x f64 linear acc][3 x f64 angular vel] (little-endian);
//   odd tag  -> frame [f64 stamp][u16 point count][count x (float x,y,z,t)], at most 512 points.
// At most 2048 IMU samples and 8 frames per input.
#include <cstdint>
#include <cstring>
#include <vector>
#include <glim/util/raw_points.hpp>
#include <glim/preprocess/cloud_preprocessor.hpp>
#include <glim/odometry/odometry_estimation_cpu.hpp>
#include "common.hpp"

extern "C" int LLVMFuzzerInitialize(int*, char***) {
  glim_fuzz_init();
  // Read odometry parameters from the CPU (LiDAR-IMU) config instead of config.json's GPU default.
  // Set once here; nothing changes it afterwards.
  glim::GlobalConfig::instance()->override_param<std::string>("global", "config_odometry", "config_odometry_cpu.json");
  return 0;
}

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size) {
  glim::CloudPreprocessor pre;  // per input: its RNG (random downsampling) must not carry state across inputs
  glim::OdometryEstimationCPUParams params;
  params.num_threads = 1;
  glim::OdometryEstimationCPU odom(params);  // fresh estimator per input: no state kept across inputs

  size_t off = 0;
  int frames = 0, imus = 0;
  while (off < size && frames < 8) {
    const uint8_t tag = data[off++];
    if ((tag & 1) == 0) {
      if (off + 56 > size || imus >= 2048) break;
      double v[7];
      memcpy(v, data + off, 56);
      off += 56;
      imus++;
      odom.insert_imu(v[0], Eigen::Vector3d(v[1], v[2], v[3]), Eigen::Vector3d(v[4], v[5], v[6]));
    } else {
      if (off + 10 > size) break;
      double stamp;
      uint16_t n;
      memcpy(&stamp, data + off, 8);
      memcpy(&n, data + off + 8, 2);
      off += 10;
      if (n > 512) n = 512;
      auto raw = std::make_shared<glim::RawPoints>();
      raw->stamp = stamp;
      for (size_t i = 0; i < n && off + 16 <= size; i++, off += 16) {
        float p[4];
        memcpy(p, data + off, 16);
        raw->points.emplace_back(p[0], p[1], p[2], 1.0);
        raw->times.push_back(p[3]);
      }
      frames++;
      auto frame = pre.preprocess(raw);
      if (!frame) continue;
      std::vector<glim::EstimationFrame::ConstPtr> marginalized;
      odom.insert_frame(frame, marginalized);
    }
  }
  return 0;
}
