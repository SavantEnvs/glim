// LiDAR-only continuous-time odometry: a short sequence of raw frames goes through
// CloudPreprocessor::preprocess and then glim::OdometryEstimationCT::insert_frame (iVox map,
// CT-GICP factors, fixed-lag smoother), as glim's odometry thread does with sensor data.
// Input: up to 4 frames; each frame is [u16 little-endian point count][count x (float x,y,z,t)],
// at most 512 points per frame. Frames are stamped 0.1 s apart.
#include <cstdint>
#include <cstring>
#include <vector>
#include <glim/util/raw_points.hpp>
#include <glim/preprocess/cloud_preprocessor.hpp>
#include <glim/odometry/odometry_estimation_ct.hpp>
#include "common.hpp"

extern "C" int LLVMFuzzerInitialize(int*, char***) {
  glim_fuzz_init();
  // Read odometry parameters from the CT (CPU) config instead of config.json's GPU default.
  // Set once here; nothing changes it afterwards.
  glim::GlobalConfig::instance()->override_param<std::string>("global", "config_odometry", "config_odometry_ct.json");
  return 0;
}

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size) {
  glim::CloudPreprocessor pre;  // per input: its RNG (random downsampling) must not carry state across inputs
  glim::OdometryEstimationCTParams params;
  params.num_threads = 1;
  glim::OdometryEstimationCT odom(params);  // fresh estimator per input: no state kept across inputs

  size_t off = 0;
  for (int f = 0; f < 4 && off + 2 <= size; f++) {
    uint16_t n;
    memcpy(&n, data + off, 2);
    off += 2;
    if (n > 512) n = 512;
    auto raw = std::make_shared<glim::RawPoints>();
    raw->stamp = 0.1 * f;
    for (size_t i = 0; i < n && off + 16 <= size; i++, off += 16) {
      float v[4];
      memcpy(v, data + off, 16);
      raw->points.emplace_back(v[0], v[1], v[2], 1.0);
      raw->times.push_back(v[3]);
    }
    auto frame = pre.preprocess(raw);
    if (!frame) continue;
    std::vector<glim::EstimationFrame::ConstPtr> marginalized;
    odom.insert_frame(frame, marginalized);
  }
  return 0;
}
