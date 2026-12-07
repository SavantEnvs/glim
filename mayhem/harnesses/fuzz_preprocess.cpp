// Point-cloud preprocessing: glim::CloudPreprocessor::preprocess (distance filter, downsampling,
// sorting, k-nearest-neighbour search) followed by CloudCovarianceEstimation::estimate over the
// neighbours it produced — the path a LiDAR frame takes into odometry. Reaches the "few points"
// fix (333cad405a) in find_neighbors.
// Input: N records of 16 bytes = float x, y, z, t (per-point time); at most 4096 points.
#include <cstdint>
#include <cstring>
#include <vector>
#include <glim/util/raw_points.hpp>
#include <glim/preprocess/cloud_preprocessor.hpp>
#include <glim/common/cloud_covariance_estimation.hpp>
#include "common.hpp"

extern "C" int LLVMFuzzerInitialize(int*, char***) {
  glim_fuzz_init();
  return 0;
}

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size) {
  glim::CloudPreprocessor pre;  // per input: its RNG (random downsampling) must not carry state across inputs
  auto raw = std::make_shared<glim::RawPoints>();
  raw->stamp = 0.0;
  size_t n = size / 16;
  if (n > 4096) n = 4096;
  for (size_t i = 0; i < n; i++) {
    float v[4];
    memcpy(v, data + i * 16, 16);
    raw->points.emplace_back(v[0], v[1], v[2], 1.0);
    raw->times.push_back(v[3]);
  }
  auto f = pre.preprocess(raw);
  if (f && f->size()) {
    glim::CloudCovarianceEstimation cov(1);
    std::vector<Eigen::Vector4d> normals;
    std::vector<Eigen::Matrix4d> covs;
    cov.estimate(f->points, f->neighbors, normals, covs);
  }
  return 0;
}
