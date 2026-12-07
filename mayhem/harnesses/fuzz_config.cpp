// JSON config files: glim::Config(path) (nlohmann parse with comments) and the typed getters that
// every glim module uses to read its parameters (scalars, vectors, Eigen vectors/quaternions/poses).
// Input: the bytes of a config .json file.
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <unistd.h>
#include <nlohmann/json.hpp>
#include <Eigen/Geometry>
#include "common.hpp"

extern "C" int LLVMFuzzerInitialize(int*, char***) {
  spdlog::set_level(spdlog::level::off);
  return 0;
}

template <typename T>
static void get(const glim::Config& c, const std::string& m, const std::string& p) {
  try {
    auto v = c.param<T>(m, p);
    (void)v;
  } catch (const nlohmann::json::exception&) {
    // type mismatch: nlohmann's documented error for a value of the wrong type
  }
}

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size) {
  std::string path = glim_fuzz_tmpdir() + "/glim_cfg_XXXXXX";
  int fd = mkstemp(&path[0]);
  if (fd < 0) return 0;
  if (size) (void)!write(fd, data, size);
  close(fd);
  try {
    glim::Config c(path);
    static const char* mods[] = {"global", "sensors", "preprocess", "odometry_estimation", "sub_mapping", "global_mapping"};
    static const char* names[] = {"T_lidar_imu", "crop_bbox_min", "crop_bbox_max", "T_crop_bbox", "imu_bias", "init_T_world_imu",
                                  "init_v_world_imu", "random_downsample_target", "k_correspondences", "num_threads", "config_path",
                                  "intensity_field", "ring_field", "enable_gpu", "submap_voxel_resolution", "values"};
    for (auto m : mods) {
      for (auto n : names) {
        get<bool>(c, m, n);
        get<int>(c, m, n);
        get<double>(c, m, n);
        get<std::string>(c, m, n);
        get<std::vector<double>>(c, m, n);
        get<std::vector<int>>(c, m, n);
        get<std::vector<std::string>>(c, m, n);
        get<Eigen::Vector3d>(c, m, n);
        get<Eigen::Vector4d>(c, m, n);
        get<Eigen::Quaterniond>(c, m, n);
        get<Eigen::Isometry3d>(c, m, n);
        get<std::vector<Eigen::Isometry3d>>(c, m, n);
      }
    }
  } catch (const nlohmann::json::exception&) {
    // malformed JSON: Config's constructor propagates nlohmann's parse_error by design
  }
  unlink(path.c_str());
  return 0;
}
