// Known-answer functional checks for glim (upstream ships no test suite). Built with normal flags by
// mayhem/build.sh; mayhem/test.sh runs it. Each check prints "PASS <name>" or "FAIL <name>: why".
// Usage: glim_oracle <config dir> <scratch dir> [seed-dump dir]
#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>
#include <boost/filesystem.hpp>
#include <spdlog/spdlog.h>
#include <gtsam_points/types/point_cloud_cpu.hpp>
#include <gtsam_points/util/covariance_estimation.hpp>
#include <glim/util/config.hpp>
#include <glim/util/raw_points.hpp>
#include <glim/preprocess/cloud_preprocessor.hpp>
#include <glim/common/cloud_covariance_estimation.hpp>
#include <glim/mapping/sub_map.hpp>

static int g_fail = 0;
static void check(bool ok, const char* name, const std::string& why = "") {
  if (ok) printf("PASS %s\n", name);
  else { printf("FAIL %s: %s\n", name, why.c_str()); g_fail++; }
}

static glim::RawPoints::Ptr grid_cloud(int nx, int ny, double spacing, double offset, double zs = 0.5) {
  auto raw = std::make_shared<glim::RawPoints>();
  raw->stamp = 10.0;
  int k = 0;
  for (int i = 0; i < nx; i++)
    for (int j = 0; j < ny; j++, k++) {
      raw->points.emplace_back(offset + i * spacing, offset + j * spacing, zs * ((i + j) % 3), 1.0);
      raw->times.push_back(0.001 * ((k * 7) % (nx * ny)));  // shuffled times
    }
  return raw;
}

int main(int argc, char** argv) {
  if (argc < 3) { fprintf(stderr, "usage: %s <config dir> <scratch dir> [seed dir]\n", argv[0]); return 2; }
  spdlog::set_level(spdlog::level::off);
  const std::string cfgdir = argv[1], scratch = argv[2];
  boost::filesystem::create_directories(scratch);

  // 1. config: values from upstream's config files
  glim::GlobalConfig::instance(cfgdir);
  glim::Config pc(glim::GlobalConfig::get_config_path("config_preprocess"));
  check(pc.param<int>("preprocess", "k_correspondences", -1) == 10, "config_int");
  check(pc.param<double>("preprocess", "distance_far_thresh", -1.0) == 100.0, "config_double");
  auto bmin = pc.param<Eigen::Vector3d>("preprocess", "crop_bbox_min");
  check(bmin && bmin->isApprox(Eigen::Vector3d(-1, -1, -1)), "config_vector3d");
  check(pc.param<std::string>("preprocess", "crop_bbox_frame", "") == "lidar", "config_string");

  // 2. config: pose / quaternion parsing from a JSON file
  {
    const std::string p = scratch + "/cfg.json";
    std::ofstream(p) << "{ // comment\n \"m\": {\"T\": [1, 2, 3, 0, 0, 0.7071067811865476, 0.7071067811865476], "
                        "\"v\": [1.5, -2.5], \"b\": true}}";
    glim::Config c(p);
    auto T = c.param<Eigen::Isometry3d>("m", "T");
    bool ok = T && T->translation().isApprox(Eigen::Vector3d(1, 2, 3)) &&
              (T->linear() * Eigen::Vector3d::UnitX()).isApprox(Eigen::Vector3d::UnitY(), 1e-9);
    check(ok, "config_isometry");
    auto v = c.param<std::vector<double>>("m", "v");
    check(v && v->size() == 2 && (*v)[1] == -2.5, "config_vector");
    check(c.param<bool>("m", "b", false) && !c.param<int>("m", "missing"), "config_bool_missing");
  }

  // 3. preprocessing: 10x10 grid with 2 m spacing (one point per 1 m voxel) is kept whole,
  //    sorted by time, with k=10 neighbours each
  glim::CloudPreprocessor pre;
  {
    auto f = pre.preprocess(grid_cloud(10, 10, 2.0, 3.0));
    bool ok = f && f->size() == 100;
    check(ok, "preprocess_size", f ? std::to_string(f->size()) : "null");
    if (ok) {
      bool sorted = true;
      for (int i = 1; i < f->size(); i++) sorted &= f->times[i - 1] <= f->times[i];
      check(sorted && std::abs(f->stamp - 10.0) < 1e-9, "preprocess_sorted");
      bool nb = f->k_neighbors == 10 && f->neighbors.size() == 1000;
      for (int x : f->neighbors) nb &= x >= 0 && x < 100;
      check(nb, "preprocess_neighbors");
      glim::CloudCovarianceEstimation cov(1);
      std::vector<Eigen::Vector4d> normals;
      std::vector<Eigen::Matrix4d> covs;
      cov.estimate(f->points, f->neighbors, normals, covs);
      check(covs.size() == 100 && normals.size() == 100 && std::abs(normals[0].norm() - 1.0) < 1e-6, "covariance_estimate");
    }
  }
  // 4. distance filter: everything closer than distance_near_thresh (0.5 m) is dropped
  {
    auto f = pre.preprocess(grid_cloud(3, 3, 0.1, 0.0, 0.1));
    check(f && f->size() == 0, "preprocess_near_filter", f ? std::to_string(f->size()) : "null");
  }
  // 5. "few points" (fewer than k=10): every point still gets k valid neighbour indices
  {
    auto f = pre.preprocess(grid_cloud(2, 2, 2.0, 3.0));
    bool ok = f && f->size() == 4 && f->neighbors.size() == 40;
    if (ok) for (int x : f->neighbors) ok &= x >= 0 && x < 4;
    check(ok, "preprocess_few_points");
  }

  // 6. submap dump round trip: save then load
  {
    glim::SubMap::Ptr sm(new glim::SubMap);
    sm->id = 7;
    sm->T_world_origin = Eigen::Isometry3d::Identity();
    sm->T_world_origin.translation() << 1.0, -2.0, 3.0;
    sm->T_origin_endpoint_L = sm->T_origin_endpoint_R = Eigen::Isometry3d::Identity();
    for (int i = 0; i < 2; i++) {
      glim::EstimationFrame::Ptr fr(new glim::EstimationFrame);
      fr->id = 40 + i;
      fr->stamp = 100.25 + i;
      fr->T_lidar_imu.setIdentity();
      fr->T_world_lidar.setIdentity();
      fr->T_world_lidar.translation() << i, 0, 0;
      fr->T_world_imu = fr->T_world_lidar;
      fr->v_world_imu << 0.5, 0, 0;
      fr->imu_bias.setZero();
      fr->frame_id = glim::FrameID::LIDAR;
      sm->frames.push_back(fr);
      sm->odom_frames.push_back(fr);
    }
    auto pts = grid_cloud(4, 4, 2.0, 3.0);
    std::vector<Eigen::Vector4d> p4(pts->points.begin(), pts->points.end());
    auto cloud = std::make_shared<gtsam_points::PointCloudCPU>(p4);
    cloud->add_covs(gtsam_points::estimate_covariances(cloud->points, cloud->size()));
    sm->frame = cloud;
    const std::string d = argc > 3 ? std::string(argv[3]) : scratch + "/submap";
    sm->save(d);
    auto ld = glim::SubMap::load(d);
    bool ok = ld && ld->id == 7 && ld->frames.size() == 2 && ld->frame && ld->frame->size() == 16 &&
              ld->T_world_origin.translation().isApprox(Eigen::Vector3d(1, -2, 3)) &&
              std::abs(ld->frames[1]->stamp - 101.25) < 1e-6 && ld->frames[1]->id == 41;
    check(ok, "submap_roundtrip");
  }

  printf("SUMMARY failed=%d\n", g_fail);
  return g_fail ? 1 : 0;
}
