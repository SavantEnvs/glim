// Full map dumps: glim::GlobalMapping::load(dir) reads graph.txt (submap / frame / matching-cost-factor
// counts and records), every NNNNNN/ submap directory (SubMap::load), and the boost-serialized GTSAM
// factor graph and values (gtsam::deserializeFromBinaryFile on graph.bin and values.bin), then rebuilds
// the matching cost factors and optimizes the graph with iSAM2 — what glim's offline viewer and
// map-merging tools do with a saved dump.
// Input: a sequence of records [u8 file id][u32 little-endian length][bytes]; the id picks the file
// name in the dump directory (see kFiles). Each input gets a fresh temporary directory and a fresh
// GlobalMapping. Seeds were written by upstream's own GlobalMapping::save (mayhem/tests/gen_global_map_seed.cpp).
#include <cstdint>
#include <cstring>
#include <fstream>
#include <boost/filesystem.hpp>
#include <glim/mapping/global_mapping.hpp>
#include "common.hpp"

static const char* kFiles[] = {
  "graph.txt",           "graph.bin",              "values.bin",
  "000000/data.txt",     "000000/points_compact.bin", "000000/covs_compact.bin", "000000/points.bin",
  "000000/covs.bin",     "000000/times.bin",       "000000/normals.bin",      "000000/intensities.bin",
  "000001/data.txt",     "000001/points_compact.bin", "000001/covs_compact.bin", "000001/points.bin",
  "000001/covs.bin",     "000001/times.bin",       "000001/normals.bin",      "000001/intensities.bin"};
static const size_t kNumFiles = sizeof(kFiles) / sizeof(kFiles[0]);

extern "C" int LLVMFuzzerInitialize(int*, char***) {
  glim_fuzz_init();
  // Global-mapping parameters from the CPU config instead of config.json's GPU default (glim is built
  // without CUDA here). Set once here; nothing changes it afterwards.
  glim::GlobalConfig::instance()->override_param<std::string>("global", "config_global_mapping", "config_global_mapping_cpu.json");
  return 0;
}

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size) {
  std::string tmpl = glim_fuzz_tmpdir() + "/glim_gmap_XXXXXX";
  if (!mkdtemp(&tmpl[0])) return 0;
  const std::string dir = tmpl;
  boost::filesystem::create_directories(dir + "/000000");
  boost::filesystem::create_directories(dir + "/000001");
  size_t off = 0;
  while (off + 5 <= size) {
    const uint8_t id = data[off];
    uint32_t len;
    memcpy(&len, data + off + 1, 4);
    off += 5;
    if (len > size - off) len = size - off;
    std::ofstream ofs(dir + "/" + kFiles[id % kNumFiles], std::ios::binary | std::ios::app);
    ofs.write(reinterpret_cast<const char*>(data + off), len);
    off += len;
  }
  {
    glim::GlobalMappingParams params;
    glim::GlobalMapping mapping(params);  // fresh per input: no graph or submaps kept across inputs
    mapping.load(dir);
  }
  boost::system::error_code ec;
  boost::filesystem::remove_all(dir, ec);
  return 0;
}
