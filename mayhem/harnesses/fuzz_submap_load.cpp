// Saved map dumps: glim::SubMap::load(dir) parses a submap directory (data.txt with poses/frames,
// plus gtsam_points' binary points/times/normals/covs/intensities files, validates and repairs them),
// then the loaded submap is written back with SubMap::save (the dump/edit round trip).
// Input: a sequence of records [u8 file id][u32 little-endian length][bytes]; the id picks the file
// name in the submap directory (see kFiles). Each input gets a fresh temporary directory.
#include <cstdint>
#include <cstring>
#include <fstream>
#include <boost/filesystem.hpp>
#include <glim/mapping/sub_map.hpp>
#include "common.hpp"

static const char* kFiles[] = {"data.txt",          "points.bin",         "times.bin",         "normals.bin",
                               "covs.bin",          "intensities.bin",    "points_compact.bin", "times_compact.bin",
                               "normals_compact.bin", "covs_compact.bin", "intensities_compact.bin", "imu_rate.txt"};
static const size_t kNumFiles = sizeof(kFiles) / sizeof(kFiles[0]);

extern "C" int LLVMFuzzerInitialize(int*, char***) {
  spdlog::set_level(spdlog::level::off);
  return 0;
}

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size) {
  std::string tmpl = glim_fuzz_tmpdir() + "/glim_submap_XXXXXX";
  if (!mkdtemp(&tmpl[0])) return 0;
  const std::string dir = tmpl;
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
  auto submap = glim::SubMap::load(dir);
  if (submap) {
    submap->save(dir + "/resaved");
  }
  boost::system::error_code ec;
  boost::filesystem::remove_all(dir, ec);
  return 0;
}
