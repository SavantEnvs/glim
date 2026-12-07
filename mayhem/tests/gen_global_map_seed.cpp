// Seed writer for fuzz_global_mapping_load (not part of the oracle): loads one saved submap directory
// twice, inserts both into a glim::GlobalMapping (CPU config) and writes the map dump with upstream's
// own GlobalMapping::save. Usage: gen_global_map_seed <config_dir> <submap_dir> <out_dir>
#include <iostream>
#include <spdlog/spdlog.h>
#include <glim/util/config.hpp>
#include <glim/mapping/sub_map.hpp>
#include <glim/mapping/global_mapping.hpp>

int main(int argc, char** argv) {
  if (argc != 4) return 2;
  spdlog::set_level(spdlog::level::off);
  glim::GlobalConfig::instance(argv[1]);
  glim::GlobalConfig::instance()->override_param<std::string>("global", "config_global_mapping", "config_global_mapping_cpu.json");
  glim::GlobalMappingParams params;
  glim::GlobalMapping mapping(params);
  for (int i = 0; i < 2; i++) {
    auto submap = glim::SubMap::load(argv[2]);
    if (!submap) {
      std::cerr << "failed to load submap " << argv[2] << std::endl;
      return 1;
    }
    submap->id = i;
    mapping.insert_submap(submap);
  }
  mapping.save(argv[3]);
  return 0;
}
