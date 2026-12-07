// Shared harness setup: silence logging and point GlobalConfig at the config/ directory shipped
// next to the binaries (build.sh copies upstream's config/ there). Paths are derived from the
// executable location, never hardcoded.
#pragma once
#include <climits>
#include <cstdlib>
#include <string>
#include <unistd.h>
#include <spdlog/spdlog.h>
#include <glim/util/config.hpp>

static inline std::string glim_fuzz_exe_dir() {
  char buf[PATH_MAX];
  ssize_t n = readlink("/proc/self/exe", buf, sizeof(buf) - 1);
  if (n <= 0) return ".";
  std::string p(buf, n);
  auto pos = p.rfind('/');
  return pos == std::string::npos ? "." : p.substr(0, pos);
}

static inline void glim_fuzz_init() {
  spdlog::set_level(spdlog::level::off);
  glim::GlobalConfig::instance(glim_fuzz_exe_dir() + "/glim_config");
}

static inline std::string glim_fuzz_tmpdir() {
  const char* t = getenv("TMPDIR");
  return (t && *t) ? t : "/tmp";
}
