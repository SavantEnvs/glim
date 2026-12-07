#!/usr/bin/env bash
# mayhem/build.sh — build glim's fuzz harnesses (sanitized) and the known-answer oracle (normal flags).
# Re-runnable and offline: GTSAM and gtsam_points come prebuilt from /opt/toolchains/deps (Dockerfile).
set -euo pipefail
[ -n "${SOURCE_DATE_EPOCH:-}" ] || unset SOURCE_DATE_EPOCH
: "${SANITIZER_FLAGS=-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer}"
: "${DEBUG_FLAGS:=-g -gdwarf-3}"
: "${CC:=clang}" ; : "${CXX:=clang++}" ; : "${LIB_FUZZING_ENGINE:=-fsanitize=fuzzer}"
: "${MAYHEM_JOBS:=$(nproc)}"
: "${COVERAGE_FLAGS=}"
: "${SRC:=/mayhem}"
: "${GTSAM_PREFIX:=/opt/toolchains/deps/gtsam-4.3a0}"
: "${GTSAM_POINTS_PREFIX:=/opt/toolchains/deps/gtsam_points-1.2.2}"
export CC CXX
cd "$SRC"

HARNESSES="fuzz_preprocess;fuzz_config;fuzz_submap_load;fuzz_odometry_ct;fuzz_global_mapping_load;fuzz_odometry_imu"
B="$SRC/mayhem/build"
mkdir -p "$B"

# Standalone run-once driver, compiled as C so its LLVMFuzzerTestOneInput reference keeps C linkage.
$CC $SANITIZER_FLAGS $DEBUG_FLAGS -c "$STANDALONE_FUZZ_MAIN" -o "$B/standalone_main.o"
# LeakSanitizer off at build time (SPEC §6.2 item 15), linked into every fuzz + standalone binary.
$CXX $SANITIZER_FLAGS $DEBUG_FLAGS -c "$SRC/mayhem/lsan_off.cc" -o "$B/lsan_off.o"

# 1) libglim (sanitized, fuzzer-instrumented) + harnesses + standalone reproducers.
cmake -S "$SRC/mayhem" -B "$B/fuzz" -DCMAKE_BUILD_TYPE=RelWithDebInfo \
  -DCMAKE_PREFIX_PATH="$GTSAM_PREFIX;$GTSAM_POINTS_PREFIX" -DFUZZ=ON \
  -DCMAKE_C_FLAGS="$SANITIZER_FLAGS -fsanitize=fuzzer-no-link $DEBUG_FLAGS" \
  -DCMAKE_CXX_FLAGS="$SANITIZER_FLAGS -fsanitize=fuzzer-no-link $DEBUG_FLAGS" \
  -DCMAKE_CXX_FLAGS_RELWITHDEBINFO="-O1" \
  -DHARNESSES="$HARNESSES" -DFUZZ_ENGINE="$LIB_FUZZING_ENGINE" -DSTANDALONE_MAIN_OBJ="$B/standalone_main.o" -DLSAN_OFF_OBJ="$B/lsan_off.o"
cmake --build "$B/fuzz" -j"$MAYHEM_JOBS"

# Install binaries into mayhem/build/bin (gitignored) next to the config directory they read
# (harnesses resolve glim_config/ relative to their own executable).
mkdir -p "$B/bin"
rm -rf "$B/bin/glim_config" && cp -r "$SRC/config" "$B/bin/glim_config"
for h in ${HARNESSES//;/ }; do
  cp "$B/fuzz/$h" "$B/fuzz/$h-standalone" "$B/bin/"
done

# 2) Known-answer oracle with the project's normal flags (Release, no sanitizers).
cmake -S "$SRC/mayhem" -B "$B/oracle" -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="$GTSAM_PREFIX;$GTSAM_POINTS_PREFIX" -DFUZZ=OFF \
  -DCMAKE_C_FLAGS="$COVERAGE_FLAGS" -DCMAKE_CXX_FLAGS="$COVERAGE_FLAGS"
cmake --build "$B/oracle" -j"$MAYHEM_JOBS"
cp "$B/oracle/glim_oracle" "$B/oracle/gen_global_map_seed" "$B/bin/"
