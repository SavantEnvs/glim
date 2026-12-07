# Fuzz/oracle build for glim. Builds upstream's libglim sources (minus viewer, GPU and the dlopen
# *_create.cpp module factories) as a STATIC library so harnesses link one copy of GTSAM/gtsam_points
# (upstream's CMakeLists hardcodes SHARED). Configured by mayhem/build.sh twice: FUZZ=ON (sanitized
# harnesses) and FUZZ=OFF (the normal-flags oracle used by mayhem/test.sh).
cmake_minimum_required(VERSION 3.24)
project(glim_mayhem LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)
if(POLICY CMP0167)
  cmake_policy(SET CMP0167 NEW)
endif()
option(FUZZ "Build the libFuzzer harnesses" ON)
set(GLIM_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)

find_package(Boost REQUIRED serialization filesystem)
find_package(Eigen3 REQUIRED)
find_package(GTSAM 4.2 REQUIRED)
find_package(gtsam_points 1.2.2 REQUIRED)
find_package(OpenMP REQUIRED)
find_package(spdlog REQUIRED)

file(GLOB GLIM_SRCS
  ${GLIM_ROOT}/src/glim/util/*.cpp
  ${GLIM_ROOT}/src/glim/preprocess/*.cpp
  ${GLIM_ROOT}/src/glim/common/*.cpp
  ${GLIM_ROOT}/src/glim/odometry/*.cpp
  ${GLIM_ROOT}/src/glim/mapping/*.cpp)
list(FILTER GLIM_SRCS EXCLUDE REGEX "_create\\.cpp$|_gpu\\.cpp$")

add_library(glim_static STATIC ${GLIM_SRCS})
# Every executable links glim_static whole-archive (GLIM_LIB), as upstream's shared libglim would load
# all of it: otherwise the linker drops src/glim/util/export_factors.cpp, whose only content is the
# Boost serialization class registrations, and GlobalMapping::save/load fail with "unregistered class".
set(GLIM_LIB "$<LINK_LIBRARY:WHOLE_ARCHIVE,glim_static>")
target_include_directories(glim_static PUBLIC ${GLIM_ROOT}/include ${GLIM_ROOT}/thirdparty/json/include)
target_link_libraries(glim_static PUBLIC Boost::boost Boost::serialization Boost::filesystem Eigen3::Eigen
  gtsam gtsam_points::gtsam_points OpenMP::OpenMP_CXX spdlog::spdlog)

if(FUZZ)
  foreach(h ${HARNESSES})
    add_executable(${h} harnesses/${h}.cpp ${LSAN_OFF_OBJ})
    target_link_libraries(${h} ${GLIM_LIB})
    target_link_options(${h} PRIVATE ${FUZZ_ENGINE})
    add_executable(${h}-standalone harnesses/${h}.cpp ${LSAN_OFF_OBJ} ${STANDALONE_MAIN_OBJ})
    target_link_libraries(${h}-standalone ${GLIM_LIB})
  endforeach()
else()
  add_executable(glim_oracle tests/glim_oracle.cpp)
  target_link_libraries(glim_oracle ${GLIM_LIB})
  # Seed writer for fuzz_global_mapping_load (upstream GlobalMapping::save); not run by test.sh.
  add_executable(gen_global_map_seed tests/gen_global_map_seed.cpp)
  target_link_libraries(gen_global_map_seed ${GLIM_LIB})
endif()
