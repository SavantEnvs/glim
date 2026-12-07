# syntax=docker/dockerfile:1.7
# Commit image for glim (LiDAR-IMU SLAM library). Builds on the org base image.
FROM ghcr.io/savantenvs/base:20261023

ARG COMMIT
ARG REPO_URL
ARG SOURCE_DATE_EPOCH
ARG SANITIZER_FLAGS
ARG COVERAGE_FLAGS=
ARG MAYHEM_JOBS=

# glim's dependencies that Debian packages at a usable version (Eigen, Boost, spdlog, fmt).
USER root
RUN [ -n "$SOURCE_DATE_EPOCH" ] && repro-sources-list.sh || true ; \
    apt-get update && apt-get install -yq --no-install-recommends \
      cmake libtbb-dev libmetis-dev libeigen3-dev \
      libboost-all-dev \
      libspdlog-dev libfmt-dev libomp-19-dev curl ca-certificates \
 && rm -rf /var/lib/apt/lists/*

# GTSAM: Debian's libgtsam-dev 4.2.0 is built without gtsam_unstable (which gtsam_points needs) and its
# CMake config references a missing libCppUnitLite.a, so build the pinned 4.3a0 release (the version glim documents) from source,
# static, into /opt/toolchains/deps (SPEC §6.2 item 19). Uninstrumented, -g -gdwarf-3, source in src/.
ARG GTSAM_VER=4.3a0
ARG GTSAM_SHA256=5f821d3d306dc36730e2b71a78b3dd849e3e3a4cae725121cd6a9d151b894d21
RUN d=/opt/toolchains/deps/gtsam-${GTSAM_VER} && mkdir -p "$d/src" /tmp/dep-build \
 && curl -fsSL -o /tmp/dep.tgz https://github.com/borglab/gtsam/archive/refs/tags/${GTSAM_VER}.tar.gz \
 && echo "${GTSAM_SHA256}  /tmp/dep.tgz" | sha256sum -c - \
 && tar -xzf /tmp/dep.tgz --strip-components=1 -C "$d/src" && cd /tmp/dep-build \
 && cmake "$d/src" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$d" -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
      -DBUILD_SHARED_LIBS=OFF -DGTSAM_BUILD_TYPE_POSTFIXES=OFF -DGTSAM_BUILD_UNSTABLE=ON -DGTSAM_UNSTABLE_BUILD_PYTHON=OFF -DGTSAM_BUILD_PYTHON=OFF \
      -DGTSAM_BUILD_TESTS=OFF -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF -DGTSAM_BUILD_TIMING_ALWAYS=OFF \
      -DGTSAM_WITH_TBB=OFF -DGTSAM_USE_SYSTEM_EIGEN=ON -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF \
      -DCMAKE_CXX_FLAGS="-g -gdwarf-3 -Wno-deprecated-declarations" -DCMAKE_C_FLAGS="-g -gdwarf-3" \
 && make -j"$(nproc)" install \
 && cd / && rm -rf /tmp/dep-build /tmp/dep.tgz && chmod -R a+rX "$d"
ENV GTSAM_PREFIX=/opt/toolchains/deps/gtsam-4.3a0

# gtsam_points (koide3) is not in Debian: build the pinned v1.2.2 release once, as a static library,
# into /opt/toolchains/deps (SPEC §6.2 item 19). Uninstrumented, -g -gdwarf-3, source kept in src/.
ARG GTSAM_POINTS_VER=1.2.2
ARG GTSAM_POINTS_SHA256=e9c629d140eb5c30437ccdd18d853223db64dd60c3a4a81c452e763857fbc7c5
RUN d=/opt/toolchains/deps/gtsam_points-${GTSAM_POINTS_VER} && mkdir -p "$d/src" /tmp/dep-build \
 && curl -fsSL -o /tmp/dep.tgz https://github.com/koide3/gtsam_points/archive/refs/tags/v${GTSAM_POINTS_VER}.tar.gz \
 && echo "${GTSAM_POINTS_SHA256}  /tmp/dep.tgz" | sha256sum -c - \
 && tar -xzf /tmp/dep.tgz --strip-components=1 -C "$d/src" \
 && sed -i 's/add_library(gtsam_points SHARED/add_library(gtsam_points STATIC/' "$d/src/CMakeLists.txt" \
 && cd /tmp/dep-build \
 && cmake "$d/src" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$d" -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
      -DCMAKE_PREFIX_PATH=/opt/toolchains/deps/gtsam-4.3a0 -DBUILD_WITH_CUDA=OFF -DBUILD_WITH_TBB=OFF -DBUILD_WITH_OPENMP=ON -DBUILD_WITH_MARCH_NATIVE=OFF \
      -DCMAKE_CXX_FLAGS="-g -gdwarf-3" -DCMAKE_C_FLAGS="-g -gdwarf-3" \
 && make -j"$(nproc)" install \
 && cd / && rm -rf /tmp/dep-build /tmp/dep.tgz && chmod -R a+rX "$d"
ENV GTSAM_POINTS_PREFIX=/opt/toolchains/deps/gtsam_points-1.2.2

USER mayhem
WORKDIR /mayhem
COPY --chown=2000:2000 . /mayhem

RUN if [ -x /opt/mayhem/ccache/prefill ]; then /opt/mayhem/ccache/prefill bash mayhem/build.sh; \
    else bash mayhem/build.sh; fi

RUN if [ -f mayhem/test.sh ]; then bash mayhem/test.sh; else echo "no mayhem/test.sh"; fi

LABEL org.opencontainers.image.source="${REPO_URL}" \
      org.opencontainers.image.revision="${COMMIT}" \
      rlenv.tier="commit" \
      rlenv.source_date_epoch="${SOURCE_DATE_EPOCH}" \
      rlenv.user="mayhem"

USER mayhem
WORKDIR /mayhem
