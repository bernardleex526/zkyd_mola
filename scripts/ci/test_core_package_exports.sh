#!/usr/bin/env bash

set -euo pipefail

repo_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd -P)
scratch=$(mktemp -d /tmp/zkyd-mola-core-export-XXXXXX)
trap 'rm -rf -- "$scratch"' EXIT

cmake -S "$repo_root/slam_core_api" \
  -B "$scratch/core-build" \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="$scratch/install"
cmake --build "$scratch/core-build" --target install -j2

cmake -S "$repo_root/slam_engine" \
  -B "$scratch/engine-build" \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="$scratch/install" \
  -DCMAKE_INSTALL_PREFIX="$scratch/install"
cmake --build "$scratch/engine-build" --target install -j2

cmake -S "$repo_root/system_tests/core_package_consumer" \
  -B "$scratch/consumer-build" \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="$scratch/install"
cmake --build "$scratch/consumer-build" -j2
"$scratch/consumer-build/core_package_consumer"
