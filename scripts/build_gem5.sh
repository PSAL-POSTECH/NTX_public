#!/usr/bin/env bash
# Build the gem5 binary used by every experiment (gem5/build/ARM/gem5.opt).
# Run inside the artifact container. Takes about 15 minutes with 64 parallel jobs.
#
#   ./scripts/build_gem5.sh            # uses all CPUs visible in the container
#   JOBS=16 ./scripts/build_gem5.sh
set -euo pipefail

ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
JOBS=${JOBS:-$(nproc)}
cd "$ROOT/gem5"
# USE_KVM=False matches the configuration of the binary used for the paper.
scons build/ARM/gem5.opt USE_KVM=False -j"$JOBS"
ls -l build/ARM/gem5.opt
