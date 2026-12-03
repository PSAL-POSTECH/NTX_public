#!/usr/bin/env bash
# Run a command in the artifact container (default: an interactive shell).
#
#   ./scripts/docker_run.sh                          # shell in /ntx-artifact
#   ./scripts/docker_run.sh ./scripts/build_gem5.sh  # one command
#
# The repository is mounted at /ntx-artifact and the container runs with your
# user and group IDs, so every file it writes stays owned by you.
# Environment:
#   NTX_IMAGE        image name (default: ntx-gem5; ntx-rtl for hardware/run_table2.sh)
#   NTX_DOCKER_ARGS  extra `docker run` arguments, e.g. "--cpuset-cpus=0-31"
set -euo pipefail

ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
IMAGE=${NTX_IMAGE:-ntx-gem5}
TTY=()
if [ -t 0 ] && [ -t 1 ]; then TTY=(-it); fi
if [ $# -eq 0 ]; then set -- bash; fi

# shellcheck disable=SC2086  # NTX_DOCKER_ARGS is intentionally word-split
exec docker run --rm "${TTY[@]}" \
  -u "$(id -u):$(id -g)" -e HOME=/tmp \
  -v "$ROOT":/ntx-artifact -w /ntx-artifact \
  ${NTX_DOCKER_ARGS:-} "$IMAGE" "$@"
