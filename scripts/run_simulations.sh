#!/usr/bin/env bash
# Run the simulations of one or more figures (inside the artifact container).
#
#   ./scripts/run_simulations.sh fig6a fig6b            # all runs of both figures
#   ./scripts/run_simulations.sh fig6a --dry-run        # list the runs without starting them
#   ./scripts/run_simulations.sh fig6a --only 'ntx-1c'  # a subset (regular expression)
#   MAX_PROCESSES=16 ./scripts/run_simulations.sh fig6a
#
# Each run is one gem5 process (one CPU; 1-22 GB of memory, see README). Up to MAX_PROCESSES
# runs execute at a time (default: all CPUs available to the container). Results go to
# outputs/<figure>/; finished runs are skipped, so the command can be restarted.
# Progress: outputs/runner.log, or ./scripts/run_simulations.sh --status <figure>...
set -euo pipefail

ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$ROOT"
if [ "${1:-}" = "--status" ]; then
  shift
  exec python3 tools/figures.py status "$@"
fi
[ -x gem5/build/ARM/gem5.opt ] || { echo "gem5 is not built: run ./scripts/build_gem5.sh" >&2; exit 1; }
[ -f resources/kernel/vmlinux ] || { echo "resources are missing: run ./scripts/get_resources.sh" >&2; exit 1; }
exec python3 tools/figures.py run "$@"
