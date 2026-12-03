#!/usr/bin/env bash
# Aggregate the results and draw the figures (inside the artifact container).
#
#   ./scripts/aggregate_results.sh fig6a fig6b
#
# Writes the table (CSV) and the figure (PDF, PNG) of each figure to outputs/<figure>/.
set -euo pipefail

ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cd "$ROOT"
exec python3 tools/figures.py aggregate "$@"
