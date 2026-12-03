#!/usr/bin/env bash
# Check the kernel, disk images, checkpoints and request traces under resources/
# against resources/MANIFEST.tsv (sizes and SHA-256).
#
# The files come with the Zenodo archive of the artifact (ntx-artifact.tar.xz,
# extracted with GNU tar so that the disk images stay sparse).
set -euo pipefail

ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
exec python3 - "$ROOT/resources" <<'EOF'
import csv, hashlib, os, sys

res = sys.argv[1]
rows = list(csv.DictReader(open(os.path.join(res, "MANIFEST.tsv")), delimiter="\t"))


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(1 << 23), b""):
            h.update(block)
    return h.hexdigest()


bad = 0
for r in rows:
    path = os.path.join(res, r["path"])
    if not os.path.exists(path):
        print("missing ", r["path"])
        bad += 1
    elif os.path.getsize(path) != int(r["bytes"]) or sha256(path) != r["sha256"]:
        print("mismatch", r["path"])
        bad += 1
print(f"{len(rows) - bad}/{len(rows)} files OK")
sys.exit(1 if bad else 0)
EOF
