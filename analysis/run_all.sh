#!/usr/bin/env bash
# Rerun the whole real-environment consistency analysis.
#
# Needs a Python 3 interpreter with open3d, numpy, scipy and matplotlib. Set
# ANALYSIS_PY to point at one, or let the script fall back to `python3`.
#
#   ANALYSIS_PY=/path/to/venv/bin/python ./run_all.sh
#
set -euo pipefail

cd "$(dirname "$0")/scripts"

PY="${ANALYSIS_PY:-python3}"

if ! "$PY" -c "import open3d, numpy, scipy, matplotlib" >/dev/null 2>&1; then
    cat >&2 <<'EOF'
error: the interpreter in use is missing at least one of open3d, numpy, scipy,
       matplotlib. Open3D is not packaged for apt; build a venv for it:

           python3 -m venv ~/o3dvenv
           ~/o3dvenv/bin/pip install open3d numpy scipy matplotlib
           ANALYSIS_PY=~/o3dvenv/bin/python ./run_all.sh

EOF
    exit 1
fi

for stage in 01_inventory 02_planes 03_scale 04_structure 05_failures; do
    echo "=== ${stage}"
    "$PY" "${stage}.py"
    echo
done

echo "figures -> ../figures/    json -> ../data/"
