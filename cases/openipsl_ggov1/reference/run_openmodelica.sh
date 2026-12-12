#!/bin/bash
# Regenerate reference/openipsl_ggov1_fault.csv: OpenIPSL's GGOV1 test (Teng = 0)
# (load at constant impedance, GGOV1_Z.mo) in OpenModelica 1.27.1.
#   OPENIPSL: checkout of https://github.com/OpenIPSL/OpenIPSL
#   WORK:     scratch dir (MSL 4 is installed into WORK/home on first use)
set -euo pipefail
OPENIPSL=${OPENIPSL:?set OPENIPSL to an OpenIPSL checkout}
WORK=${WORK:?set WORK to a scratch directory}
here=$(cd "$(dirname "$0")" && pwd)
mkdir -p "$WORK/home"
cp "$here/GGOV1_Z.mo" "$here/run_openmodelica.mos" "$here/install_msl.mos" "$WORK/"
docker run --rm -u "$(id -u):$(id -g)" -e HOME=/work/home \
  -v "$WORK":/work -v "$OPENIPSL":/openipsl:ro -w /work \
  openmodelica/openmodelica:v1.27.1-minimal omc install_msl.mos
docker run --rm -u "$(id -u):$(id -g)" -e HOME=/work/home \
  -v "$WORK":/work -v "$OPENIPSL":/openipsl:ro -w /work \
  openmodelica/openmodelica:v1.27.1-minimal omc run_openmodelica.mos
echo "result: $WORK/ggov1_z_res.csv (columns selected into the reference by"
echo "the README's python snippet)"
