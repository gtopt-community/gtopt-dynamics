#!/bin/bash
# Regenerate the OpenIPSL ULTC references (reference/openipsl_ULTC_*.csv):
# OpenIPSL Tests.Branches.Generic.ULTC in OpenModelica 1.27.1, as
# published and from a steady state (ULTC_ss.mo).
#   OPENIPSL: checkout of https://github.com/OpenIPSL/OpenIPSL (46b137b)
#   WORK:     scratch dir (MSL 4 is installed into WORK/home on first use)
set -euo pipefail
OPENIPSL=${OPENIPSL:?set OPENIPSL to an OpenIPSL checkout}
WORK=${WORK:?set WORK to a scratch directory}
here=$(cd "$(dirname "$0")" && pwd)
mkdir -p "$WORK/home"
cp "$here/run_openmodelica.mos" "$here/install_msl.mos" "$here/ULTC_ss.mo" "$WORK/"
docker run --rm -u "$(id -u):$(id -g)" -e HOME=/work/home \
  -v "$WORK":/work -v "$OPENIPSL":/openipsl:ro -w /work \
  openmodelica/openmodelica:v1.27.1-minimal omc install_msl.mos
docker run --rm -u "$(id -u):$(id -g)" -e HOME=/work/home \
  -v "$WORK":/work -v "$OPENIPSL":/openipsl:ro -w /work \
  openmodelica/openmodelica:v1.27.1-minimal omc run_openmodelica.mos
for n in ss published; do
  cp "$WORK/ULTC_${n}_res.csv" "$here/openipsl_ULTC_${n}.csv"
done
echo "references: $here/openipsl_ULTC_{ss,published}.csv"
