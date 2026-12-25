#!/bin/bash
# Regenerate the OpenIPSL REECCU1 references (reference/openipsl_*.csv):
# OpenIPSL BESSPlant and its SOC variants in OpenModelica 1.27.1.
#   OPENIPSL: checkout of https://github.com/OpenIPSL/OpenIPSL
#   WORK:     scratch dir (MSL 4 is installed into WORK/home on first use)
set -euo pipefail
OPENIPSL=${OPENIPSL:?set OPENIPSL to an OpenIPSL checkout}
WORK=${WORK:?set WORK to a scratch directory}
here=$(cd "$(dirname "$0")" && pwd)
mkdir -p "$WORK/home"
cp "$here/run_openmodelica.mos" "$here/install_msl.mos" "$here/REECC1_Z.mo" "$WORK/"
docker run --rm -u "$(id -u):$(id -g)" -e HOME=/work/home \
  -v "$WORK":/work -v "$OPENIPSL":/openipsl:ro -w /work \
  openmodelica/openmodelica:v1.27.1-minimal omc install_msl.mos
docker run --rm -u "$(id -u):$(id -g)" -e HOME=/work/home \
  -v "$WORK":/work -v "$OPENIPSL":/openipsl:ro -w /work \
  openmodelica/openmodelica:v1.27.1-minimal omc run_openmodelica.mos
echo "results: $WORK/BESSPlant*_res.csv"
