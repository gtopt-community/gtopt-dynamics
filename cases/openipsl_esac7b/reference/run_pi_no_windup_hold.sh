#!/bin/bash
# Minimal reproducer: OpenIPSL's PI_No_Windup winds up at its limit
# (README, "Where the gap comes from").  Same setup as run_openmodelica.sh:
#   OPENIPSL=<OpenIPSL checkout> WORK=<scratch dir> ./run_pi_no_windup_hold.sh
set -euo pipefail
OPENIPSL=${OPENIPSL:?set OPENIPSL to an OpenIPSL checkout}
WORK=${WORK:?set WORK to a scratch directory}
here=$(cd "$(dirname "$0")" && pwd)
mkdir -p "$WORK/home"
cp "$here/pi_no_windup_hold.mo" "$here/pi_no_windup_hold.mos" "$here/install_msl.mos" "$WORK/"
docker run --rm -u "$(id -u):$(id -g)" -e HOME=/work/home \
  -v "$WORK":/work -v "$OPENIPSL":/openipsl:ro -w /work \
  openmodelica/openmodelica:v1.27.1-minimal omc install_msl.mos
docker run --rm -u "$(id -u):$(id -g)" -e HOME=/work/home \
  -v "$WORK":/work -v "$OPENIPSL":/openipsl:ro -w /work \
  openmodelica/openmodelica:v1.27.1-minimal omc pi_no_windup_hold.mos
echo "result: $WORK/pi_hold_res.csv (compare with pi_no_windup_hold_res.csv)"
