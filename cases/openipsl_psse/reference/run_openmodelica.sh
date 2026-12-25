#!/bin/bash
# Regenerate the OpenIPSL reference trajectories of cases/openipsl_psse.
#   OPENIPSL: checkout of https://github.com/OpenIPSL/OpenIPSL (commit in
#             README.md); WORK: scratch dir (MSL 4 installed into
#             WORK/home on first use)
#   args:     wrapper names (ESST1A GENROE ...), default: every *_Z.mo here
# Each <NAME>_Z.mo is the OpenIPSL test with the load at constant
# impedance; the full result goes to WORK/<NAME>_res.csv and
# extract_reference.py selects the reference columns into <name>.csv.zst.
set -euo pipefail
OPENIPSL=${OPENIPSL:?set OPENIPSL to an OpenIPSL checkout}
WORK=${WORK:?set WORK to a scratch directory}
here=$(cd "$(dirname "$0")" && pwd)
img=openmodelica/openmodelica:v1.27.1-minimal
omhome=$WORK/home  # HOME inside the container
mkdir -p "$omhome"
names=("$@")
if [[ ${#names[@]} -eq 0 ]]; then
  for f in "$here"/*_Z.mo; do b=$(basename "$f" _Z.mo); names+=("$b"); done
fi
cp "$here/install_msl.mos" "$WORK/"
mos="$WORK/run_all.mos"
{
  echo 'loadModel(Modelica, {"4.0.0"}); getErrorString();'
  echo 'loadFile("/openipsl/OpenIPSL/package.mo"); getErrorString();'
  for n in "${names[@]}"; do
    cp "$here/${n}_Z.mo" "$WORK/"
    echo "loadFile(\"${n}_Z.mo\"); getErrorString();"
    echo "simulate(${n}_Z, stopTime=10, numberOfIntervals=2000, tolerance=1e-9, outputFormat=\"csv\", fileNamePrefix=\"${n}\"); getErrorString();"
  done
} > "$mos"
run() {
  docker run --rm -u "$(id -u):$(id -g)" -e HOME=/work/home \
    -v "$WORK":/work -v "$OPENIPSL":/openipsl:ro -w /work "$img" omc "$@"
}
compgen -G "$omhome/.openmodelica/libraries/Modelica 4.*" > /dev/null || run install_msl.mos
run run_all.mos
