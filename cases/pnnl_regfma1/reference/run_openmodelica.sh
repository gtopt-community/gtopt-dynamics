#!/bin/bash
# Regenerate the OpenIPSL references of the PNNL REGFM_A1 cases
# (reference/openipsl_*.csv): OpenIPSL's PNNL tests (and the limiter
# variants of PNNL_Limiters.mo) in OpenModelica 1.27.1.
#   OPENIPSL: checkout of https://github.com/OpenIPSL/OpenIPSL
#   WORK:     scratch dir (MSL 4 is installed into WORK/home on first use)
#   DOCKER:   docker command (default "docker"; "sudo -n docker" where
#             the user is not in the docker group)
set -euo pipefail
OPENIPSL=${OPENIPSL:?set OPENIPSL to an OpenIPSL checkout}
WORK=${WORK:?set WORK to a scratch directory}
DOCKER=${DOCKER:-docker}
here=$(cd "$(dirname "$0")" && pwd)
omhome=$WORK/home  # HOME inside the container
mkdir -p "$omhome"

cp "$here/run_openmodelica.mos" "$here/install_msl.mos" \
  "$here/PNNL_Limiters.mo" "$WORK/"
run() {
  $DOCKER run --rm -u "$(id -u):$(id -g)" -e HOME=/work/home \
    -v "$WORK":/work -v "$OPENIPSL":/openipsl:ro -w /work \
    openmodelica/openmodelica:v1.27.1-minimal omc "$1"
}
[ -d "$omhome/.openmodelica/libraries/Modelica 4.0.0+maint.om" ] \
  || run install_msl.mos
run run_openmodelica.mos
python3 "$here/select_columns.py" "$WORK" "$here"
