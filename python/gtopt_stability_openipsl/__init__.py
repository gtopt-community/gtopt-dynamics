# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""gtopt-dynamics case -> OpenIPSL Modelica model, and its OpenModelica run.

* :mod:`._export` -- a stability case (network + dyn side-cars + the
  engine's load flow) as one self-contained ``.mo`` of OpenIPSL
  components (``gtopt_stab_openipsl_export``);
* :mod:`._runner` -- export, simulate in OpenModelica (OMPython or a
  ``.mos`` script in docker ``openmodelica:v1.27.1-minimal``), compare
  with the ``gtopt_dyn`` trajectory and write the error table
  (``gtopt_stab_openipsl_run``);
* :mod:`._moparse` -- a parser of the Modelica subset of OpenIPSL tests
  and the structural (semantic) comparison of two models.

Equations are never copied: the exporter only instantiates OpenIPSL
classes (BSD-3) by name, with parameters mapped from the side-car.
"""

__all__ = ["__version__"]

__version__ = "0.1.0"
