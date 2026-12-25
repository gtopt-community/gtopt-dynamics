English | [Español](LICENSING.es.md)

# License

gtopt-dynamics is distributed under the same dual license as
[gtopt](https://github.com/gtopt-community/gtopt)
(`SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial`):

- **AGPL-3.0-or-later** ([`LICENSE`](LICENSE)) for open use;
- **commercial license** (`LicenseRef-gtopt-commercial`,
  [`LICENSE-COMMERCIAL.md`](LICENSE-COMMERCIAL.md)) for those who
  cannot comply with the AGPL.

Every source file carries the SPDX identifier in its header.

## No linking exception

Unlike gtopt, this repository does not need the solver-plugin
exception: the dynamics core does not link optimization libraries.
KLU (LGPL) and SuperLU are loaded as runtime plugins and Eigen (MPL-2.0)
is compiled in, each under its own license. The oracle backends that
gtopt loads from this repository are governed by gtopt's license and
its own plugin exception.

## Third parties

- The model equations were ported from PowerSimulationsDynamics.jl
  (BSD-3-Clause) and from TOPS (MIT), with attribution in the comments.
- The case data and reference trajectories under `cases/` and
  `python/tests/data/` keep the license of their source.  Each directory
  names its origin in its `README.md` and carries the license file
  (`LICENSE-*`) next to the data:

  | source | license | directories |
  |---|---|---|
  | PowerSimulationsDynamics.jl | BSD-3-Clause | `cases/psd_*`, `psse_csvgn1`, `psse_hygov`, `psse_ieeest`, `psse_pss2a`, `psse_psd_wave1` |
  | OpenIPSL | BSD-3-Clause | `cases/openipsl_*`, `python/tests/data/openipsl_flat` |
  | PNNL REGFM_A1 results (through OpenIPSL) | BSD-3-Clause | `cases/pnnl_regfma1` |
  | TOPS | MIT | `cases/kundur_*` |
  | Dynawo (RTE) | MPL-2.0 | `cases/dynawo_*` |
  | VeraGrid | MPL-2.0 | `cases/pf2gtopt_ieee39`, `pf2gtopt_wscc9`, `ieee39_reduced_projection`, `ieee39_ufls` |
  | STEPSS Nordic test system | Apache-2.0 | `cases/stepss_nordic` |
  | IEEE DataPort, Bangladesh 1995 | CC BY 4.0 | `cases/bangladesh_1995` |
  | Quiroz et al. 2022 and 2023 (MDPI) | CC BY 4.0 | `cases/quiroz2022_sen_345mw`, `sen_2021_events` |
  | NESO, system frequency | NESO Open Data Licence | `cases/gb_nemo_2019` |
  | python-comtrade, comtrade (samples) | MIT | `python/tests/data/comtrade` |

  The other cases are our own data, or numbers retyped from a cited
  publication.
- ANDES case files, the WECC 179- and 240-bus systems and other data
  without a clear redistribution license are not included; the documents
  quote only the results of comparing against them.
- `cases/psse_psd_wave1/reference/andes_*.csv.zst` is the output of our
  own runs of the ANDES program.  Its inputs, `andes_*.dyn.json`, are our
  single-machine cases on the PowerSimulationsDynamics.jl network, with
  parameters of that project and of OpenIPSL (both BSD-3-Clause).  They
  contain no ANDES case file or code.  The two scripts that run ANDES
  (`run_andes_wave1.py`, and `run_andes_init.py` in
  `cases/psse_genrou_knee`) are our own text, call it as a separately
  installed program, and are not part of the build or the tests.
- The sparse LU comes from gtopt. KLU (LGPL) and SuperLU are only loaded
  as runtime plugins; Eigen (MPL-2.0) is compiled in.
- No GPL code (ANDES, PSAT) is linked or ported. Those tools are only
  used as external oracles.

## Commercial licensing contact

Marcelo Matus — <marcelomatusacuna@gmail.com>

Copyright (c) 2024-2026 Marcelo Matus and the gtopt-dynamics
contributors.
