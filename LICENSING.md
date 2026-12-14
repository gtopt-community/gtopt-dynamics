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
- The reference trajectories in `cases/*/reference/` come from
  PowerSimulationsDynamics.jl (BSD-3-Clause) and TOPS (MIT). Each
  directory has a `README.md` with the origin, the commit and the
  license notice.
- The sparse LU comes from gtopt. KLU (LGPL) and SuperLU are only loaded
  as runtime plugins; Eigen (MPL-2.0) is compiled in.
- No GPL code (ANDES, PSAT) is linked or ported. Those tools are only
  used as external oracles.

## Commercial licensing contact

Marcelo Matus — <marcelomatusacuna@gmail.com>

Copyright (c) 2024-2026 Marcelo Matus and the gtopt-dynamics
contributors.
