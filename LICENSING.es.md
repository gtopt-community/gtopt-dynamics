[English](LICENSING.md) | Español

# Licencia

gtopt-dynamics se distribuye con la misma licencia dual que
[gtopt](https://github.com/gtopt-community/gtopt)
(`SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial`):

- **AGPL-3.0-or-later** ([`LICENSE`](LICENSE)) para uso abierto;
- **licencia comercial** (`LicenseRef-gtopt-commercial`,
  [`LICENSE-COMMERCIAL.md`](LICENSE-COMMERCIAL.md)) para quien no
  pueda cumplir la AGPL.

Cada archivo fuente lleva el identificador SPDX en su cabecera.

## Sin excepción de enlazado

A diferencia de gtopt, este repositorio no necesita la excepción de
plugins de solver: el núcleo dinámico no enlaza librerías de
optimización. KLU (LGPL) y SuperLU se cargan como plugins en tiempo de
ejecución y Eigen (MPL-2.0) va compilado dentro, cada uno bajo su propia
licencia. Los backends de oráculo que gtopt carga de este repositorio se
gobiernan por la licencia de gtopt y su propia excepción de plugins.

## Terceros

- Las ecuaciones de modelos se portaron de PowerSimulationsDynamics.jl
  (BSD-3-Clause) y de TOPS (MIT), con atribución en los comentarios.
- Las trayectorias de referencia de `cases/*/reference/` son de
  PowerSimulationsDynamics.jl (BSD-3-Clause) y TOPS (MIT). Cada directorio
  tiene un `README.md` con el origen, el commit y el aviso de licencia.
- La LU dispersa viene de gtopt. KLU (LGPL) y SuperLU sólo se cargan
  como plugins en tiempo de ejecución; Eigen (MPL-2.0) va compilado
  dentro.
- No se enlaza ni se porta código GPL (ANDES, PSAT). Esas herramientas
  sólo se usan como oráculos externos.

## Contacto de licenciamiento comercial

Marcelo Matus — <marcelomatusacuna@gmail.com>

Copyright (c) 2024-2026 Marcelo Matus y los colaboradores de
gtopt-dynamics.
