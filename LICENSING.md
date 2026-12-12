# Licencia

gtopt-dynamics se distribuye con la misma licencia dual que
[gtopt](https://github.com/gtopt-community/gtopt)
(`SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial`):

- **AGPL-3.0-or-later** ([`LICENSE`](LICENSE)) para uso abierto;
- **licencia comercial** (`LicenseRef-gtopt-commercial`,
  [`LICENSE-COMMERCIAL.md`](LICENSE-COMMERCIAL.md)) para quien no
  pueda cumplir la AGPL.

Cada archivo fuente lleva el identificador SPDX en su cabecera.

## Excepción de plugins de solver

[`LICENSE-EXCEPTION.md`](LICENSE-EXCEPTION.md) reproduce, adaptada a este
repositorio, la excepción de plugins de solver de gtopt: un permiso
adicional bajo la AGPLv3 §7 para combinar el Programa con librerías de
optimización bajo EPL-2.0 (COIN-OR) o propietarias (CPLEX, Gurobi,
MindOpt, cuOpt/CUDA), o con módulos que se comunican con el Programa sólo
a través de la interfaz de solver-backend publicada en el repositorio de
gtopt. El núcleo dinámico de gtopt-dynamics no enlaza esas librerías (KLU
y SuperLU se cargan como plugins en tiempo de ejecución y Eigen se compila
dentro, cada uno bajo su propia licencia); la excepción cubre los casos en
que una construcción combine gtopt-dynamics con esos componentes.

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
