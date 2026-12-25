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
- Los datos de casos y las trayectorias de referencia de `cases/` y
  `python/tests/data/` conservan la licencia de su fuente
  (PowerSimulationsDynamics.jl, OpenIPSL y PNNL: BSD-3-Clause; TOPS y las
  muestras COMTRADE: MIT; Dynawo y VeraGrid: MPL-2.0; STEPSS: Apache-2.0;
  Bangladesh 1995 y Quiroz et al.: CC BY 4.0; NESO: NESO Open Data
  Licence).  Cada directorio nombra el origen en su `README.md` y lleva
  el archivo de licencia (`LICENSE-*`) junto a los datos; la tabla por
  directorio está en [`LICENSING.md`](LICENSING.md).  Los demás casos son
  datos propios, o números transcritos de una publicación citada.
- Los archivos de casos de ANDES, los sistemas WECC de 179 y 240 barras y
  otros datos sin una licencia de redistribución clara no se incluyen;
  los documentos citan sólo los resultados de la comparación.
- `cases/psse_psd_wave1/reference/andes_*.csv.zst` es la salida de
  corridas propias del programa ANDES.  Sus entradas, `andes_*.dyn.json`,
  son casos propios de una máquina sobre la red de
  PowerSimulationsDynamics.jl, con parámetros de ese proyecto y de
  OpenIPSL (ambos BSD-3-Clause).  No contienen archivos de casos ni código
  de ANDES.  Los dos scripts que corren ANDES (`run_andes_wave1.py`, y
  `run_andes_init.py` en `cases/psse_genrou_knee`) son texto propio, lo
  usan como programa instalado aparte y no son parte de la compilación ni
  de las pruebas.
- La LU dispersa viene de gtopt. KLU (LGPL) y SuperLU sólo se cargan
  como plugins en tiempo de ejecución; Eigen (MPL-2.0) va compilado
  dentro.
- No se enlaza ni se porta código GPL (ANDES, PSAT). Esas herramientas
  sólo se usan como oráculos externos.

## Contacto de licenciamiento comercial

Marcelo Matus — <marcelomatusacuna@gmail.com>

Copyright (c) 2024-2026 Marcelo Matus y los colaboradores de
gtopt-dynamics.
