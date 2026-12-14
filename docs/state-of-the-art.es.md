[English](state-of-the-art.md) | Español

# gtopt-dynamics — Estado del arte y recomendación

> Documento de investigación (noviembre 2026). Objetivo: definir cómo
> construir **gtopt-dynamics**, un conjunto de herramientas de análisis
> eléctrico para el SEN de Chile que va desde el flujo de potencia AC y los
> indicadores clásicos (cortocircuito IEC 60909 / ANSI, N-1, estabilidad de
> tensión PV/QV, pequeña señal) hasta un **simulador dinámico RMS (fasorial)
> en el dominio del tiempo** comparable a DIgSILENT PowerFactory RMS, NEPLAN o
> PSS/E, con EMT como posible extensión futura.
>
> Convención: las afirmaciones que no pudieron confirmarse contra una fuente
> primaria durante esta revisión se marcan **(no verificado)**. Versiones y
> fechas corresponden a lo observado en noviembre de 2026.

**Restricción de diseño del dueño del proyecto** (guía toda la sección 5):

> *Integrar, complementar y mejorar lo disponible; pero lo que haya que
> implementar, implementarlo directamente en C++ siguiendo la estructura y
> la filosofía del modelo de datos de gtopt.*

---

## Índice

1. [Panorama de herramientas](#1-panorama-de-herramientas)
2. [Núcleo matemático y numérico de un simulador RMS](#2-núcleo-matemático-y-numérico-de-un-simulador-rms)
3. [Fuentes de modelos y datos para Chile](#3-fuentes-de-modelos-y-datos-para-chile)
4. [Benchmarks de validación](#4-benchmarks-de-validación)
5. [Recomendación para gtopt-dynamics](#5-recomendación-para-gtopt-dynamics)
6. [Referencias](#6-referencias)

---

## 1. Panorama de herramientas

### 1.1 Tabla resumen (código abierto)

| Herramienta | Licencia | Lenguaje | Alcance | Dinámica RMS | Madurez / mantención 2025-26 |
|---|---|---|---|---|---|
| [pandapower](https://github.com/e2nIEE/pandapower) | BSD-3 ([PyPI](https://pypi.org/project/pandapower/)) | Python (numba) | PF AC, OPF, SC IEC 60909, estimación de estado, topología | No | Muy activa; v3.5.6 (oct-2026) |
| [power-grid-model](https://github.com/PowerGridModel/power-grid-model) | MPL-2.0 | C++ (núcleo) + Python/C API | PF, estimación de estado, cortocircuito; foco distribución, batch masivo | No | Muy activa (LF Energy) |
| [PyPSA](https://github.com/PyPSA/pypsa) | MIT | Python | Optimización/planificación, PF lineal y no lineal simple | No | Muy activa |
| [ANDES](https://github.com/CURENT/andes) | **GPL-3.0** | Python (SymPy → código numérico) | PF, TDS, eigenvalores, CPF, EE; lee PSS/E raw/dyr | **Sí** (GENROU, GENCLS, IEEE exciters, TGOV1/IEEEG1/HYGOV, PSS, REGC/REEC/REPC, …) | Activa; **v2.0.0 (mar-2026)** ([PyPI](https://pypi.org/project/andes/)) |
| [PowerSimulationsDynamics.jl](https://github.com/NREL-Sienna/PowerSimulationsDynamics.jl) | BSD-3 | Julia (DifferentialEquations.jl) | RMS, foco en IBR/grid-forming, eigenvalores | Sí | Activa (NREL Sienna) |
| [PowerDynamics.jl](https://github.com/JuliaEnergy/PowerDynamics.jl) | MIT (+ archivos MPL-2.0 derivados de Dynawo y BSD-3 de OpenIPSL) | Julia (ModelingToolkit + NetworkDynamics.jl) | RMS, modelos simbólicos | Sí | Reescrita 2024-25, proyecto OpPoDyn (2024-2027) |
| [VeraGrid](https://github.com/SanPen/VeraGrid) (ex-GridCal) | MPL-2.0 | Python | PF, OPF, SC desequilibrado, contingencias; "RMS simulation in positive sequence", "EMT en ABC" | Parcial (madurez no verificada) | Muy activa (>16 000 commits) |
| [DPsim](https://github.com/sogno-platform/dpsim) | MPL-2.0 | C++ + Python | PF, **fasor dinámico (DP)**, EMT, tiempo real (paso ≥ 50 µs) | Sí (DP / SP) | Activa (RWTH/SOGNO, LF Energy) |
| [ParaEMT](https://github.com/NREL/ParaEMT_public) | BSD-3 | Python (numba) | EMT nodal trapezoidal, gran escala con IBR | No (EMT) | Desarrollo; solver paralelo BBD deshabilitado (dependía de nxmetis) |
| [OpenModelica](https://openmodelica.org) + [OpenIPSL](https://github.com/OpenIPSL/OpenIPSL) | OSMC-PL/GPL-3 (OMC) (no verificado); OpenIPSL BSD-3 | Modelica | Biblioteca de modelos de fasor validados contra PSS/E y PSAT | Sí | Activa (ALSETLab, RPI) |
| [Dynaωo](https://github.com/dynawo/dynawo) | MPL-2.0 | C++ + Modelica | Estabilidad corto y largo plazo (DynaFlow, DynaWaltz, DynaSwing…) | Sí | Activa (RTE, LF Energy); v1.8.0 |
| [PowSyBl](https://www.powsybl.org) + powsybl-dynawo | MPL-2.0 | Java (+ pypowsybl) | Modelo de red IIDM, CGMES, PF (OpenLoadFlow), seguridad, integración con Dynawo | Vía Dynawo ([docs](https://powsybl.readthedocs.io/projects/pypowsybl/en/latest/user_guide/dynamic.html)) | Muy activa (RTE y otros TSOs) |
| [PSAT](http://faraday1.ucd.ie/psat.html) / Dome | GPL (PSAT); Dome no libre (no verificado) | MATLAB/Octave; Dome Python/C | PF, CPF, OPF, pequeña señal, TDS | Sí | PSAT sin desarrollo activo; Dome de uso académico (no verificado) |
| [MATPOWER](https://matpower.org) / MATDYN | BSD-3 | MATLAB/Octave | PF/OPF de referencia; MATDYN: TDS simple | Básica (MATDYN) | MATPOWER activo; MATDYN estancado (no verificado) |
| pypower-dynamics | BSD-3 (no verificado) | Python | TDS educacional sobre PYPOWER | Básica | Abandonado (no verificado) |
| [PowerModels.jl](https://github.com/lanl-ansi/PowerModels.jl) | BSD-3 | Julia/JuMP | Formulaciones OPF (AC, relajaciones) | No | Activa |
| [GridPACK](https://github.com/GridOPTICS/GridPACK) | BSD-2 | C++ (MPI/PETSc) + Python | PF, **dinámica HPC**, contingencias, EE; EMT en desarrollo | Sí | Activa (PNNL), v3.x |
| [OpenDSS](https://sourceforge.net/projects/electricdss/) | BSD-3 | Pascal/C++ (DSS C-API) | Distribución trifásica, series de tiempo, modo "dynamics" limitado | Limitada | Activa (EPRI) |

### 1.2 Comentarios por herramienta

**pandapower.** Referencia de facto en Python para flujo AC (Newton-Raphson,
con backend opcional power-grid-model), **cortocircuito IEC 60909**
(trifásico, monofásico, bifásico; máximo/mínimo, `ip`, `ith`, contribución de
generación estática) y estimación de estado. Sin dinámica. Licencia BSD:
compatible con cualquier esquema de licencia de gtopt. Es el candidato
natural para **validar** (o directamente usar) PF y SC.

**power-grid-model.** Núcleo C++ (MPL-2.0, Alliander/LF Energy) muy rápido en
cálculo masivo (batch) de PF/EE/SC, pensado para distribución trifásica. El
alcance del cortocircuito sigue IEC 60909 de manera simplificada (no
verificado en esta revisión). MPL-2.0 es copyleft débil a nivel de archivo:
se puede enlazar desde código propietario o permisivo siempre que las
modificaciones a archivos MPL se publiquen.

**ANDES (CURENT LTB).** Es el referente académico más completo en Python:
modelos definidos simbólicamente (SymPy), generación automática de código
numérico y Jacobianos, solución simultánea de la DAE con trapezoidal
implícito, lectura nativa de PSS/E `.raw`/`.dyr` (cada modelo implementado
queda automáticamente disponible desde `.dyr`), eigenvalores, CPF. Su
biblioteca incluye la **segunda generación de modelos genéricos WECC**
(REGCA1, REECA1, REPCA1 y variantes) y modelos de máquina/excitador/gobernador
estándar. **GPL-3.0**: no debe enlazarse ni derivarse código hacia el núcleo
C++ de gtopt; sí puede usarse como **oráculo externo de validación**
(proceso separado, comparación de trayectorias).

**PowerSimulationsDynamics.jl (NREL Sienna).** Biblioteca Julia BSD-3 con
modelos de máquina, inversores grid-following y grid-forming (droop, VSM,
dVOC), formulaciones de red algebraica y dinámica (líneas con dinámica
RL), y análisis de pequeña señal. Muy buena como **referencia de modelos de
IBR grid-forming**, relevante para el SEN (estudios recientes concluyen que
sin grid-forming el SEN 2030 no cumple recuperación dinámica de tensión;
ver §3). Licencia permisiva: se puede portar ideas/ecuaciones sin
restricción.

**PowerDynamics.jl.** Reescrita sobre ModelingToolkit/NetworkDynamics.jl; el
`LICENSE` actual es MIT, con archivos MPL-2.0 derivados de Dynawo y BSD-3 de
OpenIPSL. Interesante como ejemplo de **reutilización de modelos Modelica de
Dynawo/OpenIPSL** fuera de Modelica.

**VeraGrid (ex-GridCal).** Herramienta generalista (MPL-2.0) con GUI, PF, OPF,
SC desequilibrado, contingencias, importadores PSS/E, CGMES y PowerFactory
`.dgs` (importador DGS no verificado en esta revisión). Su README lista
"RMS simulation in positive sequence" y EMT trifásico, pero la madurez y
cobertura de modelos dinámicos estándar **no fue verificada**.

**DPsim.** C++ (MPL-2.0) con dominios EMT, **fasor dinámico** y fasor
estático (SP), orientado a co-simulación y tiempo real (VILLASnode). Útil
como referencia de **arquitectura C++** (componentes con `mnaApply*`,
solvers MNA con KLU) y para una futura extensión EMT/DP.

**ParaEMT (NREL).** EMT en Python/numba, formulación nodal trapezoidal,
casos de prueba Kundur, IEEE 9/39, WECC 179/240. Interesante para la fase
EMT; el solver paralelo BBD está deshabilitado.

**OpenModelica + OpenIPSL.** OpenIPSL es la biblioteca de fasores mejor
**documentada como validada contra PSS/E** (modelos GENROU, GENSAL, ESST1A,
IEEET1, HYGOV, GAST, PSS2A, REGC/REEC/REPC, etc., replicando PSS/E y PSAT).
BSD-3: sus **ecuaciones y casos de prueba son reutilizables** como
especificación de referencia para implementar en C++.

**Dynaωo (RTE).** Suite híbrida C++/Modelica (MPL-2.0): los modelos se
escriben en Modelica y se compilan a C++; el solver es propio (simplificado,
paso fijo, Euler implícito) o **SUNDIALS IDA**, con **KLU** (SuiteSparse)
para el álgebra lineal. RTE lo usa para estudios de planificación y de
seguridad; está integrado en PowSyBl (CGMES → IIDM → Dynawo). Es el
proyecto **industrial abierto más cercano** a lo que gtopt-dynamics
persigue y, por licencia MPL-2.0, se puede integrar como herramienta externa
o estudiar sus modelos.

**PowSyBl.** Ecosistema Java de TSOs europeos: modelo IIDM, importadores
CGMES/UCTE/PSS/E/MATPOWER, OpenLoadFlow, análisis de seguridad y simulación
dinámica vía Dynawo (`pypowsybl.dynamic`). Si se dispone de CGMES con perfil
DY, es la ruta más corta a una simulación dinámica abierta; el soporte de
lectura del perfil DY de CGMES por PowSyBl **no pudo verificarse**.

**GridPACK (PNNL).** C++ BSD-2 sobre PETSc/MPI para dinámica HPC
(contingencias dinámicas masivas). Referencia de **paralelismo de
contingencias** y de lectura PSS/E `.raw`/`.dyr` en C++.

**PSAT / Dome, MATPOWER / MATDYN, pypower-dynamics.** Valor principalmente
didáctico y como fuente de casos; no son base para una herramienta
industrial.

**PowerModels.jl, PyPSA.** Optimización; no aportan dinámica pero sí
formulaciones AC-OPF útiles si gtopt-dynamics incorpora redespacho
preventivo (SCOPF) a partir de resultados dinámicos.

**OpenDSS.** Distribución desequilibrada; fuera del alcance principal (SEN
de transmisión) salvo estudios de PMGD/generación distribuida.

### 1.3 Referentes comerciales

| Producto | Formatos dinámicos | Notas |
|---|---|---|
| DIgSILENT PowerFactory | `.pfd` (base), `.dgs` (texto), DSL (lenguaje de modelos), export PSS/E y CGMES | Herramienta oficial del CEN para RMS (Procedimiento de Modelación, §5.1.7). Solver RMS: trapezoidal implícito con paso adaptativo opcional (no verificado en detalle). |
| Siemens PSS/E | `.raw` (red), `.dyr` (dinámica), `.seq`, modelos de usuario `.dll` (FLECS) | Estándar de facto para intercambio de datos dinámicos; el CEN "podrá requerir" modelos genéricos RMS para PSS/E. |
| GE PSLF | `.epc`, `.dyd` | Usado en WECC; los modelos genéricos WECC se definen y validan en PSS/E y PSLF. |
| NEPLAN | formatos propios, import PSS/E/CGMES | Fuerte en Europa central. |
| MATLAB Simscape Electrical (ex-SimPowerSystems) | `.slx` | Contexto: modelos detallados de control; el CEN acepta Simulink compilado a DLL para EMTP. |
| EMTP / PSCAD | — | Herramientas EMT exigidas por el CEN (EMTP obligatorio, PSCAD opcional). |

---

## 2. Núcleo matemático y numérico de un simulador RMS

### 2.1 Formulación

El simulador RMS (fasorial, quasi-estacionario de la red) resuelve una DAE
semi-explícita de índice 1:

$$
\dot x = f(x, y, u, t), \qquad 0 = g(x, y, u, t)
$$

- $x$: estados de dispositivos (ángulo y velocidad de rotor, flujos
  $e'_q, e'_d, \psi''$, estados de AVR/PSS/gobernador, filtros y PLL de IBR…).
- $y$: algebraicas — tensiones fasoriales de barra ($V_r, V_i$ o $|V|,\theta$),
  corrientes de inyección, variables internas algebraicas de los modelos.
- $g$ contiene la ecuación de red $I(x,y) = Y_{bus} V$ y las ecuaciones
  algebraicas internas de los dispositivos.
- Índice 1 ⇔ $\partial g/\partial y$ no singular a lo largo de la trayectoria.
  Se pierde en colapso de tensión (punto de bifurcación silla-nodo) — lo que
  es informativo, no un bug.

### 2.2 Esquemas de solución

| Enfoque | Descripción | Quién lo usa |
|---|---|---|
| **Particionado (alternado)** | Integración explícita (p.ej. Euler modificado/RK2) de $x$ y solución de la red $Y V = I(x)$ entre pasos | PSS/E clásico (Euler modificado), PSLF, MATDYN, GridPACK (no verificado en detalle) |
| **Simultáneo implícito** | Discretizar $\dot x$ con trapezoidal y resolver $[x,y]$ juntos con Newton | ANDES, PowerFactory (no verificado en detalle), PSAT |
| **BDF de orden/paso variable** | IDA (SUNDIALS) sobre el residuo $F(t, z, \dot z) = 0$ | Dynawo (opcional), PowerSimulationsDynamics (vía DifferentialEquations.jl/IDA) |

Trapezoidal implícito (A-estable, sin amortiguamiento numérico artificial,
2º orden) aplicado a $\dot x = f$:

$$
x_{n+1} - x_n - \tfrac{h}{2}\big(f_{n+1} + f_n\big) = 0, \qquad g_{n+1} = 0
$$

Newton sobre $z=[x;y]$ con Jacobiano

$$
J = \begin{bmatrix} I - \tfrac{h}{2} f_x & -\tfrac{h}{2} f_y \\ g_x & g_y \end{bmatrix}.
$$

Recomendaciones prácticas:

- **Newton deshonesto (VDHN)**: reutilizar la factorización numérica entre
  iteraciones y pasos; refactorizar sólo ante eventos o no convergencia.
  Es la clave de rendimiento de PSS/E y PowerFactory.
- **Oscilaciones numéricas del trapezoidal** tras discontinuidades
  algebraicas (oscilación "ringing" en variables algebraicas): mitigar con
  1–2 pasos de Euler implícito tras cada evento (estrategia típica de
  EMTP/CDA) o con TR-BDF2.
- **Paso**: ½ ciclo (10 ms a 50 Hz) es habitual para electromecánico;
  ¼ ciclo (5 ms) o menos con IBR (controles de corriente rápidos, PLL).
  Paso variable con estimación de error local (BDF) acelera simulaciones
  largas (control de frecuencia, AGC, 60–600 s).
- **Multi-rate / dos escalas**: las simulaciones de control de frecuencia
  de largo plazo (como el ECF del CEN) toleran pasos de 50–100 ms en
  régimen post-transitorio.

### 2.3 Eventos y no linealidades no suaves

- Fallas (shunt a tierra con impedancia), aperturas/cierres, desconexión de
  generación/carga, cambios de taps, actuación de EDAC/EDAG (esquemas de
  desconexión automática de carga/generación del SEN) y protecciones.
- **Detección de eventos por raíces** (zero crossing con bisección o
  interpolación del polinomio de continuidad del integrador), reinicialización
  consistente de algebraicas tras el evento.
- **Limitadores**: distinguir *windup* (limitador a la salida, el integrador
  sigue integrando) de **anti-windup / non-windup** según IEEE 421.5-2016
  Anexo E: el estado se congela en el límite y sólo sale cuando la derivada
  cambia de signo. Implementar como estados híbridos con lógica explícita
  (ANDES tiene una buena taxonomía: `Limiter`, `AntiWindup`, `HardLimiter`,
  `Deadband`…).
- Bandas muertas con histéresis (gobernadores), *switches* de modo en IBR
  (LVRT/HVRT, congelamiento de PLL, prioridad de corriente reactiva en
  REEC), retrasos puros (aproximación Padé o buffer).

### 2.4 Inicialización desde el flujo de potencia

1. Resolver PF AC (incluyendo límites Q de PV).
2. Para cada máquina: con $(P, Q, V, \theta)$ calcular corriente, ángulo
   interno $\delta$, flujos y $E_{fd}$ inicial; luego el AVR hacia atrás
   ($V_{ref}$) y el gobernador ($P_{ref}$), el PSS en cero.
3. Para IBR: corrientes $I_p, I_q$ de REGC, referencias de REEC/REPC.
4. Cargas: convertir $P,Q$ del PF a coeficientes ZIP o motor de inducción
   (deslizamiento inicial).
5. **Verificación**: $\|f(x_0, y_0)\|_\infty < 10^{-6}$ (*flat run* de 10 s
   sin perturbación debe quedar plano). Es el primer test automático de cada
   modelo.

### 2.5 Red: Y-bus, inyecciones de corriente y frecuencia

- Red como $Y_{bus}$ constante salvo eventos, en coordenadas rectangulares
  (ecuaciones lineales en $V$) con dispositivos como **inyecciones de
  corriente** (Norton). Esto deja $g_y$ con la estructura de $Y_{bus}$ más
  bloques de dispositivo: muy disperso, apto para KLU.
- **Reducción de Kron** sólo para casos didácticos o eigenvalores pequeños;
  para 3000 barras es contraproducente (destruye la dispersión).
- **Frecuencia**: la red fasorial está referida a una frecuencia síncrona.
  Opciones: (a) referencia fija 50 Hz (velocidades de máquina en pu,
  $\omega_{COI}$ calculada como salida); (b) **marco de referencia COI**
  (centro de inercia) para evitar deriva angular en simulaciones largas;
  (c) dependencia de frecuencia de la red (reactancias $X\cdot\omega$) —
  PowerFactory lo ofrece opcionalmente (no verificado). Para IBR la
  frecuencia de barra se estima con PLL o derivada de ángulo filtrada
  (bloque "BusFreq" de PSS/E / ANDES).

### 2.6 Álgebra lineal dispersa

| Biblioteca | Licencia | Comentario |
|---|---|---|
| [KLU](https://github.com/DrTimothyAldenDavis/SuiteSparse) (SuiteSparse) | **LGPL-2.1+** (con licencia comercial disponible) | Estándar en circuitos/sistemas de potencia (Dynawo, DPsim, Xyce). Refactorización numérica sobre patrón fijo, muy rápida. |
| Eigen `SparseLU` | MPL-2.0 | Header-only, sin dependencia externa; más lenta que KLU para estas matrices (no verificado cuantitativamente). |
| SUNDIALS (IDA, KINSOL) | BSD-3 | Integra KLU, SuperLU_MT, y solvers iterativos; IDA es BDF orden 1–5. |
| SuperLU / SuperLU_MT | BSD-3 (variante) | Alternativa permisiva. |
| cuDSS / cuSOLVER (NVIDIA) | propietaria | Factorización dispersa en GPU; útil sólo para muchas contingencias en batch. |

### 2.7 Jacobianos: diferenciación automática

| Opción | Licencia | Encaje con gtopt (Clang 21, C++26) |
|---|---|---|
| **Diferenciación hacia adelante propia** (tipo `Dual<N>` plantilla) | propia | Modelos escritos como `template<class T> residual(...)`; Jacobiano local denso por dispositivo (≤ 20×20) y *scatter* al global. Cero dependencias. **Recomendado.** |
| [Enzyme](https://enzyme.mit.edu) | Apache-2.0 con excepción LLVM | Plugin de LLVM/Clang: AD a nivel IR, muy eficiente; requiere toolchain coincidente con Clang 21. Opcional. |
| [CppAD](https://github.com/coin-or/CppAD) | EPL-2.0 o GPL-2.0+ | Grabación de *tapes*; maduro pero más lento en evaluación repetida. |
| [SymEngine](https://github.com/symengine/symengine) | MIT | Diferenciación simbólica (lo que hace ANDES con SymPy) y generación de código C++ offline. |
| Jacobianos a mano | — | PSS/E y PowerFactory (DSL) los derivan; propenso a errores, verificar con diferencias finitas en tests. |

Estrategia sugerida: AD hacia adelante propia en el código del modelo +
test unitario de cada modelo comparando contra diferencias finitas centradas.

### 2.8 Análisis de pequeña señal

Linealizar en el punto de equilibrio y eliminar algebraicas:

$$
A = f_x - f_y\, g_y^{-1} g_x .
$$

- Para ~10⁴ estados, el cálculo denso (LAPACK `dgeev`) es factible
  (minutos); para modos de interés usar métodos dispersos sobre el
  **pencil generalizado** $(\begin{smallmatrix} f_x & f_y \\ g_x & g_y
  \end{smallmatrix}, \begin{smallmatrix} I & 0\\0&0\end{smallmatrix})$ con
  *shift-invert* (Arnoldi; [Spectra](https://github.com/yixuan/spectra), MPL-2.0,
  o ARPACK-ng, BSD-3) alrededor de frecuencias 0.1–2 Hz (modos
  inter-área; el SEN, por su longitud ~3000 km, tiene modos inter-área
  norte–sur relevantes).
- Salidas: amortiguamiento, factores de participación, *mode shapes*,
  residuos para sintonía de PSS.

### 2.9 Rendimiento objetivo para el SEN (~3000 barras, ~500 máquinas)

Estimación de tamaño (orden de magnitud):

| Bloque | Estados por unidad | Unidades | Estados |
|---|---|---|---|
| Máquina 6º orden (GENROU) | 6 | ~500 | 3 000 |
| AVR + PSS + gobernador | ~10 | ~500 | 5 000 |
| IBR (REGC/REEC/REPC + PLL) | ~15 | ~300 | 4 500 |
| Cargas dinámicas (motores) | 2–3 | ~100 | 300 |
| **Total diferenciales** | | | **~13 000** |
| Algebraicas (red rectangular + internas) | | | **~10 000** |

- Sistema de Newton de ~25 000 incógnitas y ~150 000 no ceros; una
  refactorización KLU de este tamaño toma del orden de milisegundos (no
  verificado; estimación por escalamiento de casos publicados).
- Meta **G-perf-1**: 20 s simulados con paso 5 ms (4 000 pasos) en
  **< 20 s de pared en un núcleo** (más rápido que tiempo real), con VDHN.
- Meta **G-perf-2**: barrido N-1 dinámico de ~3000 contingencias en < 1 h
  en una máquina de 32 núcleos (paralelismo por contingencia, como
  GridPACK; reutilizar `WorkPool` de gtopt).
- **GPU**: la evidencia (GridPACK, estudios de cuDSS) indica que para un
  único caso de este tamaño la GPU no compensa; sí para *batch* de
  contingencias o para evaluación vectorizada de residuos de miles de
  dispositivos idénticos. Postergar; diseñar estructuras SoA por tipo de
  modelo para no cerrar la puerta (gtopt ya tiene `gpu_monitor`).

---

## 3. Fuentes de modelos y datos para Chile

### 3.1 Bases de datos DIgSILENT publicadas por el CEN — **sí existen**

El Coordinador publica en
[Modelación del SEN](https://www.coordinador.cl/modelacion-sen/) bases de
datos del SEN **en formato DIgSILENT PowerFactory**, por horizonte:

- [Operación](https://www.coordinador.cl/modelacion-sen/documentos/bd-operacion/)
  (2021–2026): estado actual del sistema, con proyectos que entraron en
  operación en el último mes, registro de cambios; publicación ~mensual
  (archivos ZIP del tipo `2610-BD-OP-COORD-…zip`).
- Corto plazo (2021–2025),
  [Mediano plazo](https://www.coordinador.cl/modelacion-sen/documentos/mediano-plazo/)
  (hasta 5 años), Largo plazo (2020–2025).
- [Calendario de publicación](https://www.coordinador.cl/modelacion-sen/documentos/calendario/).
- Bases asociadas a estudios: p. ej.
  [Estudios de inercia y cortocircuito 2025–2030 (PowerFactory)](https://www.coordinador.cl/desarrollo/documentos/estudios-de-planificacion/estudios-de-inercia-y-cortocircuito/estudios-2025-2030-digsilent-power-factory/),
  [Propuesta de expansión 2021](https://www.coordinador.cl/desarrollo/documentos/desarrollo-de-la-transmision/propuesta-de-expansion-de-transmision-del-sen-2021/propuesta-2021/bases-de-datos/),
  [Estudio de operación sin centrales a carbón](https://www.coordinador.cl/desarrollo/documentos/estudios-de-planificacion/estudio-de-operacion-y-desarrollo-del-sen-sin-centrales-a-carbon/base-datos-estudio-operacion-y-desarrollo-sen-sin-centrales-a-carbon/).

La descarga aparenta ser **abierta, sin registro**. No se verificó: la
versión de PowerFactory requerida, si el ZIP contiene `.pfd` exportado
completo, ni si incluye **todos los modelos dinámicos** (DSL) o sólo los
genéricos. Trabajos de título recientes (USM 2026, UdeC 2025-2026) usan
bases del CEN en PowerFactory para simulaciones dinámicas del SEN 2030
([USM](https://repositorio.usm.cl/bitstreams/2a65afb2-93df-4a8a-9a5a-14b591bc96e5/download),
[UdeC](https://repositorio.udec.cl/bitstreams/6a83ee1d-0aec-4648-82c7-3d3ff507fd81/download)),
lo que sugiere que sí contienen dinámica (no verificado directamente).

**Limitación práctica**: leer un `.pfd` exige una licencia de PowerFactory
(formato binario propietario). Rutas de extracción:

1. **Export DGS** (formato de intercambio de texto de DIgSILENT, tablas por
   clase `ElmTerm`, `ElmLne`, `ElmSym`, `TypSym`, `ElmDsl`…) → parser
   propio en Python/C++ (`pf2gtopt`, análogo a `plp2gtopt`). Requiere una
   licencia PF sólo para exportar una vez por versión de base.
2. **API Python de PowerFactory** (`powerfactory` module) para volcar objetos
   y parámetros de modelos compuestos (`ElmComp`/`BlkDef`) a JSON.
3. **Export PSS/E** `.raw` + `.dyr` desde PowerFactory: la red se exporta
   bien; la exportación de modelos dinámicos sólo funciona para modelos
   con equivalente estándar PSS/E (no verificado en detalle).
4. **Export CGMES** (IEC 61970-600 / ENTSO-E CGMES 2.4.15 / 3.0) con perfil
   **DY** (IEC 61970-302, modelos de dinámica estándar): PowerFactory exporta
   CGMES; el soporte de perfil DY y su cobertura **no verificados**.

### 3.2 Infotécnica y la obligación de modelos genéricos

El
[Procedimiento de Modelación y Homologación de Instalaciones del SEN](https://www.coordinador.cl/wp-content/uploads/2022/03/Procedimiento-Modelacion-y-Homologacion-de-Instalaciones-del-SEN-Version-1.pdf)
(v1, 2022; reemplaza la Guía "Homologación de modelos dinámicos" v3 de 2019)
establece:

- Para RMS, cada instalación entrega **dos clases de modelo**: uno detallado
  y uno **equivalente estándar o genérico "de uso público (por ejemplo:
  modelos de librería IEEE, IEC, WECC, etc.)"**, no encriptado, agregado y
  escalable (§5.1.1–5.1.2).
- Citando el **Art. 6-24 de la NTSyCS**, "los modelos de la instalación
  deben ser publicados en un formato tal que cualquier usuario pueda
  modelarlo en una herramienta distinta a la empleada por el Coordinador.
  Para tal efecto, se utilizarán los modelos estándares genéricos de los
  modelos RMS, los que deberán estar cargados en la base de datos
  **Infotécnica** junto a toda la documentación".
- Software exigido: PowerFactory (RMS) y EMTP (EMT); el CEN puede requerir
  además el modelo genérico en **PSS/E** (RMS) y PSCAD (EMT) (§5.1.7).

**Consecuencia directa para gtopt-dynamics**: la normativa chilena
garantiza la existencia pública de parámetros de **modelos genéricos IEEE/
IEC/WECC** para cada instalación relevante. Implementar fielmente esa
biblioteca estándar (y un importador de Infotécnica) da acceso a datos
dinámicos del SEN **sin depender de DSL propietario**. La cobertura real y
el formato de descarga en Infotécnica deben verificarse (no verificado:
existencia de API o export masivo).

### 3.3 Estudios del CEN útiles como referencia

- **Estudio de Control de Frecuencia y Determinación de Reservas (ECF)**,
  NTSyCS Título 6-8 / NT SSCC Título 3-2: simulaciones RMS de
  contingencias de generación, evolución de frecuencia, nadir, RoCoF,
  reservas CPF/CSF. Fuente principal para validar respuesta en frecuencia
  (no se localizó la edición 2026 en esta revisión).
- **Estudio de Control de Tensión y Requerimientos de Potencia Reactiva**
  (resultados preliminares jun-2026,
  [nota de prensa](https://www.reporteminero.cl/noticia/noticias/2026/06/coordinador-descarta-riesgo-de-colapso-de-tension-pero-alerta-por-elevados-requerimientos-de-potencia-reactiva-en-el-sen)):
  referencia para curvas PV/QV.
- **Estudios de inercia y cortocircuito 2025–2030**: referencia para
  validar IEC 60909 y nivel de cortocircuito (SCR) en zonas con alta
  penetración IBR.
- **EAS** (Estudio de Análisis de Seguridad / Esquemas de Desconexión
  Automática) y estudios de EDAC/EDAG: eventos con desconexión de carga.
- **Informes de fallas** (EAF) del CEN, en particular el apagón total del
  25-feb-2025 (detalles de secuencia no verificados en esta revisión):
  registros reales para validación post-evento.

### 3.4 Rutas de importación en otras herramientas

| Herramienta | PSS/E raw/dyr | CGMES (incl. DY) | PowerFactory |
|---|---|---|---|
| ANDES | Sí (raw v32/33, dyr) | No (no verificado) | No |
| PowSyBl / Dynawo | raw sí (PowSyBl); dinámica vía DSL de Dynawo | CGMES EQ/SSH/TP/SV sí; DY no verificado | No |
| VeraGrid | raw sí | Sí (estático) | DGS (no verificado) |
| pandapower | Converter MATPOWER/PSS/E parcial (no verificado) | Converter CGMES estático | Converter PowerFactory vía API PF (`pandapower.converter.powerfactory`) (no verificado) |
| OpenIPSL | Vía herramientas externas (no verificado) | Vía CIM2Modelica (no verificado) | No |

---

## 4. Benchmarks de validación

| Caso | Tamaño | Uso | Fuente de referencia |
|---|---|---|---|
| SMIB (máquina–barra infinita) | 2 barras | Unitario de cada modelo de máquina/AVR/PSS | Kundur (1994) Ej. 13.2; OpenIPSL |
| IEEE 9 barras (WSCC 3 máq.) | 9 / 3 | Primer caso multimáquina; falla trifásica | Anderson & Fouad; ANDES `ieee9`; ParaEMT |
| Kundur 2 áreas | 11 / 4 | Modo inter-área, PSS | Kundur Ej. 12.6; IEEE PES TR-18 |
| IEEE 14 dinámico | 14 / 5 | Pequeña señal, AVR | IEEE PES TR-18 |
| IEEE 39 (New England) | 39 / 10 | Estabilidad transitoria, eigenvalores | IEEE PES TR-18; OpenIPSL; ANDES |
| IEEE 68 (NETS-NYPS) | 68 / 16 | Inter-área, PSS | IEEE PES TR-18 |
| NPCC 140 barras | 140 / 48 | Escala media, PST (Chow) | Power System Toolbox (no verificado) |
| WECC 179 barras | 179 / 29 | Sistema largo/radial (análogo al SEN) | ANDES, ParaEMT, PSS/E |
| WECC 240 barras (reducido) | 240 | Con IBR, modelos WECC genéricos | NREL (ParaEMT) |
| ACTIVSg2000 / ACTIVSg10k (sintéticos Texas A&M) | 2 000 / 10 000 | **Escala SEN**, raw+dyr públicos | [Electric Grid Test Case Repository](https://electricgrids.engr.tamu.edu) |
| Casos WECC REGC/REEC/REPC | planta única | Validación de modelos IBR 2ª gen. | Guías WECC REMTF (PSS/E y PSLF) |

Referencia clave: **IEEE PES TR-18 (2015)**, *Benchmark Systems for
Small-Signal Stability Analysis and Control* (Canizares et al.), con datos
y resultados de eigenvalores de referencia para Kundur 2 áreas, IEEE 14,
39, 68 y otros.

### 4.1 Estrategia de validación cruzada

1. **Por modelo (unitaria)**: SMIB + escalón de $V_{ref}$, $P_{ref}$,
   falla; comparar con OpenIPSL (BSD-3, ejecutar en OpenModelica) y ANDES
   (proceso externo). Tolerancia: error RMS < 1 % de la excursión.
2. **Por sistema**: IEEE 9/39, Kundur, WECC 179 contra ANDES, Dynawo y,
   cuando estén publicadas, trazas PSS/E.
3. **Pequeña señal**: modos de TR-18 dentro de ±1 % en frecuencia y
   ±0.5 pp en amortiguamiento.
4. **SEN**: (a) PF contra PowerFactory (tensiones y flujos de la base
   CEN exportada); (b) cortocircuitos contra el estudio de inercia y
   cortocircuito; (c) respuesta en frecuencia (nadir, RoCoF, tiempo a
   nadir, frecuencia de establecimiento) contra los casos del **ECF**;
   (d) eventos reales (EAF, registros PMU/WAMS del CEN cuando existan).
5. **Regresión**: cada trayectoria de referencia se guarda en Parquet con
   *fingerprint* (análogo a `gtopt_check_output`) y se compara en CI.

---

## 5. Recomendación para gtopt-dynamics

### 5.1 Decisión: integrar lo existente, implementar lo nuevo en C++26 al estilo gtopt

| Capa | Decisión | Herramienta / implementación |
|---|---|---|
| PF AC (Newton) | **Integrar primero, luego núcleo C++ propio** | Fase 1: pandapower / power-grid-model como referencia y como *backend* Python. Un PF C++ propio es necesario de todos modos para **inicializar la DAE** dentro del mismo proceso y compartir $Y_{bus}$, así que se implementa en C++ y se valida contra pandapower. |
| Cortocircuito IEC 60909 / ANSI | **Integrar** | pandapower (BSD-3) como motor de cálculo en Python; si se requiere en C++ (N-1 masivo, SCR), portar IEC 60909 sobre el mismo $Y_{bus}$ C++ con validación contra pandapower. |
| Contingencias estáticas N-1, PV/QV | C++ sobre el PF propio | CPF (predictor–corrector) en C++; validar contra ANDES/pandapower. |
| **Motor RMS DAE, biblioteca dinámica, pequeña señal** | **Implementar en C++26** | Núcleo nuevo, estructura gtopt. |
| EMT | Más adelante | Referencias DPsim (MPL-2.0) y ParaEMT (BSD-3). |
| Validación | **Externo, nunca enlazado** | ANDES (GPL-3), OpenIPSL/OpenModelica, Dynawo/PowSyBl, PowerFactory (resultados CEN). |
| Contribuir *upstream* | Sí | Correcciones a pandapower/power-grid-model (casos SEN, bugs de SC); casos SEN y comparaciones a OpenIPSL/ANDES. |

¿Por qué no adoptar Dynawo o ANDES como motor? Dynawo es lo más cercano a
nivel industrial, pero su modelado en Modelica + cadena de compilación
OpenModelica es ajena al modelo de datos de gtopt y a su toolchain; ANDES es
Python y GPL-3. Ambos se usan como **referencia de validación y fuente de
ecuaciones** (Dynawo MPL-2.0 y OpenIPSL BSD-3 permiten estudiar y reimplementar
con atribución; con ANDES, implementar desde las normas/papers originales —
IEEE 421.5, informes WECC — y no transcribir su código).

### 5.2 Lo que ya ofrece gtopt (lectura del código)

Revisado en el árbol `include/gtopt/` de gtopt:

- **Elementos como `struct` agregados** (`Bus`, `Generator`, `Line`,
  `Demand`, …) con `Uid uid`, `Name name`, `OptActive active`, `OptName
  type/description`, referencias foráneas `SingleId bus` (uid o nombre) y
  campos opcionales `OptReal`, `OptTRealFieldSched` (por etapa) u
  `OptTBRealFieldSched` (por etapa×bloque), donde `FieldSched<T> =
  std::variant<T, Vector, FileSched>` (escalar, arreglo inline o archivo
  Parquet/CSV).
- **Contratos JSON** con daw-json-link en `include/gtopt/json/json_<elem>.hpp`
  (`json_data_contract<T>` con `json_variant_null<"pmax", …>` y
  `to_json_data`).
- **`System`** con `Array<Bus> bus_array`, `Array<Generator>
  generator_array`, `Array<Line> line_array`, … y elementos auxiliares que
  referencian a otros por `SingleId` (p.ej. `InertiaProvision{SingleId
  generator; OptReal inertia_constant, rated_power;}` — **el patrón exacto a
  imitar para la dinámica**).
- **Capa LP** `*_lp.hpp/cpp`: `GeneratorLP : CapacityObjectLP<Generator>`
  con `add_to_lp(SystemContext&, const ScenarioLP&, const StageLP&,
  LinearProblem&)` y `add_to_output(OutputContext&)`; nombres de columnas
  como `static constexpr std::string_view`.
- **Solvers como plugins** (`libgtopt_solver_*.so`) detrás de la interfaz
  abstracta `SolverBackend` (`solver_backend.hpp`, sin dependencias de
  librerías externas, con `k_solver_abi_version`) y `SolverRegistry`.
- `WorkPool` para paralelismo, salida Parquet, `Line` ya tiene
  `resistance`, `reactance` [Ω] y `voltage` [kV]; `Bus` tiene `voltage`
  [kV] y `type` (`"pq"/"pv"/"slack"`).

Faltan para AC/dinámica: susceptancia de carga de línea, transformadores
(tap, desfase, $X$ en pu de su base), shunts de barra, $Q_{min}/Q_{max}$ y
$V_{set}$ de generador, base MVA de máquina, impedancias de secuencia
cero/negativa (para IEC 60909 asimétrico).

### 5.3 Modelo de datos propuesto (C++26, estilo gtopt)

Repositorio `gtopt-dynamics` con la misma estructura que `gtopt-market`
(`include/gtopt_stability/`, `source/`, `standalone/`, `test/`, `scripts/`,
`cases/`), enlazando la biblioteca `gtopt` para el modelo de datos.
Los datos dinámicos van en un **side-car JSON** `*.dyn.json` (igual que el
`*.market.json` de gtopt-market) que referencia por `uid`/nombre los
elementos del `planning.json` de gtopt.

**(a) Atributos AC/secuencia faltantes** — dos opciones: (i) añadir campos
`Opt*` en gtopt *upstream* (`Line::charging`, `Generator::qmin/qmax`, …),
lo que no rompe el LP porque son opcionales; o (ii) elementos side-car
`AcBus`, `AcBranch`, `AcGenerator`, `Transformer`, `Shunt`. Recomendado:
**(i) para lo genérico** (shunts, carga de línea, transformadores) y
**(ii) para lo exclusivo de estabilidad**.

**(b) Elementos dinámicos** — patrón `InertiaProvision`:

```cpp
namespace gtopt::stab
{
/// Máquina síncrona: GENCLS / GENSAL / GENROU / 6º orden (Sauer-Pai).
struct SyncMachine
{
  static constexpr LPClassName class_name {"SyncMachine"};

  Uid uid {unknown_uid};
  Name name {};
  OptActive active {};
  OptName description {};

  SingleId generator {unknown_uid};  ///< FK a gtopt::Generator
  Name model {"genrou"};             ///< "gencls" | "gensal" | "genrou" | "sixth"

  OptReal mbase {};   ///< Base de máquina [MVA]
  OptReal h {};       ///< Constante de inercia [s]
  OptReal d {};       ///< Amortiguamiento [pu]
  OptReal ra {}, xd {}, xq {}, xdp {}, xqp {}, xdpp {}, xl {};  ///< [pu mbase]
  OptReal td0p {}, tq0p {}, td0pp {}, tq0pp {};                 ///< [s]
  OptReal s10 {}, s12 {};  ///< Saturación (formato PSS/E)
};

/// Excitador IEEE 421.5 — parámetros tipados por modelo.
struct Sexs  { OptReal tb_ta, tb, k, te, emin, emax; };
struct Ieeet1 { /* … */ };
struct Esst1a { /* … */ };
struct Esac7b { /* … */ };
struct Exciter
{
  Uid uid {unknown_uid};
  Name name {};
  OptActive active {};
  SingleId machine {unknown_uid};  ///< FK a SyncMachine
  std::variant<Sexs, Ieeet1, Esst1a, Esac7b> params {};  ///< etiqueta "model"
};

struct Governor  { /* TGOV1, HYGOV, GAST, IEEEG1 — mismo patrón */ };
struct Pss       { /* IEEEST, PSS2A/PSS2B */ };
struct IbrPlant  { /* REGC_A/B/C + REEC_A/B/D + REPC_A; FK generator */ };
struct LoadModel { /* ZIP, CMPLDW simplificado, motor de inducción; FK demand */ };

struct DynamicSystem
{
  Array<SyncMachine> sync_machine_array {};
  Array<Exciter> exciter_array {};
  Array<Governor> governor_array {};
  Array<Pss> pss_array {};
  Array<IbrPlant> ibr_plant_array {};
  Array<LoadModel> load_model_array {};
  Array<Event> event_array {};  ///< fallas, aperturas, escalones
};
}  // namespace gtopt::stab
```

- Contratos `json_<elem>.hpp` con daw-json-link; el `variant` de parámetros
  se mapea con variante etiquetada por `"model"` (`json_tagged_variant`).
- Parámetros escalares (`OptReal`), no `FieldSched`: la dinámica simula un
  *snapshot*. El *snapshot* (despacho) se toma del `planning.json` + salida
  de gtopt para un (escenario, etapa, bloque) dado, o desde gtopt-market.
- **Importador `.dyr`** (C++ o Python `dyr2gtopt`): cada registro PSS/E
  `IBUS 'GENROU' ID p1 … pN /` se mapea 1:1 a un elemento tipado; el orden
  de parámetros PSS/E se documenta en un `constexpr` array de nombres por
  modelo, de modo que el JSON side-car y el `.dyr` sean **bidireccionales**
  (exportar `.dyr` permite correr el mismo caso en ANDES/PSS/E para
  validar). Análogos: `raw2gtopt`, `pf2gtopt` (DGS), `infotecnica2gtopt`.

**(c) Capa de ensamblaje DAE** — análoga a la capa LP:

| LP (existente) | DAE (propuesto) |
|---|---|
| `GeneratorLP`, `generator_lp.cpp` | `SyncMachineDae`, `sync_machine_dae.cpp` |
| `add_to_lp(SystemContext&, ScenarioLP&, StageLP&, LinearProblem&)` | `add_to_dae(DaeContext&, DaeProblem&)` → registra índices de estados/algebraicas y patrón de dispersión |
| `LinearProblem` (columnas, filas, coeficientes) | `DaeProblem` (vectores $x$, $y$, patrón CSC fijo de $J$) |
| — | `initialize(const PfSolution&, DaeState&)` |
| — | `template<class T> residual(t, x, xdot, y, std::span<T> r)` (instanciado con `double` y con `Dual<N>`) |
| — | `on_event(const Event&, DaeState&)`, `roots(...)` para limitadores/eventos |
| `add_to_output(OutputContext&)` | `add_to_output(TrajectoryContext&)` → Parquet por variable/tiempo |

Cada tipo de modelo se agrupa en un contenedor SoA (`std::vector` por
parámetro) para evaluación vectorizada; los Jacobianos locales se
obtienen por AD hacia adelante y se dispersan en una CSC global de
patrón fijo calculada una sola vez.

**(d) Backend de integración como plugin** — imitar `SolverBackend`:

```cpp
inline constexpr int k_dae_solver_abi_version = 1;

class DaeSolverBackend
{
public:
  virtual ~DaeSolverBackend() = default;
  virtual std::string_view name() const noexcept = 0;
  virtual bool setup(const DaeProblem& problem, const DaeOptions& opts) = 0;
  virtual StepOutcome step_to(double t_out, DaeState& state) = 0;
  virtual void reinit(const DaeState& state) = 0;  // tras eventos
};
```

- Integrador **incorporado** (núcleo): trapezoidal implícito + Euler
  implícito post-evento + VDHN, con solver lineal intercambiable.
- Plugin `libgtopt_dae_ida.so`: SUNDIALS IDA (BSD-3) para paso variable y
  simulaciones largas (control de frecuencia).
- Solver lineal: **Eigen `SparseLU`** (MPL-2.0) en el núcleo por defecto;
  **KLU** (LGPL-2.1+) como plugin `libgtopt_linsolve_klu.so` cargado
  dinámicamente — mantiene el núcleo libre de obligaciones LGPL de
  enlace estático.

**(e) Capas y binarios**

```
gtopt (modelo de datos, JSON, Parquet, WorkPool, plugins)
  └─ gtopt-dynamics
       ├─ ac/        Y-bus, PF Newton (polar/rectangular), CPF, PV/QV
       ├─ sc/        IEC 60909 / ANSI C37 (validado contra pandapower)
       ├─ linear/    linealización, eigenvalores, participación
       ├─ dae/       DaeProblem, integradores, eventos, backends
       ├─ models/    sync_machine, exciters, governors, pss, ibr, loads
       ├─ io/        dyr, raw, dgs, infotécnica, export dyr
       └─ standalone/gtopt_dyn  (pf | sc | n1 | pv | qv | ssa | tds)
```

### 5.4 Hoja de ruta de modelos priorizada para el SEN

| Prioridad | Modelos | Justificación SEN |
|---|---|---|
| P0 | GENCLS, GENROU, GENSAL; SEXS, IEEET1, ESST1A; TGOV1, **HYGOV**, GAST, IEEEG1; ZIP; IEEEST | Térmicas e hidráulicas convencionales; inercia y CPF |
| P0 | **REGC_A, REEC_A, REPC_A** (+ REGC_B/C, REEC_D, WTGT/WTGA para eólica tipo 3/4) | >40 % de capacidad IBR; modelos genéricos exigidos por el CEN |
| P1 | ESAC7B, ESST4B, PSS2A/PSS2B, IEEEG3/WEHGOV, GGOV1 | Excitadores modernos y PSS de centrales mayores; ciclos combinados |
| P1 | Motores de inducción, CMPLDW simplificado | Cargas mineras del norte |
| P1 | EDAC/EDAG por subfrecuencia/subtensión, relés de distancia simplificados | Eventos ECF / EAS |
| P2 | Grid-forming (REGFM_A1/B1 de WECC, VSM, droop) | Requerimiento futuro del SEN (estudios 2030) |
| P2 | HVDC LCC/VSC genérico (enlace Kimal–Lo Aguirre ±600 kV) | Proyecto HVDC del SEN en construcción (fecha de entrada no verificada) |
| P2 | SVC/STATCOM (SVSMO, CSTCNT), compensadores síncronos | Control de tensión en el norte |

### 5.5 Integración con el ecosistema

- **gtopt (planificación/despacho)**: el `planning.json` + solución de
  gtopt (despacho por bloque) define el punto de operación; el PF AC
  "reconcilia" el despacho DC con la red AC (Q, tensiones, pérdidas) antes
  de la dinámica. A futuro, resultados de estabilidad (márgenes de inercia,
  límites de transferencia dinámica) vuelven a gtopt como restricciones
  (`InertiaZone`/`InertiaProvision` ya existen como enganche).
- **gtopt-market**: su mock a 30 s calcula balance, CPF y Δf de forma
  cuasi-estática (`rt.csv`). Integraciones:
  1. Exportar *snapshots* (estado a 30 s) → `gtopt_dyn n1` / `tds` para
     seguridad dinámica de cada programa/reprogramación.
  2. Reemplazar el CPF cuasi-estático por un **modelo de respuesta en
     frecuencia** reducido (SFR multi-máquina con gobernadores reales,
     linealizado a partir de la biblioteca) para Δf, nadir y RoCoF tras
     disparos (`trip.csv`), y opcionalmente por la simulación RMS completa
     para eventos seleccionados.
- **gtopt-anax**: visualización de trayectorias (Parquet, tiempo × variable),
  mapas de modos y *mode shapes* sobre la geografía del SEN.

### 5.6 Licencias

Situación observada: el `LICENSE` del repo gtopt es *Unlicense* (dominio
público) y los encabezados declaran `BSD-3-Clause`; se planea una
**licencia dual** (detalle no verificado). Para preservar esa libertad:

| Componente | Licencia | Uso permitido en gtopt-dynamics |
|---|---|---|
| pandapower | BSD-3 | Uso libre, incluso portar código con atribución |
| power-grid-model | MPL-2.0 | Enlazar/usar; modificaciones a sus archivos se publican |
| Dynawo, DPsim, VeraGrid, PowSyBl | MPL-2.0 | Referencia y herramienta externa; copiar archivos sólo manteniéndolos MPL |
| OpenIPSL, PowerSimulationsDynamics.jl, ParaEMT, MATPOWER | BSD-3 | Portar ecuaciones y casos con atribución |
| PowerDynamics.jl | MIT (+MPL/BSD por archivo) | Igual |
| GridPACK | BSD-2 | Igual |
| **ANDES** | **GPL-3.0** | **Sólo validación externa** (otro proceso, scripts de comparación separados); no copiar código ni traducirlo línea a línea |
| PSAT | GPL | Ídem ANDES |
| OpenModelica (OMC) | OSMC-PL/GPL-3 (no verificado) | Sólo como herramienta externa para correr OpenIPSL |
| SUNDIALS | BSD-3 | Plugin (o enlace directo) |
| KLU / SuiteSparse | LGPL-2.1+ | **Plugin dinámico**; nunca estático en el núcleo |
| Eigen | MPL-2.0 | Header-only, sin modificar → sin obligaciones prácticas |
| Enzyme | Apache-2.0 + excepción LLVM | Opcional |
| CppAD | EPL-2.0 / GPL-2.0+ | Evitar (preferir AD propio) |

Regla operativa: **ningún código GPL/LGPL se enlaza estáticamente al núcleo
C++**; lo LGPL sólo vía plugin `.so`; lo GPL sólo como proceso externo de
validación. Los modelos se implementan a partir de las especificaciones
primarias (IEEE 421.5-2016, informes WECC REMTF, documentación PSS/E de
modelos, Kundur/Sauer-Pai/Milano).

### 5.7 Plan por fases con hitos y compuertas de validación

| Fase | Duración estimada | Entregables | Compuerta de validación |
|---|---|---|---|
| **F0 – Datos** | 1–2 meses | Campos AC en gtopt (*upstream*), side-car `*.dyn.json`, contratos JSON, importadores `raw`/`dyr` (C++), `pf2gtopt` (DGS) prototipo; casos IEEE 9/39, Kundur, WECC 179, ACTIVSg2000 | Ida y vuelta `dyr → json → dyr` idéntica; caso SEN exportado carga sin errores |
| **F1 – PF y SC** | 2 meses | Y-bus, PF Newton C++, límites Q; wrapper Python a pandapower (PF + IEC 60909) | PF C++ = pandapower/MATPOWER ±1e-6 pu en IEEE y SEN; SC pandapower vs estudio CEN de cortocircuito ±2 % |
| **F2 – Estático avanzado** | 1–2 meses | N-1 paralelo (`WorkPool`), CPF, curvas PV/QV, SCR por barra IBR | PV/QV vs ANDES/pandapower; márgenes coherentes con el estudio de control de tensión CEN |
| **F3 – Motor RMS mínimo** | 3 meses | `DaeProblem`, trapezoidal + VDHN, Eigen/KLU, eventos de falla/apertura, GENCLS/GENROU, SEXS/IEEET1, TGOV1/HYGOV, ZIP, salida Parquet | *Flat run* 10 s con deriva < 1e-6; SMIB e IEEE 9 vs OpenIPSL/ANDES error RMS < 1 % |
| **F4 – Pequeña señal** | 1–2 meses | Linealización (AD), eigenvalores densos y *shift-invert*, participación | Modos IEEE PES TR-18 (Kundur, 39, 68) ±1 % frecuencia |
| **F5 – IBR y SEN** | 3–4 meses | REGC/REEC/REPC, ESST1A, GAST/IEEEG1, PSS2A, limitadores non-windup IEEE 421.5, plugin IDA, importador Infotécnica | Pruebas WECC de modelos genéricos; IEEE 39 con IBR vs Dynawo/ANDES; rendimiento G-perf-1 en ACTIVSg2000 |
| **F6 – Validación SEN** | 2–3 meses | Caso SEN completo; ECF reproducido; integración gtopt-market (snapshots + SFR) y gtopt-anax | Nadir/RoCoF/frecuencia de establecimiento dentro de ±0.05 Hz / ±10 % vs ECF; reconstrucción cualitativa de un evento real (EAF) |
| **F7 – Extensiones** | continuo | Grid-forming, HVDC, protecciones, EMT/DP (referencias DPsim/ParaEMT) | Según caso |

Riesgo principal: **acceso a datos dinámicos completos del SEN**. Mitigación:
(1) priorizar modelos genéricos de Infotécnica (obligatorios por NTSyCS
Art. 6-24); (2) obtener una exportación DGS/PSS/E del CEN o de un
colaborador académico con licencia PowerFactory; (3) mientras tanto,
validar escalabilidad con ACTIVSg2000/10k.

---

## 6. Referencias

**Herramientas**

1. pandapower — <https://github.com/e2nIEE/pandapower>, <https://pypi.org/project/pandapower/>
2. power-grid-model — <https://github.com/PowerGridModel/power-grid-model>
3. ANDES — <https://github.com/CURENT/andes>, <https://pypi.org/project/andes/>;
   H. Cui, F. Li, K. Tomsovic, "Hybrid Symbolic-Numeric Framework for Power
   System Modeling and Analysis", IEEE Trans. Power Syst., 2021,
   [doi:10.1109/TPWRS.2020.3017019](https://doi.org/10.1109/TPWRS.2020.3017019)
4. PowerSimulationsDynamics.jl — <https://github.com/NREL-Sienna/PowerSimulationsDynamics.jl>
5. PowerDynamics.jl — <https://github.com/JuliaEnergy/PowerDynamics.jl>
6. VeraGrid (ex-GridCal) — <https://github.com/SanPen/VeraGrid>
7. DPsim — <https://github.com/sogno-platform/dpsim>
8. ParaEMT — <https://github.com/NREL/ParaEMT_public>
9. OpenIPSL — <https://github.com/OpenIPSL/OpenIPSL>; OpenModelica — <https://openmodelica.org>
10. Dynaωo — <https://github.com/dynawo/dynawo>, <https://dynawo.github.io>
11. PowSyBl dynamic simulation — <https://powsybl.readthedocs.io/projects/pypowsybl/en/latest/user_guide/dynamic.html>;
    CGMES import — <https://powsybl.readthedocs.io/projects/powsybl-core/en/latest/grid_exchange_formats/cgmes/import.html>
12. GridPACK — <https://github.com/GridOPTICS/GridPACK>
13. MATPOWER — <https://matpower.org>; PSAT — <http://faraday1.ucd.ie/psat.html>
14. PowerModels.jl — <https://github.com/lanl-ansi/PowerModels.jl>; PyPSA — <https://github.com/PyPSA/pypsa>
15. OpenDSS — <https://sourceforge.net/projects/electricdss/>
16. SuiteSparse/KLU (licencia) — <https://github.com/DrTimothyAldenDavis/SuiteSparse/blob/dev/KLU/Doc/License.txt>
17. SUNDIALS — <https://computing.llnl.gov/projects/sundials>; Enzyme — <https://enzyme.mit.edu>;
    CppAD — <https://github.com/coin-or/CppAD>; SymEngine — <https://github.com/symengine/symengine>;
    Spectra — <https://github.com/yixuan/spectra>

**Normas y textos**

18. IEEE Std 421.5-2016, *Recommended Practice for Excitation System Models
    for Power System Stability Studies* (Anexo E: limitadores windup /
    non-windup).
19. IEC 60909-0:2016, *Short-circuit currents in three-phase a.c. systems*.
20. IEC 61970-302, *CIM for dynamics specification*; ENTSO-E CGMES 2.4.15 —
    <https://www.entsoe.eu/Documents/CIM_documents/Grid_Model_CIM/140807_ENTSOE_CGMES_v2.4.15.pdf>
21. IEEE PES TR-18 (2015), *Benchmark Systems for Small-Signal Stability
    Analysis and Control*.
22. WECC REMTF, *Second Generation Renewable Energy System Models* y guías
    de validación (WECC, 2014–2023).
23. P. Kundur, *Power System Stability and Control*, McGraw-Hill, 1994.
24. P. W. Sauer, M. A. Pai, *Power System Dynamics and Stability*, 1998.
25. F. Milano, *Power System Modelling and Scripting*, Springer, 2010.
26. Texas A&M Electric Grid Test Case Repository — <https://electricgrids.engr.tamu.edu>

**Chile / CEN**

27. CEN, Modelación del SEN (bases DIgSILENT) — <https://www.coordinador.cl/modelacion-sen/>
28. CEN, BD Operación — <https://www.coordinador.cl/modelacion-sen/documentos/bd-operacion/>
29. CEN, Procedimiento de Modelación y Homologación de Instalaciones del
    SEN v1 (2022) — <https://www.coordinador.cl/wp-content/uploads/2022/03/Procedimiento-Modelacion-y-Homologacion-de-Instalaciones-del-SEN-Version-1.pdf>
30. CEN, Estudios de inercia y cortocircuito 2025–2030 — <https://www.coordinador.cl/desarrollo/documentos/estudios-de-planificacion/estudios-de-inercia-y-cortocircuito/estudios-2025-2030-digsilent-power-factory/>
31. CNE, NTSyCS (versión mayo 2018) — <https://www.cne.cl/wp-content/uploads/2015/06/NTSyCS_May18.pdf>;
    NT de Servicios Complementarios — <https://www.cne.cl/wp-content/uploads/2020/05/NT-SSCC.pdf>
32. Memoria USM 2026 (estabilidad dinámica SEN 2030 con base CEN) —
    <https://repositorio.usm.cl/bitstreams/2a65afb2-93df-4a8a-9a5a-14b591bc96e5/download>
33. Memoria UdeC (equivalente dinámico reducido del SEN) —
    <https://repositorio.udec.cl/bitstreams/6a83ee1d-0aec-4648-82c7-3d3ff507fd81/download>
