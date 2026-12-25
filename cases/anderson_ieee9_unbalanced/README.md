# IEEE 9 barras (Anderson-Fouad): fallas desbalanceadas

Red y máquinas clásicas de [`../ieee9_classical`](../ieee9_classical/README.md)
(P. M. Anderson y A. A. Fouad, *Power System Control and Stability*,
2.ª ed., IEEE Press/Wiley, 2003, ej. 2.6) con fallas 1F-T, 2F-T y 2F en
la barra 7 y a lo largo de la línea 5-7
([`docs/fallas-desbalanceadas.md`](../../docs/fallas-desbalanceadas.md)).

## Datos de secuencia (`ieee9.sc.json`, supuestos)

Los datos del ejemplo no traen secuencias negativa ni cero; se fijan los
supuestos habituales del modelo clásico:

- G1–G3: X2 = X'd (0,0608 / 0,1198 / 0,1813 p.u. en 100 MVA), R = 0,
  sin puesta a tierra;
- T1-4, T2-7, T3-9: grupo Dyn (triángulo del lado del generador, estrella
  de 230 kV sólidamente a tierra), Z0 = Z1;
- líneas: Z0 = 3·Z1, sin carga capacitiva de secuencia cero.

La red negativa del RMS lleva además las cargas (impedancia constante al
voltaje del flujo de carga) y la carga capacitiva de las líneas.

## Casos (`make_cases.py`)

Falla en t = 1 s, despejada a 1,083 s abriendo la línea 5-7 (el evento
del ejemplo del libro):

- `ieee9_<tipo>_b7.dyn.json`: 3ph, 2phg (2F-T), 2ph (2F), 1ph (1F-T) en
  la barra 7;
- `ieee9_1ph_l57.dyn.json`: 1F-T en el punto medio de la línea 5-7
  (`line_fault`).

```bash
python make_cases.py
gtopt_dyn --case ../ieee9_classical/ieee9.json --dyn ieee9_1ph_b7.dyn.json \
  --sc ieee9.sc.json --t-end 3 --out out.csv
python -I reference/ieee9_unbalanced_ref.py ..   # referencia independiente
python reference/pp_ieee9_z2z0.py ..             # pandapower (fuera de gtopt)
```

## Referencias y resultados

### Impedancias de secuencia (p.u. en 100 MVA)

Red IEC 60909 (sin cargas ni carga de líneas): pandapower 3.5.4
(`calc_sc`, falla 1ph, caso mínimo: c = 1, sin factores K, conductores a
20 °C; cada máquina como fuente equivalente S''k = S_base/X2) contra un
Z-bus denso de numpy (`reference/pp_ieee9_z2z0.out`):

| barra | Z1 = Z2 pandapower | Z1 = Z2 numpy | Z0 pandapower | Z0 numpy | desvío máx. |
|---|---|---|---|---|---|
| 4 | 0,002771 + j0,078444 | 0,002771 + j0,078444 | 0,001076 + j0,050689 | 0,001076 + j0,050689 | 0,0000 % |
| 5 | 0,009020 + j0,115840 | 0,009020 + j0,115840 | 0,025120 + j0,196913 | 0,025120 + j0,196913 | 0,0000 % |
| 6 | 0,012739 + j0,121852 | 0,012739 + j0,121852 | 0,036471 + j0,208301 | 0,036471 + j0,208301 | 0,0000 % |
| 7 | 0,003833 + j0,092775 | 0,003833 + j0,092775 | 0,001048 + j0,052775 | 0,001048 + j0,052775 | 0,0000 % |
| 8 | 0,007074 + j0,115071 | 0,007074 + j0,115071 | 0,015194 + j0,155212 | 0,015194 + j0,155212 | 0,0000 % |
| 9 | 0,005755 + j0,103298 | 0,005755 + j0,103298 | 0,001025 + j0,050206 | 0,001025 + j0,050206 | 0,0000 % |

La prueba `IEEE 9 unbalanced faults vs Kron-reduced RK4`
(`test_unbalanced_faults.cpp`) exige a `build_sequence_networks` la Z2 y
la Z0 de pandapower en B7 (±2e-6 p.u.) y, con las cargas y la carga de
líneas del RMS, la Z2 del Z-bus denso: B7 Z2 = 0,013958 + j0,091777,
Z0 = 0,001048 + j0,052775; punto medio de 5-7: Z2 = 0,024004 +
j0,115532, Z0 = 0,030111 + j0,193483.

### Trayectorias y CCT

Referencia: `reference/ieee9_unbalanced_ref.py`, independiente del motor
(numpy: flujo de carga Newton, Z-bus denso de las secuencias, reducción
de Kron a los nudos internos, RK4 de paso 1e-4 s del swing en forma de
potencia, D = 0; inestable: |δi − δ1| > π antes de 3 s; bisección a
0,1 ms).  La misma referencia está en C++ (`ieee9_kron.hpp`) en las
pruebas.

| falla en B7 | Z_Δ [p.u.] | CCT referencia [ms] | CCT gtopt [ms] |
|---|---|---|---|
| 3ph | 0 (franca, 1e6 p.u.) | 162,0 | 161,9 |
| 2phg (2F-T) | 0,00227 + j0,03364 | 233,8 | 233,6 |
| 2ph (2F) | 0,01396 + j0,09178 | > 1 500 | > 1 499 |
| 1ph (1F-T) | 0,01501 + j0,14455 | > 1 500 | > 1 499 |

La 2F y la 1F-T en B7 son estables aun sin despeje en 1,5 s: la
impedancia de falla equivalente (≈ j0,09 y j0,14 p.u.) deja pasar
bastante potencia de las máquinas.  La prueba `IEEE 9 critical clearing
time by fault type` (suite `heavy`) exige el CCT de gtopt a ±1 % del de
referencia y el orden 3ph ≤ 2F-T ≤ 2F ≤ 1F-T; la de trayectorias, Δδ21 y
Δδ31 < 5e-3 rad (BDF, rtol 1e-6) con despeje a 1,083 s.

Medido (RelWithDebInfo, g++-15): el CCT de gtopt coincide con el del RK4 en C++
de la prueba (`ieee9_kron.hpp`) dentro de la bisección (0,1 ms: 161,9 y
233,6 ms; la referencia Python da 162,0 y 233,8 ms con otra bisección;
desvío ≤ 0,1 %).  Error máximo de trayectoria contra el RK4:

| falla en B7 | máx. \|Δδ21\| [rad] | máx. \|Δδ31\| [rad] |
|---|---|---|
| 1ph (1F-T) | 1,86e-5 | 4,49e-5 |
| 2phg (2F-T) | 2,39e-5 | 3,93e-5 |
| 2ph (2F) | 4,55e-5 | 4,65e-5 |

### Literatura

El ejemplo publicado (Anderson-Fouad, Sauer-Pai) es la falla trifásica
en B7 con apertura de 5-7, sin datos de secuencia: no hay trayectorias
publicadas de fallas desbalanceadas en este sistema.  OpenIPSL (que
tiene el IEEE 9) y ANDES no modelan fallas desbalanceadas (sólo un shunt
trifásico): un caso `openipsl_*` sólo repetiría el shunt en barra.
