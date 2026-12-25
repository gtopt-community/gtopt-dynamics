# Kundur dos áreas con un esquema de protección especial (EDAG + EDAC)

Caso de referencia de los esquemas de protección especial / sistemas de
protección multiárea (`special_protection_array`,
docs/protections.md §3c).

Red y dinámica de `../kundur_k2a` (Kundur 1994, ejemplo 12.6; TOPS
`k2a_val.py`): el área 1 exporta ≈ 400 MW al área 2 por los dos
circuitos L7-8.  `k2a_sps.dyn.json` toma las máquinas y controles de
`k2a.dyn.json`, reemplaza la falla por la apertura de L7-8-1 a 1,0 s y
una reconexión programada del mismo circuito a 1,6 s, y carga el
esquema desde la biblioteca `sps.json` (`protection_files`):

| Elemento | Ajuste |
|---|---|
| armado (`role` arm, `arm_mode` initial) | \|P\| de L7-8-2 > 50 MW en el punto de operación previo |
| grupo 1 (Y) | L7-8-1 abierta **y** \|P\| de L7-8-2 > 250 MW |
| grupo 2 (Y), en O con el 1 | L7-8-2 abierta **y** \|P\| de L7-8-1 > 250 MW |
| retardo / canal / interruptor | 0 / 0,05 / 0,05 s |
| acción 1 (EDAG) | desconexión de G1 (700 MW) |
| acción 2 (EDAC) | 10 % de L2 (176,7 MW), 0,1 s después |
| acción 3 | bloqueo de reconexión de L7-8-1 |

Es el automatismo típico del SEN (EDAG por apertura de un circuito con
sobrecarga del paralelo, NTSyCS Título 5-6) en el sistema de literatura
más pequeño que tiene un corredor entre áreas.

## Resultado esperado (lógica)

Los tiempos son exactos por construcción (temporizadores como raíces,
docs/protections.md §3):

| Evento | t [s] |
|---|---|
| armado | 0,0 |
| arranque y disparo (las dos condiciones del grupo 1 se cumplen en la conmutación: el flujo salta a L7-8-2) | 1,000 |
| G1 desconectado (canal 0,05 + interruptor 0,05) | 1,100 |
| bloqueo de reconexión de L7-8-1 | 1,100 |
| 10 % de L2 desprendido | 1,200 |
| reconexión programada de L7-8-1: rechazada (`close_blocked`) | 1,600 |

La prueba `test/source/test_protection_sps.cpp` ("the cases/kundur_sps
reference case") verifica estos tiempos (1e-9 s).  Las métricas de
frecuencia (nadir, frecuencia final) y el flujo de L7-8-2 se completan
con la corrida integrada.

```bash
gtopt_dyn --case ../kundur_k2a/k2a.json --dyn k2a_sps.dyn.json \
  --t-end 10 --out traj.csv --protection-out salida --t-event 1.0
```

No hay un caso publicado con números para un SPS genérico (ni OpenIPSL
ni ANDES modelan esquemas de protección especial); la validación es la
lógica exacta de arriba y la equivalencia con `edag_array` (un EDAG es
un esquema de una condición y una acción, construido por el mismo
código: mismos tiempos en la prueba "EDAG records and the equivalent
scheme act at the same time").

## Licence of the data

The data derived from TOPS (<https://github.com/hallvar-h/TOPS>), MIT,
Copyright (c) 2022-present Hallvar Haugdal, stay under that licence:
[`LICENSE-TOPS`](LICENSE-TOPS).
