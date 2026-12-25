# Sistema de prueba Nordic (STEPSS), puntos de operación A y B

Sistema Nordic de estabilidad de tensión (T. Van Cutsem et al., *Test
Systems for Voltage Stability Studies*, IEEE PES TR-87, 2020; informe
técnico "V6"), convertido de los datos RAMSES del repositorio STEPSS
(<https://github.com/SPS-L/stepss-IEEE-Nordic-Test-system>, Apache-2.0,
`LICENSE-Apache-2.0`).  Los `*.json` son una conversión de esos datos (formato y
modelos cambiados, ver abajo).

```bash
python3 make_case.py <stepss checkout> A .
python3 make_case.py <stepss checkout> B .
python3 make_case.py <stepss checkout> B_plus_350 . --net-only
python3 make_case.py <stepss checkout> B_plus_375 . --net-only
gtopt_dyn --case nordic_a.net.json --dyn nordic_a.dyn.json --t-end 200 \
  --dt 0.1 --out nordic_a.csv \
  --out-signals 1041.vm,4044.vm,OEL_g12.i,OEL_g12.iref
# con los LTC de V6 (docs/ltc-shunts.md), en modo de largo plazo
gtopt_dyn --case nordic_a.net.json --dyn nordic_a.dyn.json \
  --dyn nordic_a.ltc.dyn.json --t-end 200 --long-term 1 \
  --out nordic_a_ltc.csv --protection-out nordic_a_ltc
# margen de 350 MW (V6 §4.3): la red B+350 / B+375 con la dinámica de B
gtopt_dyn --case nordic_b_plus_375.net.json --dyn nordic_b.dyn.json \
  --dyn nordic_b.ltc.dyn.json --t-end 1000 --long-term 1 --out b375.csv
```

`nordic_b_plus_*.net.json` tienen los mismos uid de barras, ramas,
generadores y demandas que `nordic_b.net.json`, de modo que
`nordic_b.dyn.json` y `nordic_b.ltc.dyn.json` sirven para ambos (el
`network` de `nordic_b.dyn.json` es informativo: la red la da `--case`).

## Contenido

- Red: barras con V y ángulo de LFRESV, líneas y transformadores (tap
  ideal 1:N/100 en la barra TO, la convención de V6 Fig. 3), cargas en
  las barras de 20 kV, compensación shunt.  El flujo de carga de gtopt
  reproduce las tensiones de V6 con |ΔV| máx. 7.9e-6 p.u. (A) y 1.2e-5
  (B).
- Máquinas: rotor liso → GENROE, polos salientes → GENSAE.
- AVR (V6 Fig. 6) → SEXS; PSS → IEEEST (a1..a6 = 0, ks = Kp/Tw).
- OEL (V6, tipo toma de control con sustitución de la señal de error) →
  OEL2C en la compuerta LV (`position` = 2): tiempo fijo de 20 s (g6, g7,
  g11, g12) o tiempo inverso con tasa IFD − ILIM (resto); la zona
  muerta de V6 ([−0.1, 0]) se aproxima con el recorte de la tasa.
- Cargas exponenciales P ∝ V, Q ∝ V².
- Evento: falla en 4032 en t = 1.0 s, despejada abriendo 4032-4044 en
  t = 1.1 s.
- Reguladores (`nordic_<op>.gov.dyn.json`, aparte, igual que los LTC):
  los 12 reguladores hidráulicos de V6 (TOR HYDRO_GENERIC1 de g1–g5,
  g8–g12, g19, g20; §2.7–2.8, Fig. 14–15, Tabla 14) como `hygov_array`.
  Correspondencia: V6 lleva e = (1 − ω)/σ + Po − P/(1 + 2 s) a un PI
  (KP 2.0, KI 0.4 1/s), servo 1/(1 + 0.2 s) con |dz/dt| ≤ 0.1 p.u./s y z
  en [0, 1], y la turbina sin pérdidas Tw q' = 1 − (q/z)², Pm = q·(q/z)²,
  Tw = 1 s.  σ·e de V6 es el error de HYGOV con R = σ (en régimen la
  compuerta es la potencia en base Pnom: q = g, H = 1), así que
  `r_perm` = σ (0.04; 0.08 en g19/g20), `r_temp` = σ/KP, `tr` = KP/KI =
  5 s, `tg` = 0.2 s, `velm` = 0.1, `gmin`/`gmax` = 0/1, `tw` = 1 s, `at`
  = Pnom/SNOM (Pm en base de la máquina), `qnl` = `dturb` = 0.  Lo que no
  corresponde exactamente: (1) el estatismo realimenta la compuerta
  pedida c y no la potencia eléctrica filtrada por 1/(1 + 2 s); (2) VELM
  limita dc/dt y V6 limita dz/dt (la salida del servo); (3) HYGOV agrega
  el filtro Tf = 0.05 s, que V6 no tiene; (4) HYGOV entrega Pm y V6 el
  torque Tm = Pm/ω.  Las aperturas iniciales quedan entre 0.32 y 0.93.
- LTC (`nordic_<op>.ltc.dyn.json`, aparte para que el caso sin LTC siga
  igual): los 22 registros DCTL LTC2 de V6 (Table 15) → `ltc_array`
  sobre el transformador de distribución (TRFO), barra controlada la de
  distribución (FROM = `bus_b`, `direction` −1), banda VSETPOINT ± TOL =
  1 ± 0.01 p.u., razón NMIN..NMAX = 0.88..1.20 en NBPOS = 33 posiciones
  (paso 0.01), τ1 = DELAY1 = 29–31 s, τ2 = DELAY2 = 8–12 s, temporizador
  `reset`.

## Lo que falta

- Los reguladores de V6 están en `nordic_<op>.gov.dyn.json` (arriba);
  el caso base sigue sin ellos (potencia mecánica constante), así las
  comparaciones de `docs/limitadores-excitacion.md` no cambian.
- Con LTCs gtopt colapsa más tarde que V6 y B+375 queda estable (tabla
  abajo).

## Resultados (sin LTCs)

| | V6 / Dynawo | gtopt |
|---|---|---|
| A: OEL g12 (tiempo fijo 20 s) | primer limitado (V6) | t = 22.2 s (repetición del temporizador: 22.3 s) |
| A: OEL g14 (tiempo inverso) | segundo limitado (V6) | t = 57.4 s (integral: 57.37 s) |
| A: 1041 a t = 20 s | 0.9889 (Dynawo) | 0.9927 |
| A: 200 s | colapso ~175 s (con LTCs) | sin colapso, 1041 = 0.979 |
| B: 200 s | estable (V6, con LTCs) | estable, ningún OEL actúa |

Prueba: `Nordic A: the g12 OEL acts 20 s after ...` en
`test/source/test_excitation_limiters.cpp` (suite `validation`).
Detalle en `docs/limitadores-excitacion.md`.

## Con LTCs: V6 frente a gtopt

gtopt: RelWithDebInfo g++-15, `--long-term 1 --dt 1`, `nordic_<op>.dyn.json` +
`nordic_<op>.ltc.dyn.json`.  Colapso: |V1041| cae bajo 0.7 p.u. y luego
se desploma.

| | V6 (RAMSES) | gtopt |
|---|---|---|
| A: primeras tomas | t ≈ 35 s (§3.1.2) | 31.95 s (LTC 5-1045, τ1 = 29 s; deja la banda en 2.95 s, tras las oscilaciones); el grueso de los 22 LTC entre 33.9 y 36.8 s |
| A: OEL que actúan | g12, g14, g7, g11, g6, g15, g16, en ese orden (§3.1.3) | **mismo orden**: g12 24 s, g14 52 s, g7 63 s, g11 64 s, g6 99 s, g15 118 s, g16 127 s; después g8 158 s, g5 176 s, g13 240 s, g17 319 s, g18 337 s, g10 344 s |
| A: colapso | < 3 min tras la apertura (§3.1.2); Dynawo ≈ 175 s | más lento: \|V1041\| = 0.893 p.u. a 100 s, 0.745 a 180 s, < 0.7 a 229 s, 0.658 a 300 s y desplome a 0.49 p.u. a 310 s (≈ 305 s) |
| A: tomas | — | 246 pasos en 600 s (227 abajo, 19 arriba); 13 de los 20 LTC que se movieron quedan en 0.88 |
| B+350 MW | estable (§4.3) | estable en 1000 s: \|V1041\| = 0.927 p.u. a 180 s, 0.922 a 1000 s; OEL g7 (72 s) y g14 (173 s); 77 pasos |
| B+375 MW | inestable en t ≈ 800 s: margen 350 MW (§4.3) | **estable** en 1000 s: \|V1041\| = 0.909 p.u. a 1000 s; OEL g7 57 s, g14 160 s, g6 255 s, g12 353 s; 75 pasos |
| raíces por segundo simulado (pasos/s) | — | A: 2496 (13 573), 1.5 M raíces y 8.1 M pasos en 600 s, casi todo tras el colapso; B+350: 79 (483); B+375: 115 (691) |

Corridas sin reguladores (`--dyn nordic_<op>.dyn.json --dyn
nordic_<op>.ltc.dyn.json`).

Lectura: la secuencia (tomas desde ~32-37 s, los siete OEL de V6 en su
orden) coincide; el sistema de gtopt es más robusto que el de V6: A
colapsa ≈ 2 min más tarde y B+375 no se pierde, así que el margen de
gtopt es > 375 MW frente a 350 MW.  Diferencias conocidas del modelo que
pueden explicarlo, por aislar en este orden:

1. **Reguladores de velocidad** (sin resultados publicados): sin
   ellos las máquinas del North no toman la potencia que piden las
   cargas restauradas, y la frecuencia y el reparto difieren de V6.  Ya
   están en `nordic_<op>.gov.dyn.json`.
2. **OEL**: en V6 el OEL es parte del AVR (Fig. 6, §2.5): una compuerta
   de mínimo toma la señal del OEL (toma de control), la ganancia G
   lleva i_fd a un valor algo menor que i_fd^lim (diferencia en
   [−0.1, 0]), el bloque 2 es el temporizador (tiempo fijo, f = 1 y
   r = 0, en g6, g7, g11 y g12; tiempo inverso en los demás) y el
   limitador vuelve solo a control de tensión cuando sobra excitación.
   Aquí es un OEL2C (IEEE 421.5-2016) en la compuerta LV de SEXS, con la
   zona muerta aproximada por el recorte de la tasa ([−1, …], solo
   enfriamiento).  Afecta cuánto reactivo entregan los generadores
   limitados.  No se cambia ahora.
3. **Máquinas**: GENROE (rotor liso) y GENSAE (polos salientes) de PSS/E,
   con saturación exponencial ajustada a m, n de RAMSES (s10 = m,
   s12 = m·1.2^n), frente al modelo de máquina de RAMSES con su propia
   saturación y Xl.  No se cambia ahora.
4. **AVR/PSS**: SEXS e IEEEST en lugar del AVR de V6 (Fig. 6) y su PSS;
   menor, el corto plazo coincide con Dynawo en < 4e-3 p.u.  

Costo (fila de raíces de la tabla): A hasta 600 s tomó 1714 s de
integración (8.1 M pasos, 1.5 M raíces): tras el colapso el BDF avanza
con pasos muy cortos; B+350 / B+375 hasta 1000 s, 114 / 153 s.

Prueba: `Nordic A with LTCs: tap actions and long-term collapse (V6)` en
`test/source/test_ltc_shunts.cpp` (suite `validation`).  Detalle en
`docs/ltc-shunts.md`.

### Corridas con y sin reguladores

```bash
# BIN: gtopt_dyn; OUT: directorio de salida (una corrida a la vez)
cases/stepss_nordic/run_v6_ltc.sh "$BIN" "$OUT" both
```

`run_v6_ltc.sh` corre A (600 s), B+350 y B+375 (1000 s) con
`--long-term 1 --dt 1`, primero con reguladores
(`--dyn nordic_<op>.dyn.json --dyn nordic_<op>.ltc.dyn.json --dyn
nordic_<op>.gov.dyn.json`) y luego sin ellos, y `analyze_v6.py` resume
cada una: primera toma, conteo de tomas, orden de los OEL, |V1041| y los
cruces de 0.9 / 0.8 / 0.7 p.u., y pasos y raíces por segundo simulado.
Una corrida aislada, por ejemplo A con reguladores:

```bash
cd cases/stepss_nordic
gtopt_dyn --case nordic_a.net.json --dyn nordic_a.dyn.json \
  --dyn nordic_a.ltc.dyn.json --dyn nordic_a.gov.dyn.json \
  --t-end 600 --long-term 1 --dt 1 --out a.gov.csv --protection-out a.gov.prot \
  > a.gov.log 2>&1
python3 analyze_v6.py a.gov.csv a.gov.prot/events.csv a.gov.log 600
```

(el último argumento de `analyze_v6.py` antes de t_end es el log con la
línea `bdf:` del resumen de gtopt_dyn; sin él no hay conteo de raíces).

## Licence of the data

The data derived from the STEPSS Nordic test system
(<https://github.com/SPS-L/stepss-IEEE-Nordic-Test-system>), Apache-2.0,
the STEPSS authors, stay under that licence:
[`LICENSE-Apache-2.0`](LICENSE-Apache-2.0).
