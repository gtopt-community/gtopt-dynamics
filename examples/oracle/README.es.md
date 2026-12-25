[English](README.md) | Español

# Caso mínimo del oráculo: red de 3 buses

Una red chica con dos máquinas clásicas (GENCLS) y un gobernador TGOV1
**declarado en `models.json`** (no compilado en la biblioteca): el
cableado del oráculo instancia ese modelo por uid de
generador en el build del DAE.

Red (base 100 MVA, 50 Hz):

- `b1` (slack) — `g1` (GENCLS, h = 2.5 s) — `l12` (x = 0.10) — `b2` —
  `g2` (GENCLS, h = 3.0 s + **TGOV1 desde models.json**) — `l23`
  (x = 0.12) — `b3` (carga 80 + j10 MW, PQ fijo: sin `zip`, el default
  del contrato de gtopt); en paralelo `l13` (x = 0.15) entre b1 y b3.

## Cómo correrlo

Desde el build del super-proyecto (ver `oracle/README.md`):

```sh
# estable: se abre l13 a t = 0.1 s (N-1) → estable
build/oracle/gtopt_oracle examples/oracle/line_trip.json

# inestable: falta bolted en b2 a t = 0.1 s, clearing lento (t = 2.0 s,
# abriendo l12) → pérdida de sincronismo g2 vs g1 a t ≈ 0.64 s
build/oracle/gtopt_oracle examples/oracle/fault_slow_clear.json
```

Con trayectoria (CSV) y veredicto en archivo:

```sh
build/oracle/gtopt_oracle examples/oracle/fault_slow_clear.json \
    --out /tmp/verdict.json --trajectory /tmp/run.csv
```

## Qué se espera

`line_trip.json` → `"stable": true`. Márgenes (valores típicos del build
CIFast): nadir ≈ +1.18 Hz, RoCoF ≈ +1.97 Hz/s, voltage ≈ +0.15 p.u.,
angle_spread ≈ +3.04 rad; el early stop cierra la corrida ≈ 2.1 s.

`fault_slow_clear.json` → `"stable": false`. El margen que lo firma es
`angle_spread` ≈ −0.17 rad, puesto por las máquinas 22 (g2) y 21 (g1) en
t ≈ 0.64 s; el early stop de pérdida de sincronismo corta la corrida ahí
(`stopped_early: 1`, `t_final` ≈ 0.64 s). RoCoF ≈ −1.08 Hz/s en t ≈ 0.22 s.

Los números exactos son reproducibles bit a bit (mismo request → mismo
veredicto); el test `test_oracle.cpp` lo verifica en ambos sentidos.
