[English](README.md) | Español

# WSCC 9 barras desde DGS — GENROU, GENSAL e IEEET1S

Generado por `pf2gtopt` (gtopt, rama `ready/pf2gtopt-dyn-schema`) desde
`nine_bus_avr_pss.dgs`, exportación DGS 7.0 (PowerFactory 2024) de
VeraGrid (<https://github.com/SanPen/VeraGrid>, commit 85ba867f,
`src/tests/data/grids/DGS/native_options_pf2024/`, licencia MPL-2.0);
los JSON derivados quedan bajo MPL-2.0.

```bash
pf2gtopt nine_bus_avr_pss.dgs --legacy-profile powerfactory
```

Máquinas desde `TypSym` (G1 polo saliente → GENSAL; G2, G3 → GENROU),
excitatriz `avr_IEEET1S` de G2 → IEEET1 con saturación exponencial
(`sat_a`, `sat_b`); el PSS propio `pss_PSS 2` queda en
`unmapped_array`.  Los desfases de grupo vectorial (150°) se aplican, por
eso el flujo de carga arranca desde los ángulos DC.

Prueba: corrida plana de 10 s, deriva < 1e-6.
