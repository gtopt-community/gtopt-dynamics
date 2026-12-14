[English](README.md) | Español

# IEEE 39 barras (New England) desde DGS — modelo clásico

Generado por `pf2gtopt` (gtopt, rama `ready/pf2gtopt-dyn-schema`) desde
`IEEE_39.dgs`, la exportación DGS 5.0 del proyecto de ejemplo de
DIgSILENT "39 Bus New England System" publicada por VeraGrid
(<https://github.com/SanPen/VeraGrid>, commit 85ba867f,
`Grids_and_profiles/grids/IEEE_39.dgs`, licencia MPL-2.0).  Los
archivos `IEEE_39.net.json` e `IEEE_39.dyn.json` son derivados de ese
archivo y quedan bajo MPL-2.0.

```bash
pf2gtopt IEEE_39.dgs --legacy-profile powerfactory \
  --machine-data machine_data.csv --machine-data-mode override
```

La exportación no trae H ni datos transitorios (solo `xd`, `xq`,
`xdsss`), y los `ElmDsl` IEEET1/IEEEG1 no tienen parámetros: las
máquinas se modelan GENCLS con H y X'd de la literatura
(`machine_data.csv`, base 100 MVA): Athay, Podmore y Virmani, IEEE
Trans. PAS-98(2):573–584, 1979, doi:10.1109/TPAS.1979.319407, según la
tabla de M. A. Pai, *Energy Function Analysis for Power System
Stability*, Kluwer, 1989, apéndice A.  Cada parámetro tomado así queda
en `provenance_array` (`fallback_params`, `fallback_source`).

Prueba (`test_pf2gtopt_e2e.cpp`): corrida plana de 10 s (deriva <
1e-6) y falla franca en la barra 16 (1,0–1,1 s) contra una referencia
RK4 independiente sobre la red reducida de Kron.
