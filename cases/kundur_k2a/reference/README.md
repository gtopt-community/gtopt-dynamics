English | [Español](README.es.md)

# PowerFactory reference trajectories (Kundur two-area)

`powerfactory_k2a.csv`: t [s], `phi` [rad] and `speed` [absolute p.u.] of
G1–G4, simulated with PowerFactory RMS (bolted short circuit at B1 from
1.0 to 1.1 s).  To compare: δ = unwrap(phi + π/2), Δω = speed − 1.

Columns 1–9 of `tests/test_validation/k2a/powerfactory_res.csv` from
[TOPS](https://github.com/hallvar-h/TOPS) (commit 41d913dff6), with a
one-line header; values unchanged.

License: MIT, Copyright (c) 2022-present Hallvar Haugdal.
