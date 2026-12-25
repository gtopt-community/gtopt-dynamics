# Kundur two-area, as a multi-file case

The same system as `../kundur_k2a`, as a multi-file case:

- `network.json`: the planning network (buses, lines, generators, loads);
- `kundur.dyn.json`: the instances: each generator uid → plant type
  `steam_kundur`, with overrides (G3 and G4 have H = 6.175 s);
- `../../lib/plant_types/typical.json`: the shared plant-type library;
- `events_fault_b1.json`: the study's events (fault at B1, cleared in 0.1 s).

Merged by uid, it gives the same dynamic data as `kundur_k2a`
(`gui/server/tests/test_layers.py` checks it).

## Licence of the data

The data derived from TOPS (<https://github.com/hallvar-h/TOPS>), MIT,
Copyright (c) 2022-present Hallvar Haugdal, stay under that licence:
[`LICENSE-TOPS`](LICENSE-TOPS).
