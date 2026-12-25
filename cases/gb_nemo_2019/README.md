# GB, 1 July 2019: trip of the NEMO interconnector (1000 MW)

System-level event replay (tier "large" of `docs/validacion-eventos.md`):
a one-bus aggregate model of the GB system with the parameters that the
system operator published for this event, against the measured GB
system frequency.

## Event and model parameters

At 08:27 BST on 1 July 2019 the NEMO interconnector tripped while it was
importing 1000 MW from Belgium. The ESO "Technical Report on the events
of 9 August 2019" (6 September 2019), Table 4, p. 23, compares this
event with 9 August and gives:

| quantity | value | model field |
|---|---|---|
| demand | 28 GW | `GB_DEMAND` 28000 MW (`gb.json`) |
| loss | 1000 MW, instantaneous | `generator_trip` of `NEMO` (own bus `NEMO_POI`, x = 0.001 p.u. to `GB`) at 5.0 s |
| system inertia | 201 GVA·s | GENCLS `mbase` 40200 MVA × `h` 5.0 s |
| response holding | 1087 MW | TGOV1 `vmax` 0.6987 p.u. (on 40200 MVA, above the 27 GW base point) |

Report: <https://www.ofgem.gov.uk/sites/default/files/docs/eso_technical_report_-_final.pdf>

The other values are assumptions, not fitted to the record:

- TGOV1 `r` 0.368: the full 1087 MW at 0.5 Hz (the deviation at which
  GB dynamic primary response must be fully delivered), `t1` 3.0 s (lag
  of the aggregate response), `t2 = t3 = 1` (no lead-lag).
- Load damping `kpf` 1.0 (2 %/Hz on 28 GW, the usual GB planning value),
  constant-power load otherwise.
- `xdp` 0.0005 p.u.: the aggregate machine is stiff (one bus, no
  electrical swing of interest).
- System base 10000 MVA: on 100 MVA the 28 GW system is 280 p.u. and
  the algebraic projection's absolute 1e-10 tolerance is not reachable
  in double precision; NEMO sits on its own bus (an unmodelled unit on
  the slack bus would be an ideal source and could not trip).

## Measured frequency

`reference/neso_f_2019-07-01.csv`: GB system frequency, 1 sample/s,
`t` in seconds from 08:27:00 BST, −30 s to 120 s. Excerpt of
`f-2019-7.csv` of the NESO Data Portal dataset "System Frequency"
(<https://www.neso.energy/data-portal/system-frequency-data>), published
under the NESO Open Data Licence. Supported by National Energy SO Open
Data.

The record shows the trip between 08:27:34 and 08:27:35 BST (49.993 Hz
at 34 s); the test maps t = 34.3 s of the record to the 5.0 s event of
the simulation.

## Running it

```bash
ulimit -c unlimited
build/test/gtopt_stabilityTests -tc="Event replay*"
gtopt_dyn --case cases/gb_nemo_2019/gb.json --dyn cases/gb_nemo_2019/gb.dyn.json \
  --t-end 35 --dt 0.05 --out sim.parquet --out-format parquet
gtopt_stab_playback frequency --measured cases/gb_nemo_2019/reference/neso_f_2019-07-01.csv \
  --simulated sim.parquet --sim-col GB_SYNC.dw --sim-kind pu_dev \
  --sim-shift 29.3 --t-event 34.3 --rocof-window 1 --qss-window 4 --out-dir out --plot
```

Results: `docs/validacion-eventos.md`.
