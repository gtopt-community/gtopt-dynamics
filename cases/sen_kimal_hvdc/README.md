# Reduced SEN 500 kV backbone with the Kimal–Lo Aguirre HVDC link

A ten-bus equivalent of the Chilean SEN 500 kV backbone, from Kimal
(Antofagasta region) to Charrúa (Biobío), with the Kimal–Lo Aguirre
HVDC link.  It is a screening case for the `lcc_hvdc` and `vsc_hvdc`
models (bipole and pole blocking, an AC fault at the rectifier).  It
is **not** a CEN operating case.  Its results show behaviour only.
They are not operating limits.

## Sources

- The link: ±600 kV bipole, 3000 MW (1500 MW per pole), dedicated
  metallic return, ~1342–1346 km overhead line, converter stations at
  Kimal and Lo Aguirre, commercial operation expected December 2029.
  New work of the national transmission system by Decreto Exento N° 231
  (2019) of the Ministerio de Energía; tender by the Ministerio and the
  Coordinador Eléctrico Nacional (<https://energia.gob.cl/node/20931>),
  awarded in December 2021.
  Technical description: CIGRE Electra 322 (June 2022), "The Kimal – Lo
  Aguirre HVDC project",
  <https://electra.cigre.org/322-june-2022/global-connections/the-kimal-lo-aguirre-hvdc-project-chiles-decarbonization-transmission-line>.
- **The real link is LCC** (line-commutated, thyristor), as Electra 322
  says.  `sen_kimal_hvdc_lcc.dyn.json` models it with `lcc_hvdc`
  (rectifier at Kimal in power control, inverter at Lo Aguirre at
  γ_min = 17°, VDCOL, a commutation failure below 0.85 p.u. at the
  inverter).  `sen_kimal_hvdc.dyn.json` uses the `vsc_hvdc` model as a
  what-if.  The VSC version supports the AC voltage with reactive
  current.  The LCC version absorbs about 0.4 p.u. Q, which its filters
  supply.
- The AC network uses the public 500 kV corridor topology (Kimal – Los
  Changos – Cumbre – Nueva Cardones – Nueva Maitencillo – Nueva Pan de
  Azúcar – Polpaico – Lo Aguirre / Alto Jahuel – Charrúa).  The route
  lengths are approximate.  The per-km parameters are typical 500 kV
  values: r 0.025 Ω/km, x 0.33 Ω/km, b 5 µS/km per circuit.  40 % of the
  line charging is kept (net of shunt reactors).  50 % series
  compensation is assumed on the three longest corridors.  To make this
  a study case, replace them with the CEN Infotécnica parameters
  (<https://infotecnica.coordinador.cl>).

## Operating point (2030-like, daytime)

The north has 6300 MW of generation (thermal / solar as synchronous
equivalents) and 2900 MW of load.  The HVDC carries 3000 MW from Kimal
(the rectifier, `generator` 11) and delivers 2881 MW at Lo Aguirre (the
inverter, `generator` 12).  The DC loop resistance is 20.2 Ω (0.0075
Ω/km per pole), which is 4.0 % losses at 1 p.u.  Charrúa is the slack:
it holds hydro, with HYGOV.  The other generators are GENROU + SEXS +
TGOV1 with typical parameters (H 4 s on their MVA).  The loads are
constant impedance.

LCC (`lcc_hvdc`, sbase 3000 MW): `vd0` 1.25 and `dx` 0.08 at both
ends.  The load flow gives I_d ≈ 0.85 p.u. and α ≈ 13°.  `l_dc` is 0.01
s, and r_dc and the filters come from the load flow.  The current
controllers have kp 1.2 and ki 30 on cos α / cos γ (PI zero at 25 rad/s,
below the ~150 rad/s crossover of the DC line), with a margin of 0.1
p.u.  The DC voltage meter of the power order and the VDCOL has a 50 ms
lag: with 10 ms the VDCOL releases the current order too early after a
rectifier fault, the inverter AC voltage dips below `u_cf` and repeated
commutation failures pull the north out of step.

VSC what-if (`vsc_hvdc`, sbase 3000 MVA, DC base 1200 kV, Z_base 480 Ω):
`r_dc` comes from the load-flow losses (≈ 0.042 p.u.).  `l_dc` is
0.0063 s (≈ 3 H loop, line plus smoothing reactors).  `c_dc_a` and
`c_dc_b` are 0.05 s.  P is controlled at Kimal and the DC voltage at Lo
Aguirre.  Both ends run in AC voltage mode, with the RTE tuning of
`cases/dynawo_hvdc_vsc` (Vdc gains scaled to the smaller capacitance),
the `rte` current priority and a fault reactive current of 2 p.u./p.u.

## Events (test "VSC-HVDC: reduced SEN with Kimal-Lo Aguirre")

- Pole block at Kimal (`hvdc_block`, fraction 0.5) at 1 s.
- Bipole block at 1 s, without and with a special protection scheme:
  150 ms later 3000 MW of northern generation out (EDAG,
  `generation_reduce` of G Kimal, fraction 0.857) and 2300 MW of load
  shed at Lo Aguirre and Alto Jahuel (EDAC, 50 % of each).
- Three-phase fault at Kimal (x = 0.001 p.u.) from 1.0 s to 1.1 s.

Both ends of the link are in the same synchronous system.  A block
therefore causes almost no net power imbalance (only the DC losses).
Its effect is that the 3000 MW move onto the AC corridor.  The test
prints the COI frequency extremes, the machine angle spread, the
voltage minima and recovery at Kimal and Lo Aguirre, and the HVDC P at
the end.

## Results (BDF, h_max 5 ms)

| Event | Model | COI f min [Hz] | Max angle spread [deg] | Min V Kimal / Lo Aguirre [p.u.] | V >= 0.9 p.u. after [s] | HVDC P end [MW] |
|-------|-------|----------------|------------------------|---------------------------------|--------------------------|-----------------|
| Pole block (0.5) | VSC | 49.88 | 104 | 1.006 / 0.925 | 0.00 | 1628 |
| Pole block (0.5) | LCC | 49.72 | 119 | 0.974 / 0.896 | 0.91 | 1468 |
| Bipole block, no SPS | VSC / LCC | 48.53 (loss of synchronism) | 14971 | 0.950 / 0.784 | 13.55 | 0 |
| Bipole block + EDAG/EDAC | VSC / LCC | 49.56 | 94 | 0.970 / 0.961 | 0.00 | 0 |
| 3-phase fault at Kimal, 100 ms | VSC | 49.89 | 77 | 0.180 / 0.966 | 0.06 | 2881 |
| 3-phase fault at Kimal, 100 ms | LCC | 49.81 | 99 | 0.154 / 0.898 | 0.18 | 2835 |

A blocked bipole leaves the same network in both models (the LCC
filters trip with the poles), so the VSC and LCC rows are equal.
Without a special protection scheme a bipole block loses synchronism
(north against south).  The 500 kV corridor cannot carry the 3400 MW
northern surplus.  With EDAG + EDAC the system stays in step.  The
nadir is 49.56 Hz, and the lightly damped north–south mode is
about 0.6 Hz.  These numbers come from approximate typical data.  They
show the behaviour of the models.  They are not a security assessment
of the SEN.
