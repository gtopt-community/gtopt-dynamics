# VSC-HVDC link vs Dynawo and Eurostag (Dynawo nrt `HVDC`)

Two-terminal VSC-HVDC link of the Dynawo non-regression test
`nrt/data/HVDC` (RTE, <https://github.com/dynawo/dynawo>, commit
def558bfe6c3, release line v1.8.0, MPL-2.0).  `reference/` holds the
files of that test, MPL-2.0 (Copyright (c) RTE, see the notice in
`HVDC.par`); the two result tables were only re-delimited (`;` -> `,`,
trailing empty field dropped), values untouched:

- `dynawo_hvdc.csv` (from `reference/outputs/curves/curves.csv`):
  Dynawo 1.8 result (`HvdcVsc` model, IDA, rtol 1e-4), 882 rows, P / Q /
  id / iq / |U| / phase at both converters and the two DC voltages and
  currents.
- `eurostag1.csv`, `eurostag2.csv` (from `referenceEurostag/curves1.exp`,
  `curves2.exp`): the Eurostag results of the same case (RTE's reference
  for the `HvdcVsc` model; VSCB = Conv1, VSCA = Conv2: block flag,
  Ip / Iq references, P [MW], Q [Mvar], |U|, IDc, UDc).
- `HVDC.par`, `HVDC.dyd`, `Inputs.txt`, `AcVoltageControl.txt`: the
  Dynawo parameters, the reference time tables and the Q / iq tables.

## Network

Two AC islands: InfBus1 (1.08 p.u.) - Line1 (R 0.00037, X 0.013 p.u.)
- Conv1 and InfBus2 (1.04 p.u.) - Line2 (R 0.00037, X 0.0093 p.u.) -
Conv2, both on 100 MVA.  The infinite buses are GENCLS with `h = 0`
(fixed terminal voltage, as Dynawo's `InfiniteBus`).  Load flow: Conv1
takes 900 MW (rectifier), Conv2 injects 898.057 MW, both absorb 270 Mvar
(Dynawo's `P10Pu` / `P20Pu` / `Q10Pu` / `Q20Pu`); the load flow gives
|U1| = 1.03714 ∠ −0.103748 rad and |U2| = 1.01521 ∠ 0.080137 rad, the
values of `HVDC.par`.

## Parameter conversion (Dynawo -> `vsc_hvdc`)

Converter base SNom = 1000 MVA, SnRef = 100 MVA.

| Dynawo | value | `vsc_hvdc` | value |
|--------|-------|------------|-------|
| RDcPu (one cable, SnRef) | 0.00012 | `r_dc` = 2 RDc SNom/SnRef | 0.0024 |
| CDcPu (SnRef) | 1.68 | `c_dc_a`, `c_dc_b` = CDc SnRef/SNom | 0.168 s |
| capacitor current limit 1 (SnRef) | | `dc_imbalance_max` | 0.1 |
| InPu, IpMaxPu | 1.081, 2 | `in`, `ipmax` | 1.081, 2 |
| KpPLL, KiPLL | 2, 1 | `kp_pll`, `ki_pll` | 2, 1 |
| KpP, KiP, tMeasureP | 0.4, 100, 1e-4 s | `kp_p`, `ki_p`, `t_mp` | same |
| SlopePRefPu | 0.083333 | `dpref_max` | 0.083333 p.u./s |
| POpMaxPu, POpMinPu | ±1.05 | `pmax`, `pmin` | ±1.05 |
| KpDc, KiDc | 40, 20 | `kp_dc`, `ki_dc` | 40, 20 |
| line-drop compensation 2 RDc SNom/SnRef | | `r_comp` | 0.0024 |
| UDcRefMax/MinPu | 1.15, 0.95 | `vdcref_max`, `vdcref_min` | 1.15, 0.95 |
| KpDeltaP, KiDeltaP | 10, 20 | `kp_dp`, `ki_dp` | 10, 20 |
| UDcMax/MinPu, IpDeadBandPu | 1.05, 0.95, 0.01 | `udc_max`, `udc_min`, `ip_deadband` | same |
| ModeU1Set, ModeU2Set | true | `mode_a`, `mode_b` | `"v"` |
| KpAc, KiAc, LambdaPu | 0, 33.5, 0.1316 | `kp_ac`, `ki_ac`, `lambda` | same |
| tMeasure, tMeasureU, tQ | 0.01 s | `t_mq`, `t_mu`, `t_q` | 0.01 s |
| SlopeURefPu, SlopeQRefPu | 100 | `duref_max`, `dqref_max` | 100 p.u./s |
| QOp ±0.4, QPMax/Min ±0.34 | | `qmax`, `qmin` | ±0.34 |
| QUMax (0 above 1.1), QUMin (0 below 0.85) | | `u_qmax`, `u_qmin`, `du_q` | 1.1, 0.85, 0.001 |
| IqMod table (1 at 0.467, 0 in [0.8, 1.2], −1 at 1.533) | | `k_iqmod`, `u_iqmod_low/high` | 3.003, 0.8, 1.2 |
| LimitsCalculation priorities | | `priority` | `"rte"` |

Not modelled: the under-voltage blocking (`UBlockUnderVPu` = −1: off in
this case) and the post-blocking P recovery ramp (`SlopeRPFault`, only
after a block).

## Events

As `Inputs.txt` (step tables) and the `NodeFault` of `HVDC.par`:
PRef −0.9 -> −0.45 p.u. at 1 s and back at 2 s (ramped at 0.0833
p.u./s), UDcRef 1 -> 0.95 at 3 s and back at 4 s, URef1 1.0016 -> 0.9 at
5 s and back at 6 s, URef2 0.9797 -> 1.0 at 7 s and back at 8 s, a
fault X = 1e-4 p.u. at Conv2 from 8 s to 9 s; 10 s.

Signs: Dynawo's `PInjPu` / `QInjPu` are on SnRef (gtopt: SNom, x 0.1);
its `iqPu` is positive when the converter absorbs Q (gtopt's `iq`:
positive capacitive), so the comparison uses −iq.

The test "VSC-HVDC: Dynawo nrt HVDC benchmark" reports the trajectory
errors of P, Q, id, iq and Udc at both ends per event window.
The windows start 50 ms after an event and end 1 ms before the next
one (the reference is sampled at the solver's steps, sparse across the
jumps).

| Signal | Max error [p.u.] | Mean error [p.u.] | Worst window [s] |
|--------|------------------|-------------------|------------------|
| P1 | 9.0e-04 | 3.7e-05 | 2.05–3.00 |
| Q1 | 8.1e-04 | 7.4e-05 | 6.05–7.00 |
| id1 | 9.1e-04 | 5.3e-05 | 2.05–3.00 |
| iq1 | 8.4e-04 | 9.1e-05 | 6.05–7.00 |
| Udc1 | 1.4e-04 | 4.6e-05 | 9.05–10.00 |
| P2 | 5.0e-03 | 4.8e-04 | 4.05–5.00 |
| Q2 | 2.8e-03 | 3.0e-04 | 9.05–10.00 |
| id2 | 5.0e-03 | 4.9e-04 | 4.05–5.00 |
| iq2 | 2.8e-03 | 3.0e-04 | 9.05–10.00 |
| Udc2 | 1.5e-04 | 4.9e-05 | 4.05–5.00 |

Test tolerances: 0.01 p.u. (P, Q, id, iq), 0.001 p.u. (Udc).

## Licence of the data

The data derived from Dynawo (<https://github.com/dynawo/dynawo>),
MPL-2.0, Copyright (c) RTE (<http://www.rte-france.com>), stay under
that licence: [`LICENSE-MPL-2.0`](LICENSE-MPL-2.0).
