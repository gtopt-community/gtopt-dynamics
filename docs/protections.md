English | [Español](protections.es.md)

# Protections, defence schemes and dynamic switching

Status: branch `feat/protections`.  This document describes topology
switching during the simulation, frequency and voltage relays, generator
protections, the EDAC / EDAG / ERAG schemes, the outputs (event log and
frequency metrics) and their validation.

## 1. Dynamic topology switching (`switching.hpp`)

`TopologyManager` owns the switchable state of a simulation: branch
status (through `NetworkDae`), generator connection, load shedding and
electrical islands.  Scheduled events and relays publish `SwitchAction`;
the integrator applies them at the event instant, consistently
re-initializes the algebraic variables (`reinit_algebraic`) and restarts
the step.

| Action | Effect |
|---|---|
| `open_branch` / `close_branch` | the branch stamps zeros / its π |
| `trip_generator` | the machine is disconnected: its injection disappears and its states are frozen |
| `reduce_generation` | the mechanical power reaching the rotor is multiplied by (1 − fraction) (ERAG, *fast valving*) |
| `shed_load` | the given fraction of the **initial** load is disconnected (P and Q, all ZIP components) |
| `reconnect_load` | all the shed load is reconnected |

**Fixed pattern, reused LU.**  Nothing changes the Jacobian pattern: an
open branch stamps zeros, a disconnected device emits zeros and its
unknowns are frozen (`DaeProblem::set_device_active`), and a
de-energized bus replaces its two rows with V = 0
(`DaeProblem::freeze_var`).  The symbolic analysis of gtopt's own LU is
done only once; each switching only refactorizes.  The test
`switching: the LU keeps its symbolic analysis across switches` checks
it (`analyzes() == 1`).

**Frozen rows.**  A frozen unknown has the row z_i − v_i = 0
(algebraic) or z_i' = 0 (differential), whatever the devices write.
With nothing frozen or disconnected, every evaluation is bit-for-bit
identical to the fixed topology (the new scale factors equal 1 and
multiply exactly).

**Islands.**  After each switching the buses are grouped by the active
branches (union-find, O(branches)).  An island with some connected
machine or ideal source is energized and keeps simulating: the network
phasors rotate at nominal frequency, so a separated island needs no
angular reference of its own (δ of each machine is measured against the
nominal-frequency frame and Δω against nominal speed).  An island
without a source is de-energized: voltages frozen at 0, all its devices
out, its load is reported as lost and the island is flagged in the log
(`island_deenergised`): it is a result, never an integrator failure.
When a branch closes onto a de-energized island, the island is
re-energized: its buses start from the voltage of the closing end and
its devices come back (the frequency meters are re-initialized).

**Imbalance.**  When a separation creates new energized islands, the
log records per island Σ Pm of its machines, the load at the
pre-switching voltages and the difference [MW] (without losses).

## 2. Frequency measurement (`FrequencyMeterDae`)

Bus frequency from the voltage angle (washout with time constant T_f,
like PSS/E BUSFREQ or PowerFactory ElmPhi), and RoCoF over a window
T_r:

    θ = atan2(Vi, Vr),  d = wrap(θ − x) ∈ [−π, π]
    T_f x' = d,          f = 1 + d / (T_f ω_b)            [p.u.]
    T_r y' = f − y,      rocof = f_b (f − y) / T_r         [Hz/s]

The washout (state x) does not belong to the meter: it is the shared
device `BusFrequencyDae` of (bus, T_f), the same one read by the
`bus.f` / `bus.df` sources of the block diagrams and by exponential
loads (a single state per bus and T_f, switched and restarted with its
bus).  The meter keeps only what the relay needs: f, the RoCoF lag y
and rocof.  For a frequency ramp a·t the RoCoF converges exactly to `a`
with the delay of one window of length T_r (first-order realization of
the average slope over the window).  Default values: T_f = 0.02 s,
T_r = 0.2 s.  Trajectory columns: `<medidor>.f` [p.u.] and
`<medidor>.rocof` [Hz/s]; the default meter of bus B is named `fm_B`.

A jump of the bus angle at a switching produces a spike in the measured
frequency (the same one a real angle-based relay sees); the intentional
time delay of the stages filters it out.

## 3. Relays (`RelayDae`)

Each relay has one or more stages.  A stage has conditions
`measurement < threshold` (or `>`) joined by AND.  Each continuous
condition is a root function g = ±(measurement − threshold), so its
crossing is located by the integrator's root finder (Illinois on the
step interpolant, time tolerance 1e-10·max(1, t) s); the timers are
roots g = t − t_limit and are located exactly.

    idle --all conditions hold--> pickup --time delay--> trip --breaker--> operated
       ^                          | (one stops holding: reset)
       +--------------------------+

- A signal that crosses and returns before the time delay resets the
  stage without tripping.
- Pickup/dropout differential (frequency): a picked-up stage resets
  only when the frequency returns beyond the threshold by
  `f_dropout_hz` (per record; by default
  `options.relay_f_dropout_hz`, and if absent 0: reset at the
  threshold, the previous behavior).  While the condition holds, its
  root function is g = ±(measurement − (threshold ± differential)).  A
  case that models real relays gives its dropout value; literature
  cases use the semantics of their reference (IEEE 39 / Li et al. 2020:
  explicit 0).
- A stage that is already tripping or has operated stops watching its
  conditions (constant root functions): the frequency that keeps
  oscillating around the threshold after the disconnection no longer
  stops the integrator at every crossing (IEEE 39 with EDAC: ~27
  crossings per operated stage).  The `--report` output lists the
  crossings per device and root (`root_events`).  The relay logic does
  not change (those crossings were already ignored); only the step
  sequence changes.  `options.relay_watch_operated: true` restores the
  previous behavior.
- The same crossing is never counted twice.  The root is located on
  the step interpolant; the restart projects the algebraic variables
  and goes back to order 1, and the root function can cross zero again
  by ~1e-10 Hz within ~1e-8 s.  Without protection this produced
  spurious pickup and reset at the same instant (36 pairs per run in
  IEEE 39; one delayed a stage-2 trip by 0.46 s).  IDA's rule: after a
  restart, a root function within `root_rearm_tol` × scale
  (scale = max(1, |threshold|); default 1e-7, i.e. 5.9 µHz at 59.3 Hz)
  is masked with the sign of the far side of the crossing, until it
  leaves that band.  If it leaves on the other side it is a real
  crossing (located at the band edge): a reset 0.33 ms after the pickup
  still happens.  `--root-rearm-tol 0` restores the previous behavior;
  `--report` counts the duplicate pairs (`root_duplicates`, and
  `duplicates` per root in `root_events`; `--log-level debug` names
  each one).  A root that its device redefines when it changes mode
  (the release condition of a limiter) is never masked: a per-root
  generation counter releases it immediately.  What the counter still
  sees are those limiters that clamp and release immediately (AVR and
  governors without net drive), not repeated crossings.
- Time delay 0 and breaker 0: acts at the instant of the crossing.
- Each stage trips only once.
- Simultaneous roots: when several root functions change sign at the
  same instant (relays with the same threshold on one meter), the
  integrator reports all of them (`RootHit::also`).  Without this, the
  second one would be left on the other side with no visible crossing
  and its relay would not reset.  The option
  `SimulationOptions::simultaneous_roots` (default `true`) returns to
  the previous behavior.
- A jump of the measurement at an event (with no visible crossing
  through the restart) is detected by `update_modes`, which every
  re-initialization calls, with a dead band of 1e-4·max(1, |threshold|)
  (5 mHz at 50 Hz, smaller than a relay's accuracy) so that the
  re-initialization after a root does not undo the crossing.
- Inverse time (voltage relay, `curve: "inverse"`): a differential
  accumulator integrates 1/T(M), T(M) = tms·k/(M^α − 1), M = V/V_pu
  (overvoltage) or V_pu/V (undervoltage); it trips on reaching 1
  (instantaneous reset).

Available measurements: bus frequency [Hz], RoCoF [Hz/s], bus |V|
[p.u.], machine speed [Hz], load angle |wrap(δ − θ_terminal)|
[degrees], Efd [p.u.], |P| of a line at its `bus_a` end [MW] and the
open state of a line (discrete).

## 4. Input data (`*.dyn.json`, `protection.hpp`)

Flat records (one element per stage or table row); all references are
gtopt planning uids (the same ones as in the network case).

| Array | Record | Use |
|---|---|---|
| `frequency_meter_array` | `bus`, `tf`, `t_rocof` | frequency/RoCoF meter (optional) |
| `frequency_relay_array` | `bus` or `generator`, `f_hz`, `f_dropout_hz`, `mode`, `rocof_hz_s`, `delay`, `breaker_time`, actions | under/over-frequency and/or df/dt stage |
| `voltage_relay_array` | `bus`, `v_pu`, `mode`, `curve`, `tms`, `k`, `alpha`, `delay`, `breaker_time`, actions | under/overvoltage, definite or inverse time |
| `generator_protection_array` | `generator`, `over_speed_hz`, `under_speed_hz`, `pole_slip_deg`, `efd_max`, `efd_min`, `delay`, `breaker_time` | generator trip |
| `edac_array` | `scheme`, `stage`, `demand` or `bus`, `meter_bus`, `f_hz`, `f_dropout_hz`, `rocof_hz_s`, `delay`, `breaker_time`, `shed_fraction` | EDAC table row |
| `edag_array` | `mode` (`trip` EDAG / `reduce` ERAG), `trigger` (`frequency`, `line_flow`, `line_open`), `bus`, `f_hz`, `f_dropout_hz`, `f_mode`, `rocof_hz_s`, `line`, `p_mw`, `delay`, `breaker_time`, `generators`, `fraction` | generation disconnection or reduction |
| `protection_override_array` | `array`, `record`, `field`, `value`, `reason` | explicit change of a value (only in the instance file) |

Relay actions: `shed_demand` (+ `shed_fraction`), `trip_generator`,
`open_line`.  Units: Hz, Hz/s, p.u., degrees, s, MW; fractions in
(0, 1].  A negative RoCoF threshold operates with falling frequency
(df/dt ≤ threshold), a positive one with rising frequency.

New scheduled events (`event_array`): `generator_trip`
(`generator`), `generation_reduce` (`generator`, `fraction`),
`load_shed` (`demand`, `fraction`, default 1), `load_reconnect`
(`demand`), `reference_change` (`generator`, `ref` vref | pref | ref |
plant_pref, `value`, `mode` absolute | delta; docs/dyn-json.md).

### Protection library

The scheme settings can live in separate files (`ProtectionLibrary`:
the six arrays of the table) listed in `protection_files` of the
side-car (paths relative to the side-car), so that gtopt reads the same
file (optimal EDAC design).  Merge rule:

- a single definition per uid and array;
- a uid defined again (side-car or another library) is an error unless
  both records are identical in canonical form (their daw_json_link
  serialization): the order of the files never changes a value;
- a value only changes with an explicit `protection_override` of the
  side-car, applied after the merge;
- the source file of each record and each override (previous value,
  new value, file, reason) are kept in `provenance_array`.

### Validation (`protections` family of `validate_case`)

Errors: dangling uid (`ref.bus|line|generator|demand`), repeated uid,
range (`range.protection`: delays ≥ 0, fractions in (0, 1], slip angle
in (0, 180) degrees, frequency thresholds > 0, RoCoF ≠ 0),
enumerations, missing condition, missing or invalid measurement (RoCoF
on a machine speed, generator without a machine model) and the sum of
the EDAC fractions of a demand > 1 (`edac.total_share`).  Warning:
relay without action (`protection.no_action`).

## 5. Outputs

`gtopt_dyn --protection-out DIR` writes with gtopt's CSV writer
(Arrow):

- `events.csv`: t [s], device, stage, action (`pickup`, `reset`,
  `trip`, `operate`, `shed_load`, `trip_generator`, `open_branch`,
  `island`, `island_deenergised`, ...), element, MW (shed, tripped or
  lost; branch flow on opening) and detail;
- `shed_by_stage.csv`: MW shed per stage, first and last instant,
  number of operations;
- `frequency_metrics.csv`, one row per frequency signal (each meter
  `<m>.f` and each machine speed): f0, nadir and its instant, zenith,
  extreme RoCoF over a sliding window (default 0.5 s,
  `--rocof-window`) and its instant, quasi-steady-state frequency (mean
  of the last second) and time below each threshold (49.5, 49.0, 48.5,
  48.0 Hz) since `--t-event`.

## 6. Tests

| Level | File | What it checks |
|---|---|---|
| unit | `test_switching_topology.cpp` | admittance after switching = network built without the branch; LU without new analysis; ring opened twice → two islands; source-less island frozen and flagged; reconnection; generator trip and load shedding |
| unit | `test_protection_relays.cpp` | pickup, time delay and breaker with exact times; signal that returns before the time delay (no trip); zero time delay; two stages; inverse time against quadrature |
| unit | `test_protection_schema.cpp` | library (one definition per uid, explicit overrides, provenance); validator rules; metrics on an analytic trace |
| unit | `test_bus_frequency.cpp` | exact wrap at ±π, ±3π and within a few ulp; angle gradient; washout across the ±π cut |
| e2e | `test_protection_kundur.cpp` | Kundur two areas: G1 trip, the measurement spike does not trip, gradient and frequency stages shed with exact times, the frequency settles higher than without EDAC; separation into two live areas and then a dead one |
| major | `test_protection_ieee39.cpp` | IEEE 39 with the EDAC of [7] on the 19 loads and the trip of G 09: stages in order, shed between 830 MW and 830 MW + one stage, nadir; without EDAC the frequency drops below 58 Hz |

## 7. Regulatory context (reference values)

Values verified in the primary sources (copies in
`~/data/fuentes/<fuente>/` with `SOURCES.txt`, consulted 2026-12-06):

- **NTSyCS** [1]: under-frequency EDAC of at least 30 % of the demand,
  in stages increasing with severity (art. 5-11); measurement in 6
  cycles or less and total operation, breaker included, in 200 ms or
  less; the Coordinador may require RoCoF measurement (art. 5-12);
  under-voltage EDAC of at least 20 %, measurement in 120 ms and
  adjustable time delay from 0 to 1 s (arts. 5-13, 5-14); units must
  withstand RoCoF of up to 2 Hz/s measured over 500 ms (art. 3-11 c);
  minimum frequency of 48.30 Hz in the 200 kV or higher network after a
  single contingency (Title 5-6).
- **CEN 2025 EDAC study** [2, Table 1-1]: stages at 48.9 / 48.7 / 48.5
  / 48.3 Hz with 2 / 3 / 4 / 6 % of the demand, and two stages of
  −0.6 Hz/s supervised at 49.0 and 48.8 Hz with 5 % each (25 % net).
  The study does not publish the per-stage time delays or the RoCoF
  window; it repeats the 200 ms limit of art. 5-12.  The extreme
  contingency schemes use −0.9 / −1.8 / −2.2 Hz/s enabled at 49.5 Hz
  [3, Table 5-16].  These tables are written directly as `edac_array`
  rows (one record per stage and demand, `rocof_hz_s` with a
  supervision `f_hz`).
- **Bolivia** [4]: normal band 49.75–50.25 Hz, maximum deviation
  900 mHz, exceptional range 47.5–52 Hz.  There is no public table of
  the CNDC EDAC stages.
- **NERC PRC-006-5** [5]: design for imbalances of up to 25 %;
  under-frequency performance curve of 58.0 Hz up to 2 s and 59.3 Hz
  after 60 s.
- **RoCoF window** [6]: ENTSO-E recommends 180–240 ms for protection
  and 500–1000 ms for area assessment; the NC RfG/DCC uses 500 ms.
  That is why the default value of `--rocof-window` in the metrics is
  0.5 s, while the relays' meter uses T_r = 0.2 s.

## 8. IEEE 39-bus study (`cases/ieee39_ufls`)

Network and machines from `cases/pf2gtopt_ieee39` (GENCLS, H and X'd
from Athay et al. 1979 as given by Pai 1989; G 01 is the equivalent of
the rest of the system, H = 500 s on 100 MVA).  Each unit has a TGOV1
(5 % droop on its rated power) **without spinning reserve** (`vmax` =
dispatch), the 0 % reserve case of Li et al. [7].  Conventional
stage-based scheme of [7, Sec. V-A, Table I] on the 19 loads: 59.5 /
59.3 / 59.1 / 58.9 Hz, 7 % of the load each, time delay 0.3 s, and the
slow stage 5 (2.5 % at 59.5 Hz after 10 s).  Event: trip of G 09 (bus
38, 830 MW, the "generator 38" of [7]).  `make_case.py` regenerates the
case.

**Digitized reference.**  [7] reports its results only in figures.
`li2020/digitize_fig12.py` digitizes the 830 MW stage-based curve of
its Fig. 12 (COI frequency, no reserve; accepted manuscript, p. 7).
The raster image is extracted with `pdfimages`, the axes are calibrated
with the figure's own tick marks and the curve is traced pixel by pixel
(resolution 0.036 s and 0.007 Hz).  The points are in
`li2020/fig12_830mw_stage.csv` (369 points); the image is not
redistributed.  `li2020/compare.py` computes our own COI frequency
(Σ H_i Δω_i / Σ H_i without the tripped unit) and writes
`li2020/comparison.csv`.

**Inertia variant.**  The initial slope of their curve is −0.957 Hz/s
(from 1.056 to 1.556 s).  With Athay's H it is −0.32 Hz/s: their model
has Σ H·S ≈ 26 000 MW·s, against 78 270 MW·s here.  The variant
`ieee39_ufls_hli.dyn.json` scales all H by 0.3324 to match that slope.
It is a declared calibration, not a datum.

Results (BDF, default tolerances; errors = gtopt_dyn − [7]):

| | [7] Fig. 12 | Athay's H | error | H × 0.3324 | error |
|---|---|---|---|---|---|
| COI nadir | 59.16 Hz | 59.24 Hz | +0.08 Hz | 59.17 Hz | +0.008 Hz |
| nadir instant | 2.06 s | 11.59 s | +9.5 s | 2.53 s | +0.47 s |
| f at 20 s (end of the figure) | 60.00 Hz | 59.46 Hz | −0.54 Hz | 59.77 Hz | −0.23 Hz |
| f at 60 s | — | 60.00 Hz | — | 60.01 Hz | — |
| RMS error in [1, 20] s | | | 0.61 Hz | | 0.57 Hz |
| maximum error in [1, 20] s | | | 0.77 Hz | | 0.83 Hz |
| shed stage 1 | not reported | 426.8 MW (19 loads) | | 426.8 MW | |
| shed stage 2 | not reported | 426.8 MW (19) | | 426.8 MW | |
| shed stage 5 | not reported | 152.4 MW (19) | | 152.4 MW | |
| total | not reported | 1006.0 MW | | 1006.0 MW | |

These values match (±0.002 Hz) those from before the changes of
2026-12-07.  An intermediate version gave, with H × 0.3324, the nadir
at 3.49 s and f(20 s) 60.06 Hz (RMS 0.43 Hz): stage 2 of load 28
received a pickup and, 2e-11 s later, a spurious reset (the same
crossing detected twice after the restart), tripped 0.46 s late and
let stage 3 of load 20 operate.  With the root re-arming rule (below)
that error disappears; the better fit of that version was an artefact.
Reset at the threshold (the semantics of [7], `relay_f_dropout_hz` 0)
remains sensitive to the event sequence: a perturbation of 1e-10 p.u.
of the initial point moves the nadir by 0.7 mHz.  With a differential
of 0.02 Hz it does not move it (< 0.1 mHz).

Without EDAC (Athay's H) the frequency keeps falling: 55.5 Hz at 60 s.

Reading:

- With the matched inertia, the nadir matches [7] within the
  digitization resolution (+0.006 Hz), with a 0.47 s delay.
- After the nadir the curves separate.  In [7] the frequency returns to
  60 Hz in about 8 s.  Here it stays flat at 59.18 Hz until stage 5
  operates (11.8 s), and reaches 60 Hz only at 60 s.
- The cause lies in the model, not in the scheme.  Stages 1 and 2 add
  up to 854 MW, more than the 830 MW lost, but the GENCLS machines have
  constant E' (no AVR).  Without AVR the voltages stay low and the
  constant-impedance load (∝ V²) balances with the generation at that
  frequency.  [7] uses GENROU with IEEET1, which restores the voltage,
  and frequency-dependent loads, so their surplus brings the frequency
  to 60 Hz.
- [7] does not give the MW per stage.  Here the four stages either
  operate completely or do not operate: stages 3 and 4 do not operate.
- The remaining error comes from the machine data (GENCLS without AVR
  or IEEEG1 governor) and not from the protection engine: the pickup,
  time delay and trip times are verified separately with a tolerance
  of 1e-9 s (`test_protection_relays.cpp`).
- NERC PRC-006-5 [5] requires ≥ 59.3 Hz at 60 s.  The case complies
  (60.00 Hz).

## 9. Computation times

RelWithDebInfo build (g++-15, `-O2 -g`), one thread, own LU.
Median of 3 runs of `gtopt_dyn`.  The phases are those printed by
`phases [s]` and written by `--report` (object `phases`: `load_s`,
`build_s`, `integrate_s`, `write_s`).  "Integrate" is
`Simulation::run`, which includes switching, the restart after each
event and the output projection.

| Case | Simulated | Unknowns | Steps | Roots | Load | Build + init | Integrate | Write |
|---|---|---|---|---|---|---|---|---|
| Kundur + EDAC (`kundur_edac`) | 20 s | 90 | 1036 | 105 | 0.004 s | 0.001 s | 0.075 s | 0.050 s |
| IEEE 39 + EDAC (`ieee39_ufls`) | 60 s | 204 | 4037 | 655 | 0.009 s | 0.001 s | 0.615 s | 0.415 s |
| IEEE 39 + EDAC, H × 0.3324 | 60 s | 204 | 6026 | 864 | 0.012 s | 0.001 s | 0.661 s | 0.423 s |
| IEEE 39 without EDAC | 60 s | 204 | 1202 | 11 | 0.006 s | 0.001 s | 0.240 s | 0.213 s |

The EDAC adds 4 unknowns per bus meter (19 meters in IEEE 39) and one
root per condition and timer.  With the EDAC there are 3.4 times more
steps: each stage operation restarts the integrator with a small step
(57 operations and 146 pickups).  The "write" is the trajectory CSV and
the three protection tables.

## 10. Limitations

- An energized island stays in the common nominal-frequency frame;
  there is no per-island angular reference (not needed for phasors, but
  the absolute angles of separated islands drift).
- The imbalance logged when islands separate does not include losses.
- The jump of the bus angle at a switching produces a spike in the
  measured frequency (as in a real angle-based relay).  The
  `rocof_hz_s` metric takes the direction of the larger excursion so as
  not to report the recovery from that spike.  Even so, the nadir of a
  meter can be that spike; for the system nadir use a machine speed.
- Load reconnection (`load_reconnect`) restores all the shed load, not
  one stage.
- Inverse time exists only in the voltage relays.  The line-flow
  measurement uses |P| at the `bus_a` end.
- The IEEE 39 comparison with [7] uses its digitized figure
  (±0.007 Hz) and a declared inertia calibration; the machine models
  differ (GENCLS without AVR here).
- IEEE C37.117, C37.106 and C37.102 are paywalled: their values are not
  cited.

## 11. References

1. CNE, *Norma Técnica de Seguridad y Calidad de Servicio*, version
   January 2026, Res. Ex. 45,
   <https://www.cne.cl/wp-content/uploads/2026/02/2026.01.28_NTSyCS_RES45.pdf>.
2. Coordinador Eléctrico Nacional, *Estudio de Esquema de Desconexión
   Automática de Carga — Informe Final*, July 2025,
   <https://www.coordinador.cl/wp-content/uploads/2025/07/Estudio-EDAC-2025_Informe-Final.pdf>.
3. Coordinador Eléctrico Nacional, *Informe de Servicios Complementarios
   2026 (definitivo)*, 23-12-2025,
   <https://www.coordinador.cl/wp-content/uploads/2025/12/2025.12.23-Informe_SSCC_2026-Definitivo.pdf>.
4. AETN, Res. 337/2026, NOp 00 *Condiciones de Desempeño Mínimo*, Table 1,
   <https://www.cndc.bo/wp-content/uploads/marco-legal/normas/AETN_337_2026%20NOp00%20-%20Anexo.pdf>.
5. NERC, *PRC-006-5 Automatic Underfrequency Load Shedding*, Attachment 1,
   <https://www.nerc.com/pa/Stand/Reliability%20Standards/PRC-006-5.pdf>.
6. ENTSO-E RG-CE SPD, *Frequency Measurement Requirements and Usage*,
   Final v7, 29-01-2018, Table 1,
   <https://eepublicdownloads.entsoe.eu/clean-documents/SOC%20documents/Regional_Groups_Continental_Europe/2018/TF_Freq_Meas_v7.pdf>.
7. C. Li et al., "Continuous Under-Frequency Load Shedding Scheme for
   Power System Adaptive Frequency Control", *IEEE Trans. Power
   Systems* 35(2), 2020, doi:10.1109/TPWRS.2019.2943150 (accepted
   manuscript: <https://www.osti.gov/servlets/purl/1823370>).
