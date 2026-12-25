# Short circuit (IEC 60909-0:2016) and short-circuit ratios

`gtopt_dyn --short-circuit` computes the short-circuit currents of a
stability network with the method of the equivalent voltage source at
the fault location (IEC 60909-0:2016), and the short-circuit ratios of
converter-interfaced plants (SCR, WSCR, CSCR).  The same sequence
networks are a reusable component: the RMS engine builds the fault
shunt of an unbalanced fault from them (section "Use from the RMS
engine").

Code: `include/gtopt_stability/short_circuit{,_data}.hpp`,
`source/short_circuit{,_io,_cli}.cpp`, tests
`test/source/test_short_circuit.cpp`, validation scripts
`tools/sc_validate/`.

## Quick start

```bash
gtopt_dyn --short-circuit --case NET.json --sc NET.sc.json \
  [--dyn NET.dyn.json] --fault 3ph,1ph,2ph,2phg --scr --out sc.json
gtopt_dyn --short-circuit --gtopt-case PLANNING.json \
  --operating-point DIR --block s,t,b --sc NET.sc.json
gtopt_dyn --short-circuit --help
```

Without `--out` a table goes to stdout (bus, fault, c, I''k, ip, Ib, Ith,
S''k, κ, R/X); with `--out` the JSON report holds the same per bus and
fault plus Z1, Z2, Z0 [Ω], the SCR per POI, WSCR / CSCR per group, the
warnings and the run time.

| option | default | meaning |
|---|---|---|
| `--fault LIST` | `3ph` | `3ph`, `2ph` (LL), `1ph` (LG), `2phg` (LLG) |
| `--sc-case max\|min` | `max` | c_max / c_min, K factors (max), conductor temperature (min) |
| `--bus UID` | every bus with a voltage | fault locations (repeatable) |
| `--kappa b\|c` | `c` | peak factor: method B (1.15·κ) or C (equivalent frequency) |
| `--ibr off\|iec\|limited` | `iec` | converter contribution (below) |
| `--tk S` | 1 | fault duration of I_th |
| `--tmin S` | 0.1 | minimum time delay of I_b (μ, q) |
| `--lv-tol 6\|10` | 10 | LV tolerance: c_max 1.05 / 1.10 |
| `--c-max`, `--c-min` | table 1 | override the voltage factors |
| `--line-temp C` | 80 | conductor end temperature of the min case |
| `--r-fault`, `--x-fault` | 0 | fault impedance [Ω] |
| `--missing default\|skip\|error` | `default` | generators with no short-circuit data |
| `--scr`, `--scr-c X` | off, 1 | SCR report and its voltage factor |

## Method

- **Sequence networks.**  Positive (1), negative (2) and zero (0)
  admittance matrices on the case's per-unit base, built once and
  factored with gtopt-lu, the gtopt sparse LU, (the complex system as its real
  2n form `[G −B; B G]`).  One column of the impedance matrix per fault
  gives Z_ii, the partial currents and the converter coupling Z_ij.
  Loads, line charging and shunts are left out of systems 1 and 2
  (IEC §5); zero-sequence capacitances are optional
  (`ScOptions::zero_sequence_capacitance`).  Zero-impedance branches
  merge their buses.  Buses with no source get a zero result and a
  warning.
- **Voltage factor** c: table 1 of IEC 60909-0 (`c_max` 1.10 above
  1 kV, 1.05 / 1.10 below by the LV tolerance; `c_min` 1.00 / 0.95).
- **Correction factors** (max case only):
  K_G = (U_n/U_rG)·c_max/(1 + x''_d·sin φ_rG) (eq. 18);
  K_T = 0.95·c_max/(1 + 0.6·x_T) (eq. 12a), on the pairs of a
  3-winding transformer (eq. 13) and converted back to the star;
  power-station units K_S (with OLTC, eq. 22) and K_SO (without, eq. 26),
  and the pandapower-style internal fault between machine and unit
  transformer.
- **Faults.**  3ph: I''k = c·U_n/(√3·|Z1|).  LL: √3·|I1|.  LG:
  3·|I1| with I1 = c·U_n/√3/(Z1+Z2+Z0+3Z_f).  LLG: the larger phase
  current, and the earth current 3·|I0| (`ike_ka`).
- **Peak** i_p: κ = 1.02 + 0.98·e^(−3R/X) with method C (R/X of the
  impedance at f_c = 0.4·f, R_Gf = 0.05 / 0.07 / 0.15·X''_d) or method
  B (1.15·κ, capped at 2.0 above 1 kV, 1.8 below).
- **Breaking** current I_b: the meshed-network formula of §9.1.2.2
  (eq. 75): I_b = I''k − Σ (ΔU''_Gi/c·U_n/√3)·(1−μ_i)·I''_kGi
  − Σ ... (1 − μ_j·q_j)·I''_kMj, μ by eq. 70 interpolated in t_min,
  q of the motors (eq. 73).
- **Thermal** I_th = I''k·√(m + n), n = 1 (far-from-generator),
  m from eq. 102; m → 2 (I_th → √3·I''k) as R/X → 0.

### Converter-interfaced plants

Two documented modes (`--ibr`):

- `iec` (IEC 60909-0:2016 §6.8): full converters are current sources
  I_skPF = k·I_rG (default k = 1.1, the ratio of the maximum RMS fault
  current), added to the voltage-source result through the coupling of
  the impedance matrix, magnitudes summed:
  I''k = I''k,max + Σ_j |Z_ij|/|Z_ii|·I_skPF,j (eq. 29, conservative).
  Doubly-fed units are an impedance Z_WD = κ_WD·U_n/(√2·i_WDmax)
  (§6.7).
- `limited`: voltage-controlled reactive injection, the k-factor
  practice of the grid codes (VDE-AR-N 4120, IEEE 2800-2022):
  I_q = min(k_dv·ΔU, k)·I_r, 90° behind the terminal voltage, solved by
  a damped fixed point on the network voltages
  (`ibr_iterations` in the report).
- `off`: no contribution (the IEC 2009 practice, the minimum case).

Only the maximum case takes them.

### Short-circuit ratios

With `--scr` the report adds the ratios on the plain network (c =
`--scr-c` = 1, no correction factor, no converter contribution):

- **SCR** = S''k(POI)/P_r per converter POI (`ScMachine::poi`, default
  its bus; P_r = `p_rated_mw`, else `sn_mva`).
- **WSCR** (ERCOT) = Σ S''k,i·P_i / (Σ P_i)² per `ScrGroup`.
- **CSCR** (NERC) = S''k of the group's POIs tied together / Σ P_i,
  with S''k = c·S_b·|1ᵀ Z_G⁻¹ 1| (Z_G the impedance matrix of the
  POIs).  A group with no `machines` holds every converter.
- **ESCR**, CIGRE convention, the default:
  ESCR = (S''k(POI) − Q_sh) / P_r per POI.  Q_sh is the reactive power
  of the shunts / filters at the POI at nominal voltage: the net
  `b_shunt` [MVAr at 1 p.u., capacitive > 0] of the POI's bus (and of
  the buses tied to it by zero-impedance lines); P_r is the NOMINAL
  rating of the converters there (`p_rated_mw`, else `sn_mva`, else
  the dyn model's `mbase`), never the dispatched P.  A capacitor bank
  lowers the ESCR, a reactor raises it.
- **MIESCR**, the CIGRE multi-infeed form, always reported next to the
  ESCR (it does not change `compliant`):
  MIESCR_i = (S''k,i − Q_sh,i) / (P_r,i + Σ_{j≠i} MIIF_ij·P_r,j),
  MIIF_ij = ΔU_i/ΔU_j, the voltage change at POI i for a small
  (≈ 1 %) reactive-shunt voltage step at POI j.  Source: CIGRE WG
  B4.41, *Systems with multiple DC infeed*, Technical Brochure 364
  (2008), which defines MIIF and the multi-infeed ESCR for LCC
  inverters.  TB 364 is not freely readable; the formula is taken as
  restated, with the impedance-matrix form, by Energies 10(3):396
  (2017), eqs. (3)–(4), doi:10.3390/en10030396 (MIIF_ij = |Z_ij/Z_jj|),
  and the ≈ 1 % step by the multi-infeed literature citing TB 364.
  gtopt-dynamics computes MIIF from the positive-sequence impedance
  matrix of the plain network: a reactive current step ΔI_j gives
  ΔU = Z·ΔI, so ΔU_i/ΔU_j = Z_ij/Z_jj (the linear-network equivalent of
  the switching test).  Applying it to IBR POIs is an extension (CIGRE
  TB 671, WG B4.62, 2016, *Connection of wind farms to weak AC
  networks*, treats weak-grid screening of wind plants; its use of
  ESCR / MIIF was not verified).  A POI whose MIESCR is below
  `--escr-min` while its ESCR passes gets a warning: the plain ESCR
  overstates the strength there.
- **ESCR, AT IBR 2026 text** (only with `--escr-mode at_ibr_2026`,
  `EscrMode::at_ibr_2026`): S''k(POI)/(P_r + K), with the IBR
  interaction factor K = Σ_j IF_ij·P_j over the other converter POIs
  and IF_ij = |ΔU_i/ΔU_j| for a voltage step at j = |Z_ij|/|Z_jj|
  (CIGRE B4 multi-infeed interaction factor; AT IBR 2026 (CNE)
  Art. 4-8).  P_j is the rated power (the AT takes the dispatched power
  of the robustness study's scenarios; not implemented).  K is reported
  (`k_mw`) in both modes.
- **Compliance**: a POI with SCR < `--scr-min` (3) or ESCR <
  `--escr-min` (1.5) -- AT IBR 2026 Art. 4-8 for a GFL IBR -- is marked
  `compliant: false` (table column `ok` = `NO (EMT)`) with a warning
  that the positive-sequence RMS model of a grid-following converter
  is not reliable there and an EMT study is recommended.  `0` disables
  a limit; the limit applies to the ESCR of the selected `--escr-mode`.
  JSON per `scr_pois` entry: `k_mw`, `q_shunt_mvar`, `escr`, `miescr`,
  `escr_mode` (`cigre` | `at_ibr_2026`), `compliant`.

## Data: the short-circuit side-car (`*.sc.json`)

Uid-keyed library file, merged like the network and `*.dyn.json`
files (`--sc` repeatable).  Every field is optional; a default taken is
one warning line in the report.  Impedances are per unit on `s_base`
unless the field says otherwise.

A generator out of service in the network (`active: false`,
`out_of_service.hpp`) gives no fault current: its `sc_machine` entry and
its dyn / default data are skipped, so the results are those of the case
without the unit (also in the sequence networks of the RMS engine's
unbalanced faults).  `sc_machine.active = false` switches off one
side-car machine alone.

| array | fields |
|---|---|
| `sc_line_array` | `line`, `r0`, `x0` (default 3·r, 3·x), `b0` (default 0.6·b) |
| `sc_transformer_array` | `line`, `sn_mva` (K_T), `xt` (x_T on the rating), `vector_group` (`YNd`, `Dyn`, `YNyn`, `ZNy`, ...; upper case = `bus_a`; unset: YN on the HV side, d on the other, a warning), `r0`, `x0`, neutral earthing `rn_a`, `xn_a`, `rn_b`, `xn_b`, `oltc`, `pt` |
| `sc_transformer3w_array` | `line_a`, `line_b`, `line_c` (star branches), pair reactances `x_ab`, `x_ac`, `x_bc` |
| `sc_machine_array` | `generator` or `bus`, `kind` (`synchronous`, `network_feeder`, `asynchronous`, `full_converter`, `doubly_fed`), `active`, `sn_mva`, `un_kv`, `xdpp`, `ra`, `x2`, `x0`, `cos_phi`, `pg`, `unit_transformer`, `rn`, `xn`; feeder `s_sc_max_mva`, `s_sc_min_mva`, `rx`, `x0x`, `r0x0`; motor `lrc`, `p_rated_mw`, `pole_pairs`; converter `k`, `kappa`, `k_dv`, `poi` |
| `scr_group_array` | `name`, `machines` (empty: every converter) |

Zero sequence of a transformer by vector group: `YNyn` a series branch
(with 3·Z_n of both stars); an earthed star against a delta a shunt at
the star side; an earthed zigzag a shunt; every other group no path.
A machine without data falls back on `*.dyn.json` (GENROU / GENSAL /
sixth order X''d, GENCLS X'd, REGC_A rating as a converter), else on
the defaults of the `--missing` policy.

## Use from the RMS engine (unbalanced faults)

Implemented: [`fallas-desbalanceadas.md`](fallas-desbalanceadas.md)
(events `bus_fault`/`line_fault` with `fault_type`, `pole_open`,
`pole_close`; `gtopt_dyn --sc`).  The RMS negative sequence adds the
loads, bus shunts and line charging (`ScOptions::y2_shunt_by_bus`), and
`open_pole_impedance` gives the open-pole series impedance.

The sequence networks are a component, not private to the
short-circuit report:

```cpp
auto seq = build_sequence_networks(nc, sc_data, &dyn);  // c = 1, no K, no IBR
// at a bus
auto z = (*seq)->sequence_impedance(bus_uid);           // Z1, Z2, Z0, earth
// at a point alpha along a line (no new node)
auto zl = (*seq)->sequence_impedance_on_line(line_uid, alpha);
std::complex<double> zsh = fault_shunt_impedance(FaultType::line_to_ground, *z, zf);
// full matrices if needed
SequenceMatrix y2 = (*seq)->sequence_matrix(2);
```

The RMS engine keeps solving only the positive-sequence network.  An
unbalanced fault is the shunt Z_Δ between the fault point and earth on
that network (the classical sequence-network connection):

| fault | Z_Δ |
|---|---|
| 3ph | Z_f |
| LL | Z2 + Z_f |
| LG | Z2 + Z0 + 3·Z_f |
| LLG | Z2 ∥ (Z0 + 3·Z_f) |

1. Build the sequence networks once per topology, at case load, from
   the same `NetworkCase`, `*.sc.json` and `*.dyn.json`.  The machines
   enter with X2 (negative) and X0 / earthing (zero).  They are passive
   in systems 2 and 0, so Z2 and Z0 do not depend on the dynamic state.
2. When an event applies a fault (NTSyCS severities 2, 3, 4, 6, 7 and
   9: 1φ-G and 2φ-G), take Z2 and Z0 at the fault location (a bus, or
   a line point α for faults along a line), compute Z_Δ with
   `fault_shunt_impedance`, and add 1/Z_Δ to the diagonal of the
   positive-sequence Y at the bus.  For a line point, split the line in
   the DAE network at α and put the shunt there.  Remove it when the
   fault clears.
3. The positive-sequence voltages and currents then come out of the
   DAE solve directly.  The negative and zero sequences follow:
   I2 = −V1_f/Z_Δ-dependent terms (LG: I0 = I2 = I1) and
   V2 = −Z2·I2, V0 = −Z0·I0.  The negative-sequence currents of the
   machines (braking torque) come from a solve with the
   `sequence_matrix(2)` columns when the engine needs them.
4. A topology change (a line trip that clears the fault) invalidates
   Z2 and Z0.  Rebuild with the post-fault `NetworkCase`
   (`build_sequence_networks` costs one sparse factorization per
   sequence; see the SEN timing).

`live == false` means that no source reaches the point.  `earth ==
false` means that Z0 is infinite: LG and LLG become open (LG) or LL
faults.

## Validation

See the tables below; the scripts are in `tools/sc_validate/`
(`compare_pp.py` runs pandapower externally, `pp2stab.py` converts its
networks, `dgs2sc.py` converts a PowerFactory DGS export).

### Tier 1: hand-computed unit tests

`test/source/test_short_circuit.cpp` has 14 test cases.  They cover a
radial feeder with every fault type (κ B/C, I_th, fault impedance), the
min case, the LV c factors, K_G and I_b with μ, K_T and the vector
groups, the TR 60909-4 power-station unit without OLTC
(1.9755 / 39.5042 kA), the converter modes, SCR / WSCR / CSCR, islands,
ties, missing data, the side-car parser, the command, and the
reusable sequence networks (a line point against the explicitly split
network, the fault shunt against the fault currents).

### Tier 2: IEC TR 60909-4 and pandapower 3.5.6

`compare_pp.py` (pandapower in a separate uv venv, never linked).  The
TR 60909-4 reference values are the ones pandapower's
`test_iec60909_4.py` lists (TR tables / PowerFactory).

| network | quantity | buses | max abs error |
|---|---|---|---|
| TR 60909-4, 3ph max | I''k, i_p | 10 | 0.000 % |
| TR 60909-4, 3ph max | I_b | 10 | 0.66 % (motor buses 5, 6; ref unasserted in pandapower) |
| TR 60909-4, 2ph max | I''k, i_p | 10 | 0.001 % |
| TR 60909-4, 1ph max | I''k, i_p | 5 | 0.000 % |
| TR 60909-4, 3ph min | I''k | 10 | 0.001 % |
| TR4 small_with_gen | I''k, i_p / I_b | 4 | 0.000 % / 0.009 % |
| TR4 small_gen_only (PSU) | I''k, i_p / I_b | 2 | 0.005 % / 1.2 % |
| TR4 2gen (PSU) | I''k, i_p / I_b | 4 | 0.05 % / 1.2 % |
| pandapower ieee9 | 3ph, 2ph, 1ph I''k; i_p | 9 | 0.0006 % |
| pandapower ieee14 | 3ph, 2ph, 1ph I''k; i_p | 14 | 0.0003 % |
| pandapower example_simple | 3ph / 2ph | 7 | 0.000 % / 0.16 % |
| pandapower example_multivoltage | 3ph / 2ph | 57 | 1.55 % / 2.54 % |

The remaining differences are understood:

- **Converter current sources** (example_multivoltage,
  example_simple 2ph): pandapower adds the sources as phasors at
  −arg Z_jj.  We add the magnitudes of IEC 60909-0:2016 eq. (29), the
  conservative sum.  Without the sgens both networks agree to 1e-13.
- **LG behind a delta winding** (example_simple 1ph, 20 kV side of a
  YNd transformer): no zero-sequence path, so I''k1 = 0 here.
  pandapower reports k·I_r of the converter, 0.069 kA.
- **I_b of generator-only networks**: the PowerFactory values in
  pandapower's test are not asserted there.  Radial networks use the
  single-fed rule I_b = Σ μ_i·I''_k,i (§9.1.1), meshed ones eq. (75).
- **Tap positions**: pandapower's `calc_sc` takes the rated ratio (the
  IEC main tap position).  gtopt_dyn takes the ratio of the case.
  `pp2stab.convert(rated_taps=True)` matches pandapower (ieee14 had up
  to 6.5 % difference before).  A 2-bus check with tap −2 × 2.5 % gives
  7.6664 kA (ours, equal to the hand value with the tap) against
  7.8927 kA (rated ratio).
- **R''d = 0 in pandapower** leaves the generator out of the f_c
  scaling of method C (`kappa.py`), so `with_sc_data` sets R''d = R_Gf.

### Tier 3: a PowerFactory export

`dgs2sc.py` converts a PowerFactory DGS export through gtopt's
`pf2gtopt` pipeline (typed zero sequence of the lines, vector groups of
the transformer windings, 3-winding transformers, generator and
converter types).  No result for a real system is published here.

## gtopt integration proposal

gtopt already has the planning side of grid strength: a
`ReserveZone` with `fault_level_req` / `scr_min` over its
`ibr_generators`, provided by `ReserveProvision.fault_level_factor`
(x''d per unit, `xdpp`) and calibrated from a Z-bus by the AC check
(`ac_check_calibrate = strength`).  That is a linear, per-block
requirement: Σ u_g·S_g ≥ fault_level_req + scr_min·Σ P_ibr.  It is
the right place for SCR inside the optimization, and it should stay
linear there.  The IEC 60909 engine should stay in gtopt-dynamics,
which has the machine and sequence data.  Proposal:

1. **No IEC code in gtopt.**  gtopt must not link gtopt-dynamics, and
   the correction factors, sequence networks and converter models need
   the `*.sc.json` / `*.dyn.json` data, which belong to the stability
   case.  gtopt keeps its linear fault-level rows.
2. **Verification per block (P0, ready now).**  `gtopt_dyn
   --short-circuit --gtopt-case PLANNING.json --operating-point DIR
   --block s,t,b --scr` already reads gtopt's planning and dispatch
   through the integration path.  Run it on the AC-check block subset
   (peak net load, solar peak, night) with the committed units only
   (`status_sol`), and compare per POI the SCR / CSCR with the zone's
   `scr_min`.  Outputs: the same table as `ac_check_*.csv`, one row per
   zone and block.
3. **Calibration (P1).**  Feed the stability S''k back as
   `ReserveZone.fault_level_base` and `ReserveProvision.fault_level_factor`
   (the Z-bus-derived values the AC check sets today).  This is the
   same monotone loop as `ac_check_calibrate`, with the exact (IEC, c =
   1, committed units) S''k in place of the internal Z-bus estimate.
4. **One Z-bus builder (P2, no duplication).**  gtopt's strength
   calibration and gtopt-dynamics's positive-sequence system build the
   same nodal admittance matrix.  Move the plain positive-sequence
   builder (branch stamps, zero-impedance merge, `ComplexLu` on the
   gtopt-lu with the phase-turned rows) into gtopt next to
   `ac_power_flow`.  Then both tools compute the same S''k for the same
   case: `ac_check` with the planning's `xdpp`, gtopt-dynamics adding
   K factors, sequences and converters on top.
5. **Data in gtopt (optional).**  Only what the linear rows need:
   `Generator.xdpp` (exists on ReserveProvision), an optional
   `Generator.scr_poi` (the bus where the SCR is measured, default the
   generator bus) and `ReserveZone.cscr_min` when NERC CSCR is wanted
   instead of a sum.  Lines need nothing beyond r, x and taps.
   Vector groups, X0, earthing and the IEC factors stay in `*.sc.json`.
