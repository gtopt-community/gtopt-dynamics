# TGOV5 with the data of TER Andina U1 (CTA)

Source: CEN Infotécnica, unit 1964 (TER ANDINA U1), study "Estudio de
representación dinámica de las instalaciones de acuerdo a la NTSyCS,
Entrega Nº3, Informe de implementación de modelos, Unidad CTA"
(document 126760), Table 12 "Parámetros del modelo de turbina de vapor y
caldera" and Gráfico 57 (block diagram).
<https://api-infotecnica.coordinador.cl/v1/unidades-generadoras/1964/>

The study implements PSS/E TGOV5 (IEEE PES-TR1 2013, Fig. 2-10) in
DIgSILENT as `CTA_RAV` / steam turbine + boiler, with three blocks added
by the consultant.  gtopt-dynamics compares the **TGOV5 core only**.

## Parameters (Table 12)

| TGOV5 | CTA | value | | TGOV5 | CTA | value |
|---|---|---|---|---|---|---|
| T3 | T3 | 0.1 s | | K14 | K14 | 0.0155 |
| UO / UC | Uo / Uc | 1 / −5 p.u./s | | RMAX / RMIN | Rmax / Rmin | ±0.02 p.u./s |
| VMAX / VMIN | Vmax / Vmin | 1 / −0.039 | | LMAX / LMIN | Lmax / Lmin | 1 / 0 |
| T4, T5, T6, T7 | T4…T7 | 0.2, 0.6, 0.8, 1.0 s | | KL, KMW, TMW | Kl, Kmw, Tmw | 0, 1, 10 s |
| K1, K3, K5, K7 | K1…K7 | 0.5, 0.3, 0.2, 0 | | ΔPE | Dpe | 0.03 |
| K9 | K9 | 0.075 | | KI, TI, TR, TR1 | Ki, Ti, Tr, Tri | 0.0227, 1800, 110, 5 s |
| K10, K11 | K10, K11 | 0.05, 0.7431 | | CMAX / CMIN | Cmax / Cmin | 1.2 / 0 |
| K12, K13, B | K12, K13, B | 0, 0, 0 | | TD, TF, TW | Td, Tf, Tw | 5, 140, 27 s |
| C1, C2, C3 | C1, C2, C3 | 0.7, 1, 1 | | CB | Cb | 192.3076 s |

The table gives no K, T1, T2 (the speed path of the core): the CTA's
frequency response goes through the RPF block below.  `test_tgov5.cpp`
uses K = 1/R with the Infotécnica sheet's R = 0.14 and T1 = T2 = 0.

## Known differences (not modelled)

- **CVC** (conmutación vacío/carga): a PI on the frequency error at no
  load, switched off when the unit carries load.
- **RPF** (regulación primaria): frequency dead band ±25 mHz (dband
  0.0005 p.u.), droop drp = 14 %, contribution limited to ±8 MW
  (L_rpf = 0.0476 p.u.), added to the load set point.  A candidate model
  for later (a dead band, a gain, a clamp on the TGOV5 set point).
- **Psetpoint**: the MW-to-pressure set-point table with its rate limit
  (Rspremax ±5.081e-5 p.u./s) replaces K13·MW + C3.

## Fuel delay

TD = 5 s is a Padé 2/2 (docs/dyn-json.md, TGOV5).  The fuel path is
slow: 1/(2π·TF) ≈ 1.1 mHz with TF = 140 s, where ω·TD ≈ 0.036 rad,
far inside the approximation's range (phase good up to ω·TD ≈ 3).

## Steady state with these data

K13 = KL = 0: PT0 = PSP0 = C3 = 1, Po0 = x0 = ms0 = Pm0 (K1 + K3 + K5 +
K7 = 1), fuel0 = ms0, pressure-controller output c0 = ms0·(1 − K10) −
K11·Pe0.  `test_tgov5.cpp` checks it, a K13·KL ≠ 0 variant against the
closed-form root, a load step and the reduction to IEEEG1.

## Plot-level comparison: pending

The study's validation (Gráficos 59–69, tests 01–04) are disturbances of
the SING system model (unit trips, line faults) recorded at CTA, with
the added blocks active.  They are not reproducible on a single-machine
case and their curves are images in the PDF; the plot-level comparison
of the TGOV5 core needs those curves digitised and the SING operating
point.  Until then TGOV5 is labelled `reduction-only`: it carries the
reduction to IEEEG1 (validated against ANDES) and the closed-form
steady state, not a comparison with the CTA curves.
