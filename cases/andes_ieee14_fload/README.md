English | [Español](README.es.md)

# IEEE 14-bus with frequency-dependent exponential loads (ANDES reference)

Validation case of `exp_load_array` against
[ANDES](https://github.com/CURENT/andes) 2.0.0 (GPL-3.0; H. Cui, F. Li,
K. Tomsovic, IEEE Trans. Power Systems 36(2), 2021,
doi:10.1109/TPWRS.2020.3017019), model `FLoad` (PSAT / ANDES).

- Network: `andes/cases/ieee14/ieee14.raw` converted with
  `psse2gtopt --dyr`; voltage set points = the RAW `VS`, as in ANDES
  (which does not apply Qmax).
- Machines: the five GENROU of `ieee14.dyr`
  (`reference/ieee14_genrou.dyr`), without exciters or governors (Efd and
  Pm constant), with `swing: "power"`: the ANDES GENROU solves
  M ω' = τm − τe with constant τm and τe = Pe (stator without the speed),
  which is the `power` form of gtopt-dynamics.  With the `pss_e` form
  (the default) the speed differs by 1.6e-3 p.u. at 5 s because the
  frequency falls 1.8 %.
- The 11 loads: P = P0 (V/V0)^1.3 f^1.5, Q = Q0 (V/V0)^2 f^0.5
  (`frequency_form: "power"`, the ANDES form; `vlow` = 0.1 so that it
  does not switch, ANDES does not have that change).
- Bus frequency: gtopt-dynamics uses a washout of the angle with
  `tf` = 0.02 s; ANDES `BusFreq` is a `Tf` lag followed by a `Tw`
  washout; the reference uses Tf = 1 ms, Tw = 0.02 s (the 1 ms lag is
  the only model difference).
- Event: shunt g = 0.3 p.u. (30 MW at 1 p.u.) connected at bus 4 at
  1.0 s; without governors the frequency falls and the loads damp it.

Reproduce (ANDES 2.0.0, with the ANDES `ieee14.raw`):

```bash
cd reference
python run_andes_fload.py andes_fload.csv
```

`reference/andes_fload_shunt_b4.csv`: t, |V| at buses 2, 4, 9, 14,
f [p.u.] measured at buses 4 and 14, speed of GENROU 1 and 8, every
4 ms.
