English | [Español](README.es.md)

# IEEE 39-bus with stepped EDAC (UFLS)

- Network and machines: `../pf2gtopt_ieee39` (GENCLS; see its README).
- `ieee39_ufls.dyn.json`: the machines and the load model (`exp_load`,
  np = nq = 2, the `TypLod` of the DGS) of that case plus one TGOV1 per
  unit (5 % droop on rated power, no spinning reserve), the trip of G 09
  (bus 38, 830 MW) at t = 1 s and the `ufls.json` library.
- `ufls.json` (`ProtectionLibrary`): the conventional stepped scheme of
  C. Li et al., IEEE Trans. PWRS 35(2), 2020,
  doi:10.1109/TPWRS.2019.2943150, Sec. V-A, Table I.  It has four steps
  (59.5 / 59.3 / 59.1 / 58.9 Hz, 7 % of the load, 0.3 s) plus the slow
  step (2.5 % at 59.5 Hz, 10 s), at each of the 19 loads.
- `ieee39_ufls_hli.dyn.json`: the same case with all H × 0.3324.  It
  matches the initial slope of Fig. 12 of Li et al.; it is a declared
  calibration.  The figure is not reproduced here.
- `make_case.py` regenerates the `.json` files.
- Reset of the steps: the default band of the relays (0.02 Hz,
  docs/protections.md §3).  The results below were measured with the
  reset at the threshold (`--relay-reset-band 0`).

```bash
gtopt_dyn --case ../pf2gtopt_ieee39/IEEE_39.net.json \
  --dyn ieee39_ufls.dyn.json --t-end 60 --out traj.csv \
  --protection-out salida --t-event 1.0
```

Result (Athay H; `G 02` as the slack, see `../pf2gtopt_ieee39/README.md`):
1006 MW are shed (steps 1, 2 and 5 at the 19 loads).  The COI nadir is
59.24 Hz at 13.1 s and the frequency is 59.97 Hz at 60 s.  Without the
EDAC the frequency keeps falling (55.6 Hz at 60 s).  With H × 0.3324 the
nadir is 59.16 Hz at 2.56 s (1016 MW are shed: also step 3 of load 26,
9.7 MW); Li et al. give 59.16 Hz at 2.06 s (docs/protections.md §8).

## Licence of the data

The data derived from VeraGrid (<https://github.com/SanPen/VeraGrid>,
commit 85ba867f), MPL-2.0, the VeraGrid authors, stay under that
licence: [`LICENSE-MPL-2.0`](LICENSE-MPL-2.0).
