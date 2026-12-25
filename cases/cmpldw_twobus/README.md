# CMPLDW two-bus voltage play-in

A 100 MW demand behind a line from an ideal source, represented by the
WECC composite load model (`cmpldw_array`).  Written by
`make_cases.py`; the network is ours.

The load parameters are the numbers of the appendix (bus 90 of a
modified IEEE 300-bus case) of Q. Huang et al., *A Reference
Implementation of WECC Composite Load Model in Matlab and GridPACK*,
[arXiv:1708.00939](https://arxiv.org/abs/1708.00939) (2017), retyped
here; no file of the paper is copied.

| file | event | expected |
|---|---|---|
| `dip50.dyn.json` | source at 0.5 p.u. for 0.1 s | motor D stalls |
| `dip80.dyn.json` | source at 0.8 p.u. for 0.1 s | no stall |
| `fault.dyn.json` | fault at bus 2 for 0.08 s | Sec. V.D of the paper |

```bash
gtopt_dyn --case cmpldw_twobus.json --dyn dip50.dyn.json --t-end 5 --out out.csv
```
