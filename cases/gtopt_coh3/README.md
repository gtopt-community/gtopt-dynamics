# Three-bus case for the coherence with gtopt

A small synthetic gtopt planning case (`coh3.json`, line impedances in
ohm, two blocks) and the AC operating points gtopt wrote for it with
`ac_check_emit_operating_points` (`op/`, CSV compressed with zstd).  The
tests check that the network read from the planning case and the
operating point agree.  All data is ours.

```bash
gtopt_dyn --gtopt-case coh3.json --operating-point op --block 1,1,1 --check
```
