# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Model validation against recorded disturbances (playback / play-in).

The engine side is the ``playback_array`` boundary source of
gtopt-dynamics (``include/gtopt_stability/playback.hpp``): the point of
interconnection of a plant is driven with a recorded voltage magnitude
and angle (or frequency) and the plant's simulated P, Q and current come
out as ``<name>.p``, ``<name>.q``, ``<name>.i``.  This package prepares the
recordings and judges the comparison (NERC MOD-026 / MOD-027 practice,
WECC model validation guideline):

* :mod:`._comtrade` -- IEEE C37.111 (1999 / 2013, ASCII / binary) through
  the ``comtrade`` library (MIT), positive-sequence phasors by a one-cycle
  DFT, P / Q / frequency;
* :mod:`._pmu` -- archived PMU (C37.118) CSV exports through pyarrow;
* :mod:`._series` -- uniform resampling, angle unwrapping, CSV / Parquet
  through pyarrow (never hand-rolled);
* :mod:`._align` -- timing alignment (cross-correlation, event onset);
* :mod:`._metrics` -- error bands, peak / timing / steady-state errors,
  frequency nadir / RoCoF / settling (same definitions as the engine's
  ``frequency_metrics``);
* :mod:`._report` -- metrics as CSV / JSON (pyarrow / json), plots
  (matplotlib, optional);
* :mod:`.cli` -- ``gtopt_stab_playback`` (prepare, compare, frequency).
"""

__all__: list[str] = []
