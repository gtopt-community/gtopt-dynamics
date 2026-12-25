#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""CLI behaviour of the gtopt_dyn binary (ctest ``gtopt_dyn.cli``).

Usage: test_stab_cli.py GTOPT_STAB CASES_DIR [unittest options]

Exit codes are gtopt's table (gtopt/exit_code.hpp): 0 success,
1 run failure, 2 usage / input error, 3 internal error, 4 stopped,
5 stopped with incomplete outputs, 6 forced exit, 7 output failure.
Stdlib only.  The signal cases (SIGTERM, SIGPIPE) run on POSIX only.
"""

from __future__ import annotations

import csv
import json
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

# pylint: disable=missing-function-docstring  # test names say it

STAB: Path = Path()
CASES: Path = Path()

SUCCESS = 0
RUN_FAILURE = 1
USAGE = 2
STOPPED = 4
OUTPUT_FAILURE = 7


def run(*args: str, cwd: Path | None = None) -> subprocess.CompletedProcess[str]:
    """Run gtopt_dyn with ``args`` in ``cwd``; stdout / stderr as text."""
    return subprocess.run(
        [str(STAB), *args],
        capture_output=True,
        text=True,
        encoding="utf-8",
        stdin=subprocess.DEVNULL,
        check=False,
        cwd=cwd,
    )


class StabCli(unittest.TestCase):  # pylint: disable=too-many-public-methods
    """Exit codes, stdout / stderr, --version, signals."""

    tmp: Path
    case: Path
    dyn: Path

    def setUp(self) -> None:
        """A copy of the Kundur case under a non-ASCII path with a space."""
        # paths with a space and a non-ASCII character, under $TMPDIR
        self._tmp = tempfile.TemporaryDirectory(  # pylint: disable=consider-using-with
            prefix="stab cli ñ "
        )
        self.tmp = Path(self._tmp.name)
        src = CASES / "kundur_k2a"
        case_dir = self.tmp / "caso ñandú"
        case_dir.mkdir()
        self.case = case_dir / "k2a.json"
        self.dyn = case_dir / "k2a.dyn.json"
        shutil.copyfile(src / "k2a.json", self.case)
        # the short runs below end before the case's fault (1 s): without it
        dyn = json.loads((src / "k2a.dyn.json").read_text(encoding="utf-8"))
        self.events = dyn.pop("event_array")
        self.dyn.write_text(json.dumps(dyn), encoding="utf-8")

    def tearDown(self) -> None:
        """Remove the scratch directory."""
        self._tmp.cleanup()

    def stab(self, *args: str) -> subprocess.CompletedProcess[str]:
        """gtopt_dyn in the scratch directory (a stray output stays there)."""
        return run(*args, cwd=self.tmp)

    def case_args(self) -> list[str]:
        """--case / --dyn of the copied case."""
        return ["--case", str(self.case), "--dyn", str(self.dyn)]

    # ---- usage ---------------------------------------------------------

    def test_help_on_stdout_rc0(self) -> None:
        for flag in ("--help", "-h"):
            r = self.stab(flag)
            self.assertEqual(r.returncode, SUCCESS, r.stderr)
            self.assertIn("usage: gtopt_dyn", r.stdout)
            self.assertIn("exit status", r.stdout)
            self.assertEqual(r.stderr, "")

    def test_version(self) -> None:
        r = self.stab("--version")
        self.assertEqual(r.returncode, SUCCESS, r.stderr)
        lines = r.stdout.splitlines()
        self.assertEqual(len(lines), 2, r.stdout)
        self.assertTrue(lines[0].startswith("gtopt_dyn "), lines[0])
        self.assertTrue(lines[1].startswith("gtopt "), lines[1])
        self.assertEqual(r.stderr, "")

    def test_no_arguments_usage_on_stderr_rc2(self) -> None:
        r = self.stab()
        self.assertEqual(r.returncode, USAGE)
        self.assertEqual(r.stdout, "")
        self.assertIn("usage: gtopt_dyn", r.stderr)

    def test_unknown_option_rc2(self) -> None:
        r = self.stab("--no-such-option", "1", *self.case_args())
        self.assertEqual(r.returncode, USAGE)
        self.assertEqual(r.stdout, "")
        self.assertIn("unknown option --no-such-option", r.stderr)
        self.assertIn("--help", r.stderr)

    def test_missing_value_rc2(self) -> None:
        r = self.stab(*self.case_args(), "--t-end")
        self.assertEqual(r.returncode, USAGE)
        self.assertIn("missing value for --t-end", r.stderr)

    def test_bad_numbers_rc2(self) -> None:
        for value in ("abc", "1.5x", "inf", "nan", "1,5"):
            r = self.stab(*self.case_args(), "--t-end", value)
            self.assertEqual(r.returncode, USAGE, value)
            self.assertEqual(r.stdout, "")
            self.assertIn("--t-end", r.stderr)
            self.assertIn("not a finite number", r.stderr)

    def test_needs_case_and_dyn_rc2(self) -> None:
        r = self.stab("--case", str(self.case))
        self.assertEqual(r.returncode, USAGE)
        self.assertEqual(r.stdout, "")

    def test_bad_signal_handling_rc2(self) -> None:
        r = self.stab("--signal-handling", "maybe", *self.case_args())
        self.assertEqual(r.returncode, USAGE)
        self.assertIn("--signal-handling", r.stderr)

    def test_both_outputs_on_stdout_rc2(self) -> None:
        r = self.stab(*self.case_args(), "--out", "-", "--report", "-")
        self.assertEqual(r.returncode, USAGE)

    def test_parquet_on_stdout_rc2(self) -> None:
        r = self.stab(*self.case_args(), "--out", "-", "--out-format", "parquet")
        self.assertEqual(r.returncode, USAGE)

    # ---- input errors --------------------------------------------------

    def test_missing_input_rc2_no_outputs(self) -> None:
        report = self.tmp / "r.json"
        r = self.stab(
            "--case",
            str(self.tmp / "missing.json"),
            "--dyn",
            str(self.dyn),
            "--report",
            str(report),
        )
        self.assertEqual(r.returncode, USAGE, r.stderr)
        self.assertEqual(r.stdout, "")
        self.assertIn("missing.json", r.stderr)
        self.assertFalse(report.exists())

    def test_invalid_input_rc2(self) -> None:
        bad = self.tmp / "bad.json"
        bad.write_text("{ not json", encoding="utf-8")
        r = self.stab("--case", str(bad), "--dyn", str(self.dyn))
        self.assertEqual(r.returncode, USAGE, r.stderr)
        self.assertNotEqual(r.stderr, "")

    def test_unwritable_output_rc7(self) -> None:
        # the report's parent is a regular file: the write must fail
        blocker = self.tmp / "file"
        blocker.write_text("x", encoding="utf-8")
        r = self.stab(
            *self.case_args(), "--t-end", "0.1", "--report", str(blocker / "r.json")
        )
        self.assertEqual(r.returncode, OUTPUT_FAILURE, r.stderr)
        self.assertIn("report", r.stderr)

    def test_event_after_the_end_rc2(self) -> None:
        dyn = json.loads(self.dyn.read_text(encoding="utf-8"))
        dyn["event_array"] = self.events
        self.dyn.write_text(json.dumps(dyn), encoding="utf-8")
        out = self.tmp / "traj.csv"
        r = self.stab(*self.case_args(), "--t-end", "0.5", "--out", str(out))
        self.assertEqual(r.returncode, USAGE, r.stderr)
        self.assertIn("t_end = 0.5 s", r.stderr)
        self.assertIn(self.events[0]["name"], r.stderr)
        self.assertFalse(out.exists())
        # --check says it too, for the horizon it is given
        r = self.stab(*self.case_args(), "--check=structural", "--t-end", "0.5")
        self.assertEqual(r.returncode, 1, r.stderr)
        self.assertIn("event.horizon", r.stdout)
        r = self.stab(*self.case_args(), "--check=structural")
        self.assertEqual(r.returncode, SUCCESS, r.stdout)
        # small-signal at t = 0: the events do not count
        r = self.stab(*self.case_args(), "--t-end", "0.5", "--small-signal", "1")
        self.assertEqual(r.returncode, SUCCESS, r.stderr)

    # ---- a run ---------------------------------------------------------

    def test_run_outputs_atomic_and_complete(self) -> None:
        out_dir = self.tmp / "salida ñ"
        out_dir.mkdir()
        out = out_dir / "traj.csv"
        rep = out_dir / "run report.json"
        r = self.stab(
            *self.case_args(), "--t-end", "1", "--out", str(out), "--report", str(rep)
        )
        self.assertEqual(r.returncode, SUCCESS, r.stderr)
        self.assertIn("phases [s]", r.stdout)
        # only the final files, no temporaries left behind
        self.assertEqual(
            sorted(p.name for p in out_dir.iterdir()), sorted([out.name, rep.name])
        )
        doc = json.loads(rep.read_text(encoding="utf-8"))
        self.assertIsNone(doc.get("t_stopped"))
        last = out.read_text(encoding="utf-8").splitlines()[-1]
        self.assertAlmostEqual(float(last.split(",")[0]), 1.0, places=9)

    def test_trajectory_format_by_name(self) -> None:
        # the usage text names .parquet only when the build has Arrow
        arrow = ".parquet" in self.stab("--help").stdout
        run = (*self.case_args(), "--t-end", "0.1", "--out-signals", "standard")
        for name, option, parquet in (
            ("a.csv", None, False),
            ("b", None, arrow),
            ("c", "csv", False),
            ("d.parquet", "csv", False),
            ("e.parquet", None, True),
            ("f.csv", "parquet", True),
        ):
            with self.subTest(name=name, option=option):
                out = self.tmp / name
                named = () if option is None else ("--out-format", option)
                r = self.stab(*run, "--out", str(out), *named)
                if parquet and not arrow:
                    self.assertEqual(r.returncode, USAGE, r.stderr)
                    self.assertIn("requires Arrow", r.stderr)
                    self.assertFalse(out.exists())
                    continue
                self.assertEqual(r.returncode, SUCCESS, r.stderr)
                self.assertEqual(out.read_bytes()[:4] == b"PAR1", parquet)
                self.assertIn(f"({'parquet' if parquet else 'csv'})", r.stdout)

    def test_ntsycs_verdict_in_exit_code(self) -> None:
        def ntsycs(name: str, **options: object) -> tuple[int, str, set[str]]:
            dyn = json.loads(self.dyn.read_text(encoding="utf-8"))
            dyn["event_array"] = self.events
            dyn.setdefault("options", {}).update(options)
            path = self.tmp / f"{name}.dyn.json"
            path.write_text(json.dumps(dyn), encoding="utf-8")
            out = self.tmp / name
            r = self.stab(
                "--case",
                str(self.case),
                "--dyn",
                str(path),
                "--t-end",
                "25",
                "--ntsycs-line",
                "5",
                "--ntsycs-out",
                str(out),
            )
            with (out / "ntsycs_compliance.csv").open(encoding="utf-8") as fh:
                verdicts = {row["verdict"] for row in csv.DictReader(fh)}
            return r.returncode, r.stderr, verdicts

        rc, err, verdicts = ntsycs("ok")
        self.assertEqual((rc, verdicts), (SUCCESS, {"pass"}), err)
        # a limit no fault can meet: the outputs are written, the exit is 1
        rc, err, verdicts = ntsycs("bad", ntsycs_angle_max_deg=1.0)
        self.assertEqual(rc, RUN_FAILURE, err)
        self.assertIn("fail", verdicts)
        self.assertIn("ntsycs verdict fail", err)
        # no swing above this: no damping measured, so not a pass
        self.events = []
        rc, err, verdicts = ntsycs("quiet")
        self.assertEqual(rc, RUN_FAILURE, err)
        self.assertEqual(verdicts, {"pass", "not_evaluated"})
        self.assertIn("ntsycs verdict not_evaluated", err)

    def test_trajectory_on_stdout(self) -> None:
        r = self.stab(
            *self.case_args(),
            "--t-end",
            "0.2",
            "--out",
            "-",
            "--out-signals",
            "standard",
        )
        self.assertEqual(r.returncode, SUCCESS, r.stderr)
        self.assertTrue(r.stdout.startswith("t,"), r.stdout[:80])
        # the status lines moved to stderr
        self.assertNotIn("phases [s]", r.stdout)
        self.assertIn("phases [s]", r.stderr)

    def test_report_on_stdout(self) -> None:
        r = self.stab(*self.case_args(), "--t-end", "0.2", "--report", "-")
        self.assertEqual(r.returncode, SUCCESS, r.stderr)
        doc = json.loads(r.stdout)
        self.assertEqual(doc["t_end"], 0.2)

    def test_lu_stabilization_options_in_report(self) -> None:
        r = self.stab(
            *self.case_args(),
            "--t-end",
            "0.2",
            "--lu-refine",
            "2",
            "--lu-pivot-perturbation",
            "1",
            "--lu-block-pivots",
            "1",
            "--report",
            "-",
        )
        self.assertEqual(r.returncode, SUCCESS, r.stderr)
        lin = json.loads(r.stdout)["newton_linear"]
        self.assertGreater(lin["factors"], 0)
        self.assertGreater(lin["lu_refined_solves"], 0)
        self.assertGreaterEqual(lin["lu_berr_max"], 0.0)
        self.assertEqual(lin["krylov_solves"], 0)
        self.assertIn("newton lu refinement", r.stderr)
        # FGMRES corrects the step itself: no refined step solve
        r = self.stab(
            *self.case_args(),
            "--t-end",
            "0.2",
            "--lu-refine",
            "2",
            "--newton-krylov",
            "1",
            "--report",
            "-",
        )
        self.assertEqual(r.returncode, SUCCESS, r.stderr)
        lin = json.loads(r.stdout)["newton_linear"]
        self.assertGreater(lin["krylov_solves"], 0)
        self.assertGreaterEqual(lin["krylov_iters"], lin["krylov_solves"])
        self.assertEqual(lin["lu_refined_solves"], 0)
        self.assertIn("newton krylov (fgmres)", r.stderr)

    def test_lu_stats_off_by_default(self) -> None:
        r = self.stab(*self.case_args(), "--t-end", "0.2", "--report", "-")
        self.assertEqual(r.returncode, SUCCESS, r.stderr)
        self.assertIsNone(json.loads(r.stdout).get("newton_linear"))
        self.assertNotIn("newton lu", r.stderr)
        r = self.stab(
            *self.case_args(), "--t-end", "0.2", "--lu-stats", "1", "--report", "-"
        )
        self.assertEqual(r.returncode, SUCCESS, r.stderr)
        lin = json.loads(r.stdout)["newton_linear"]
        self.assertGreater(lin["factors"], 0)
        self.assertGreater(lin["lu_growth_max"], 0.0)
        self.assertEqual(lin["lu_refined_solves"], 0)
        self.assertIn("newton lu:", r.stderr)
        self.assertNotIn("newton lu refinement", r.stderr)

    def test_lu_pivot_perturbation_needs_refinement_rc2(self) -> None:
        r = self.stab(*self.case_args(), "--lu-pivot-perturbation", "1")
        self.assertEqual(r.returncode, USAGE)
        self.assertIn("--lu-refine", r.stderr)
        # trap does not run FGMRES: the Krylov option does not count
        r = self.stab(
            *self.case_args(),
            "--solver",
            "trap",
            "--newton-krylov",
            "1",
            "--lu-pivot-perturbation",
            "1",
        )
        self.assertEqual(r.returncode, USAGE)

    def test_lu_refine_rejects_non_integers_rc2(self) -> None:
        for value in ("-1", "1.5"):
            r = self.stab(*self.case_args(), "--lu-refine", value)
            self.assertEqual(r.returncode, USAGE, value)

    def test_quiet(self) -> None:
        r = self.stab(*self.case_args(), "--t-end", "0.2", "--quiet")
        self.assertEqual(r.returncode, SUCCESS, r.stderr)
        self.assertEqual(r.stdout, "")

    # ---- signals (POSIX) -----------------------------------------------

    @unittest.skipUnless(os.name == "posix", "POSIX signals")
    def test_sigterm_graceful_stop_writes_partial_outputs(self) -> None:
        out = self.tmp / "traj.csv"
        rep = self.tmp / "report.json"
        t_end = 1.0e5  # far longer than the test: only the stop ends it
        with subprocess.Popen(
            [
                str(STAB),
                *self.case_args(),
                "--t-end",
                str(t_end),
                "--progress",
                "1",
                "--out",
                str(out),
                "--report",
                str(rep),
            ],
            cwd=self.tmp,
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            encoding="utf-8",
        ) as proc:
            assert proc.stdout is not None
            # integrating once the first progress line is out
            for line in proc.stdout:
                if line.startswith("progress"):
                    break
            proc.send_signal(signal.SIGTERM)
            stdout, stderr = proc.communicate()
        self.assertEqual(proc.returncode, STOPPED, stderr + stdout)
        self.assertIn("stopped by SIGTERM", stderr)
        doc = json.loads(rep.read_text(encoding="utf-8"))
        t_stopped = doc["t_stopped"]
        self.assertGreater(t_stopped, 0.0)
        self.assertLess(t_stopped, t_end)
        rows = out.read_text(encoding="utf-8").splitlines()
        self.assertTrue(rows[0].startswith("t"))
        t_last = float(rows[-1].split(",")[0])
        self.assertLessEqual(t_last, t_stopped + 1e-9)
        self.assertEqual(
            sorted(p.name for p in self.tmp.iterdir() if p.is_file()),
            sorted([out.name, rep.name]),
        )

    @unittest.skipUnless(os.name == "posix", "POSIX signals")
    def test_signal_handling_os_keeps_default_kill(self) -> None:
        with subprocess.Popen(
            [
                str(STAB),
                "--signal-handling",
                "os",
                *self.case_args(),
                "--t-end",
                "1e5",
                "--progress",
                "1",
            ],
            cwd=self.tmp,
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
        ) as proc:
            assert proc.stdout is not None
            for line in proc.stdout:
                if line.startswith("progress"):
                    break
            proc.send_signal(signal.SIGTERM)
            proc.communicate()
        self.assertEqual(proc.returncode, -signal.SIGTERM)

    @unittest.skipUnless(os.name == "posix", "POSIX SIGPIPE")
    def test_stdout_closed_early_is_output_failure(self) -> None:
        # `gtopt_dyn ... --progress 1 | head -1`: no kill by SIGPIPE,
        # the run completes and reports the lost stdout as exit 7
        with subprocess.Popen(
            [str(STAB), *self.case_args(), "--t-end", "5", "--progress", "1"],
            cwd=self.tmp,
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        ) as proc:
            assert proc.stdout is not None and proc.stderr is not None
            first = proc.stdout.readline()
            proc.stdout.close()
            stderr = proc.stderr.read()
            proc.wait()
        self.assertTrue(first.startswith("unknowns"), first)
        self.assertEqual(proc.returncode, OUTPUT_FAILURE, stderr)
        self.assertNotIn("internal error", stderr)


def main() -> int:
    """Run the tests against argv[1] (binary) and argv[2] (cases)."""
    global STAB, CASES  # pylint: disable=global-statement
    if len(sys.argv) < 3:
        print(__doc__, file=sys.stderr)
        return 2
    STAB = Path(sys.argv[1]).resolve()
    CASES = Path(sys.argv[2]).resolve()
    prog = unittest.main(argv=[sys.argv[0], *sys.argv[3:]], exit=False)
    return 0 if prog.result.wasSuccessful() else 1


if __name__ == "__main__":
    sys.exit(main())
