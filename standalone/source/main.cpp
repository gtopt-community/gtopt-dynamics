// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      main.cpp
 * @brief     gtopt_dyn: time-domain simulation of a case + side-car
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * Process conventions, all from gtopt's own components (no copies):
 *
 * - signals: `gtopt::SignalManager` (gtopt/signal_manager.hpp), started
 *   before any thread exists.  A stop request ends the integration after
 *   the current accepted step (`SimulationOptions::stop`, polled on the
 *   integrating thread); the trajectory and the report so far are then
 *   written (atomically) and the exit status is `stopped`.  SIGPIPE is
 *   ignored: a reader that closed stdout early gives `output_failure`.
 * - exit codes: `gtopt::ExitCode` (gtopt/exit_code.hpp), one table for
 *   gtopt and gtopt_dyn.
 * - stdout carries data and the status lines; diagnostics, errors and
 *   logs go to stderr.  stdout is written without exceptions; its state
 *   is checked once at the end (`gtopt::final_exit_status`).
 * - output files: gtopt's atomic writers (a temporary renamed over the
 *   final name only when complete).
 */

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <exception>
#include <expected>
#include <filesystem>
#include <format>
#include <memory>
#include <optional>
#include <print>
#include <ranges>
#include <span>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

#include <gtopt/build_info.hpp>
#include <gtopt/enum_option.hpp>
#include <gtopt/exit_code.hpp>
#include <gtopt/planning_enums.hpp>
#include <gtopt/platform/platform.hpp>
#include <gtopt/signal_manager.hpp>
#include <gtopt/validation/report.hpp>
#include <gtopt_stability/case_files.hpp>
#include <gtopt_stability/event_horizon.hpp>
#include <gtopt_stability/frequency_metrics.hpp>
#include <gtopt_stability/gtopt_case.hpp>
#include <gtopt_stability/models/model_registry.hpp>
#include <gtopt_stability/models/protection_dae.hpp>
#include <gtopt_stability/ntsycs_metrics.hpp>
#include <gtopt_stability/run_log.hpp>
#include <gtopt_stability/run_output.hpp>
#include <gtopt_stability/schema.hpp>
#include <gtopt_stability/short_circuit.hpp>
#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/small_signal.hpp>
#include <gtopt_stability/trajectory_output.hpp>
#include <spdlog/spdlog.h>

#include "stab_git_revision.hpp"

namespace
{

namespace ec = gtopt::exit_code;

/// Write @p text to @p f without throwing (std::print throws on a failed
/// write, e.g. EPIPE after `| head`): the stream's error flag records the
/// failure and `main` turns it into `output_failure` at the end.
void stab_put(std::FILE* f, std::string_view text) noexcept
{
  if (f != nullptr && !text.empty()) {
    std::ignore = std::fwrite(text.data(), 1, text.size(), f);
  }
}

/// Where the status lines go: stdout, stderr when stdout carries data
/// (`--out -`, `--report -`), nowhere with --quiet.
struct StabStatus
{
  std::FILE* stream {stdout};

  template<typename... Args>
  void line(std::format_string<Args...> fmt, Args&&... args) const
  {
    if (stream != nullptr) {
      auto text = std::format(fmt, std::forward<Args>(args)...);
      text += '\n';
      stab_put(stream, text);
    }
  }
};

/// A diagnostic line on stderr.
template<typename... Args>
void stab_err(std::format_string<Args...> fmt, Args&&... args)
{
  auto text = std::format(fmt, std::forward<Args>(args)...);
  text += '\n';
  stab_put(stderr, text);
}

constexpr std::string_view k_stab_usage =
    "usage: gtopt_dyn --case NET.json --dyn NET.dyn.json [options]\n"
    "       gtopt_dyn --gtopt-case PLANNING.json --operating-point DIR\n"
    "                  --block s,t,b --dyn NET.dyn.json [options]\n"
    "                           (the network and the state of block\n"
    "                           s,t,b from gtopt's AC operating point)\n"
    "  --case, --dyn and --gtopt-case repeat: the files of each set are\n"
    "  merged in order by uid (gtopt's merge_by_uid, as gtopt\n"
    "  --dump-case; a conflict names both files)\n"
    "  --sc FILE                sequence data (*.sc.json, repeats) of\n"
    "                           the unbalanced faults and open poles\n"
    "                           (events with fault_type, line_fault,\n"
    "                           pole_open; docs/fallas-desbalanceadas.md)\n"
    "  --sc-loads on|off        loads in the negative sequence (on)\n"
    "  --solver bdf|trap|cheb   integrator (default bdf)\n"
    "  --t-end S                final time [s] (default 10); an event at\n"
    "                           or after it is an error\n"
    "  --dt S                   output interval [s] (default 0.01)\n"
    "  --rtol X --atol X        error tolerances (bdf, cheb)\n"
    "  --root-rearm-tol X       root re-arm band after a restart, times\n"
    "                           the root's scale (1e-7; 0 = none)\n"
    "  --continue-logic-roots 0|1  a relay pick-up or reset does not\n"
    "                           restart the integrator (0; bdf)\n"
    "  --keep-reinit-factors 0|1  keep the LU factors from one\n"
    "                           re-initialisation to the next (0)\n"
    "  --root-hold 0|1          mask a root inside the band with the side\n"
    "                           where its mode holds, also after a mode\n"
    "                           switch (1; 0 = the behaviour before)\n"
    "  --mode-hold 0|1          a mode re-read at a restart keeps its\n"
    "                           decision while inside that band (1; 0 =\n"
    "                           re-derived from the sign, as before)\n"
    "  --event-state consistent|interpolant\n"
    "                           state the mode decisions at a located root\n"
    "                           read: algebraic unknowns projected onto\n"
    "                           phi_alg = 0 (consistent) or the step's\n"
    "                           interpolant (interpolant, the default);\n"
    "                           bdf, trap\n"
    "  --roundoff-factor C      c of every roundoff floor c*eps*scale: the\n"
    "                           bdf floors (s_i = sum_j |J_ij z_j| / |J_ii|\n"
    "                           algebraic, |z_i| differential) and the\n"
    "                           non-windup release floor (0 = unset: 1e3)\n"
    "  --newton-noise-floor 0|1 bdf: Newton converged when its correction\n"
    "                           deflated by the floor is below 1e-4 *\n"
    "                           newton_tol (0; c from --roundoff-factor)\n"
    "  --algebraic-weight-floor 0|1  bdf: algebraic atol floored at\n"
    "                           c*eps*s_i (0; c from --roundoff-factor)\n"
    "  --roundoff-stats 0|1     bdf: |dz_i|/(eps*s_i) of the algebraic\n"
    "                           Newton corrections in the run stats (0)\n"
    "  --newton-condest 0|1     kappa_1 estimate (Hager-Higham) of every\n"
    "                           Newton matrix the integrator factors:\n"
    "                           min/median/max in the stats and the\n"
    "                           report (0; extra solves, same trajectory)\n"
    "  --lu-scaling NAME        none (default) | row (KLU-like row\n"
    "                           equilibration) | weights (columns by\n"
    "                           the error weights + row equilibration;\n"
    "                           deprecated, redundant with --var-scaling\n"
    "                           nominal) of every Newton matrix, powers\n"
    "                           of two\n"
    "  --newton-krylov 0|1      bdf: FGMRES as the Newton linear solver,\n"
    "                           preconditioned by the frozen LU (kept\n"
    "                           while alpha/alpha_ref is in [1/W, W]);\n"
    "                           iterations in the stats (0: direct)\n"
    "  --newton-krylov-restart N   FGMRES vectors per cycle (20)\n"
    "  --newton-krylov-max-iter N  FGMRES iterations per solve (50)\n"
    "  --newton-krylov-tol X    FGMRES relative residual (1e-8)\n"
    "  --newton-krylov-alpha-window W  refactor window [1/W, W] (4)\n"
    "  --lu-refine N            iterative refinement of every Newton solve,\n"
    "                           at most N corrections (0: off; berr and\n"
    "                           steps in the summary)\n"
    "  --lu-pivot-perturbation 0|1  gtopt-lu: perturb a tiny pivot to\n"
    "                           sqrt(eps)*s_k instead of failing (needs\n"
    "                           --lu-refine >= 1 or bdf --newton-krylov 1)\n"
    "  --lu-block-pivots 0|1    gtopt-lu, bdf/trap: 2x2 pivots on the\n"
    "                           (Vr, Vi) and (delta, omega) pairs\n"
    "  --lu-threshold-fallback 0|1  gtopt-lu: re-pivot a static-order\n"
    "                           failure (tiny pivot, growth) with\n"
    "                           threshold partial pivoting (1)\n"
    "  --lu-growth-trigger X    with the fallback on: a factor whose\n"
    "                           element growth exceeds X fails and\n"
    "                           re-pivots with threshold pivoting\n"
    "                           (1e4; 0: the gtlu default 1e8)\n"
    "  --lu-stats 0|1           Newton LU numbers (growth, perturbations,\n"
    "                           2x2 pivots, refinement, FGMRES) in the\n"
    "                           summary, log and report (on by itself\n"
    "                           with any --lu-* or --newton-krylov)\n"
    "  --lu-profile 0|1         time the LU factors and solves (ms in the\n"
    "                           summary; timing only, same trajectory)\n"
    "  --var-scaling NAME       none (default) | nominal: the integrators\n"
    "                           work in z/s with the characteristic\n"
    "                           scales s the models declare (one tol for\n"
    "                           all; Newton matrix R*J*S)\n"
    "  --var-scale KEY=S        override a scale (repeatable): KEY a full\n"
    "                           unknown name or <model>.<state>\n"
    "  --collapse-sigma-min 0|1 sigma_min(dg/dy), the Lof voltage\n"
    "                           stability index, at t = 0 and every\n"
    "                           output sample, in the stats and the\n"
    "                           report (0; a stall always gets its own)\n"
    "  --relay-reset-band 0|1   relay pickup/reset hysteresis defaults\n"
    "                           (1; 0 = reset at the threshold, as\n"
    "                           before: options.relay_reset_band)\n"
    "  --lf-tol X               load-flow target tolerance [p.u.] (1e-12)\n"
    "  --lf-tol-fallback X      accepted when the target fails, with a\n"
    "                           warning stating the mismatch (1e-10)\n"
    "  --lf-fallback-mode M     stall: per start the fallback first,\n"
    "                           then the target while Newton's mismatch\n"
    "                           keeps halving; exhaust: every start at\n"
    "                           the target first (stall)\n"
    "  --lf-stall-window N      stall: Newton iterations without any\n"
    "                           decrease that stop a start (4)\n"
    "  --lf-q-limits 0|1        enforce the units' qmin / qmax in the\n"
    "                           load flow (PV -> PQ); 0: report only (0)\n"
    "  --h S                    fixed step of trap [s] (default 0.005)\n"
    "  --degree N               initial Chebyshev degree (default 8)\n"
    "  --window S               initial Chebyshev window [s] (0.02)\n"
    "  --cheb-fixed 0|1         fixed window and degree, no error test\n"
    "  --cheb-be-steps N        damping Euler steps after events (0)\n"
    "  --cheb-be-step S         their length [s] (1e-3)\n"
    "  --h-max S                largest BDF step [s] (0.1)\n"
    "  --cheb-linear NAME       schur (decoupled, default) | coupled\n"
    "  --cheb-h-freeze X        keep H for growth in [1, X] (default 1 = "
    "off)\n"
    "  --cheb-node-major 0|1    coupled window LU in the old node order\n"
    "  --cheb-refactor-tol X    reuse the window LU while |H_f/H-1| <= X "
    "(0)\n"
    "  --consistent-output 0|1  project samples on phi_alg = 0 (1)\n"
    "  --output-projection-tol X  max |phi_alg| [p.u.] of a sample after\n"
    "                           its projection (1e-10)\n"
    "  --lu NAME                gtopt-lu (default; auto = gtopt-lu) |\n"
    "                           klu|eigen|superlu: pivoting backends run\n"
    "                           only when named, never as a fallback\n"
    "  --out FILE               trajectory (t + the signals); '-' = CSV\n"
    "                           on stdout (the status lines then go to\n"
    "                           stderr)\n";

/// `--out-format` in the usage text: what this build writes.
constexpr std::string_view k_stab_usage_out_format =
    gtopt::stab::parquet_available
    ? "  --out-format NAME        csv | parquet (zstd); default: by the name\n"
      "                           of FILE (.csv, .parquet), CSV for '-',\n"
      "                           else parquet\n"
    : "  --out-format NAME        csv, the only format of this build (it has\n"
      "                           no Arrow)\n";

constexpr std::string_view k_stab_usage_rest =
    "  --out-signals SET        all (default: every unknown) |\n"
    "                           standard (bus vm [p.u.] / va [deg],\n"
    "                           machine delta, dw, pe, qe [p.u.,\n"
    "                           machine base], controller outputs) |\n"
    "                           NAME,NAME,... (unknowns or the derived\n"
    "                           <bus>.vm, <bus>.va, <machine>.pe/.qe)\n"
    "  --column NAME            add a signal to the list (repeatable)\n"
    "  --pi-sliding 0|1         block-graph pi limits slide instead of\n"
    "                           chattering held/free (1)\n"
    "  --work-limit 0|1         end a run whose steps or switchings pile up\n"
    "                           within 0.1 s of simulated time as 'not\n"
    "                           evaluated' (1); 0: only the bound on the\n"
    "                           roots of the whole run\n"
    "  --strict-root-policy 0|1 a root without a declared hold policy is\n"
    "                           an error (default: options.\n"
    "                           strict_root_policy, false: one warning per\n"
    "                           device type; --check always refuses)\n"
    "  --ltc-load-flow 0|1      the load flow moves the LTC taps\n"
    "                           (ltc_array) until every controlled\n"
    "                           voltage is in its band; 0: the case's\n"
    "                           taps, fixed (0)\n"
    "  --long-term 0|1          simulation of minutes: bdf with steps up\n"
    "                           to 1 s between discrete events (LTC,\n"
    "                           switched shunts, OEL); --h-max wins (0)\n"
    "  --report FILE.json       run summary + AC operating point; '-' =\n"
    "                           stdout (status lines to stderr)\n"
    "  --protection-out DIR     events.csv, shed_by_stage.csv,\n"
    "                           impedance.csv (distance relays) and\n"
    "                           frequency_metrics.csv (nadir, RoCoF, QSS)\n"
    "  --t-event S              start of the frequency metrics [s] (0)\n"
    "  --rocof-window S         RoCoF window of the metrics [s] (0.5)"
    "\n"
    "  --ntsycs 0|1             NTSyCS compliance metrics after the run\n"
    "                           (default: options.ntsycs, false): voltage\n"
    "                           recovery (Art. 5-34), damping (5-38/39),\n"
    "                           rotor angle vs COI (5-43), frequency bands\n"
    "                           (3-10, 5-35); summary on the log; exit 1\n"
    "                           unless every criterion is measured and met\n"
    "  --ntsycs-out DIR         ... and ntsycs_compliance / ntsycs_summary\n"
    "                           tables in DIR (implies --ntsycs 1)\n"
    "  --ntsycs-format NAME     csv (default) | parquet (zstd; Arrow)\n"
    "  --ntsycs-line UID        line whose P gives the damping (default:\n"
    "                           the most loaded near the contingency)\n"
    "  --ntsycs-t-contingency S --ntsycs-t-clear S  instants [s] (default:\n"
    "                           the first event / the last clear_fault)\n"
    "  --progress 0|1           print 'progress T' lines while solving\n"
    "  --log-level NAME         trace|debug|info|warn|error|off (info):\n"
    "                           run statistics and build warnings on\n"
    "                           stderr (stdout keeps the result lines)\n"
    "  --small-signal 0|1       modal analysis instead of the time-domain\n"
    "                           run (0): eigenvalues, damping, "
    "participation\n"
    "  --ss-time S              linearise at t = S after integrating to it\n"
    "                           (0: the initial steady state)\n"
    "  --ss-method NAME         auto (dense up to --ss-dense-max states) |\n"
    "                           dense (LAPACK dgeevx) | arnoldi (sparse\n"
    "                           shift-invert Krylov-Schur, gtopt-lu)\n"
    "  --ss-dense-max N         auto: dense up to N states (1500)\n"
    "  --ss-shifts F,F,...      arnoldi shift frequencies [Hz]\n"
    "                           (0.1,0.2,...,2.0)\n"
    "  --ss-shift-real X        real part of the shifts [1/s] (0)\n"
    "  --ss-nev N               eigenvalues per shift (12)\n"
    "  --ss-krylov N            Krylov dimension (0: max(2 nev + 10, 30))\n"
    "  --ss-tol X               Ritz residual tolerance (1e-10)\n"
    "  --ss-fmin HZ --ss-fmax HZ  modes reported: frequency band\n"
    "  --ss-damping-max X       ... damping ratio below X\n"
    "  --ss-em-only 0|1         ... electromechanical modes only (0)\n"
    "  --ss-top N               participants listed per mode (5)\n"
    "  --ss-out DIR             modes, participation, mode_shapes files\n"
    "  --ss-format NAME         csv (default) | parquet (zstd; Arrow)\n"
    "  --check                  validate the case (no run): gtopt's JSON\n"
    "                           validation report on stdout; exit 0 when\n"
    "                           it has no errors, 1 otherwise; includes\n"
    "                           the load flow and the initialisation\n"
    "                           (rules lf.*, init.*)\n"
    "  --check=structural       the same without the load-flow stage\n"
    "  --dump-schema            print the input schema registry (JSON)\n"
    "  --dump-models[=M,...]    print the compiled block-graph models\n"
    "                           as models.json (all, or models M,...)\n"
    "  --fingerprint            print the network fingerprint (JSON) of\n"
    "                           --case NET.json, or of --gtopt-case\n"
    "                           PLANNING.json [--operating-point DIR\n"
    "                           --block s,t,b]; --rows adds the rows\n"
    "  --short-circuit          IEC 60909 short circuit and SCR (see\n"
    "                           --short-circuit --help)\n"
    "  -q, --quiet              no status lines on stdout; log level\n"
    "                           warn unless --log-level is given\n"
    "  -v, --verbose            log level debug unless --log-level\n"
    "  --signal-handling MODE   graceful (default): the 1st SIGTERM /\n"
    "                           SIGINT / SIGHUP stops after the current\n"
    "                           step and writes the outputs so far; os:\n"
    "                           the operating-system defaults (also\n"
    "                           $GTOPT_SIGNAL_HANDLING); gtopt's manager\n"
    "  --version                version of gtopt_dyn and of gtopt\n"
    "  -h, --help               this text (stdout, exit 0)\n"
    "\n"
    "exit status (gtopt's table, gtopt/exit_code.hpp):\n"
    "  0 success; 1 the run failed (load flow, initialisation,\n"
    "  integration), --check found errors, or --ntsycs did not pass\n"
    "  (outputs written); 2 usage or input error\n"
    "  (bad option, missing / unreadable / invalid file); 3 internal\n"
    "  error; 4 stopped on request (outputs written up to the stop);\n"
    "  5 stopped, outputs incomplete (2nd SIGTERM, or a stop before\n"
    "  the integration); 6 forced exit (2nd SIGINT, 3rd SIGTERM);\n"
    "  7 output failure (a file could not be written, or stdout was\n"
    "  closed early, e.g. '| head')";

void stab_put_usage(std::FILE* f) noexcept
{
  for (const auto part :
       {k_stab_usage, k_stab_usage_out_format, k_stab_usage_rest})
  {
    stab_put(f, part);
  }
}

/// A usage error: the message and a pointer to --help on stderr.
int stab_usage_error(std::string_view message)
{
  stab_err("gtopt_dyn: {}", message);
  stab_err("run 'gtopt_dyn --help' for the options");
  return ec::usage;
}

std::string stab_version_text()
{
  const auto gtopt_info = gtopt::build_info();
  return std::format("gtopt_dyn {}\ngtopt {}\n",
                     gtopt::format_version_string(GTOPT_STAB_VERSION,
                                                  gtopt::stab::k_git_revision),
                     gtopt_info.version_string());
}

/// A finite number, the whole text (locale independent).
bool stab_num(std::string_view s, double& v)
{
  const auto r = std::from_chars(s.data(), s.data() + s.size(), v);
  return r.ec == std::errc {} && r.ptr == s.data() + s.size()
      && std::isfinite(v);
}

/// The options that take a number (a bad value names the option).
constexpr auto k_stab_numeric_options = std::to_array<std::string_view>({
    "--t-event",
    "--rocof-window",
    "--progress",
    "--pi-sliding",
    "--work-limit",
    "--ltc-load-flow",
    "--strict-root-policy",
    "--long-term",
    "--cheb-h-freeze",
    "--cheb-refactor-tol",
    "--consistent-output",
    "--output-projection-tol",
    "--cheb-node-major",
    "--t-end",
    "--dt",
    "--lf-tol",
    "--lf-tol-fallback",
    "--lf-stall-window",
    "--lf-q-limits",
    "--rtol",
    "--atol",
    "--root-rearm-tol",
    "--root-hold",
    "--continue-logic-roots",
    "--keep-reinit-factors",
    "--mode-hold",
    "--newton-noise-floor",
    "--algebraic-weight-floor",
    "--roundoff-factor",
    "--roundoff-stats",
    "--newton-condest",
    "--newton-krylov",
    "--newton-krylov-restart",
    "--newton-krylov-max-iter",
    "--newton-krylov-tol",
    "--newton-krylov-alpha-window",
    "--lu-refine",
    "--lu-pivot-perturbation",
    "--lu-block-pivots",
    "--lu-threshold-fallback",
    "--lu-growth-trigger",
    "--lu-stats",
    "--lu-profile",
    "--collapse-sigma-min",
    "--relay-reset-band",
    "--h",
    "--degree",
    "--window",
    "--cheb-fixed",
    "--cheb-be-steps",
    "--cheb-be-step",
    "--h-max",
    "--ntsycs",
    "--ntsycs-line",
    "--ntsycs-t-contingency",
    "--ntsycs-t-clear",
    "--small-signal",
    "--ss-time",
    "--ss-dense-max",
    "--ss-shift-real",
    "--ss-nev",
    "--ss-krylov",
    "--ss-tol",
    "--ss-fmin",
    "--ss-fmax",
    "--ss-damping-max",
    "--ss-em-only",
    "--ss-top",
});

/// The numeric options of the small-signal analysis; false: not one.
bool stab_small_signal_number(std::string_view a,
                              double x,
                              gtopt::stab::SmallSignalOptions& o)
{
  if (a == "--ss-dense-max") {
    o.dense_max_states = static_cast<int>(x);
  } else if (a == "--ss-shift-real") {
    o.shift_real = x;
  } else if (a == "--ss-nev") {
    o.modes_per_shift = static_cast<int>(x);
  } else if (a == "--ss-krylov") {
    o.krylov_dim = static_cast<int>(x);
  } else if (a == "--ss-tol") {
    o.tol = x;
  } else if (a == "--ss-fmin") {
    o.f_min_hz = x;
  } else if (a == "--ss-fmax") {
    o.f_max_hz = x;
  } else if (a == "--ss-damping-max") {
    o.damping_max = x;
  } else if (a == "--ss-em-only") {
    o.electromechanical_only = x != 0.0;
  } else if (a == "--ss-top") {
    o.top_participants = static_cast<int>(x);
  } else {
    return false;
  }
  return true;
}

int stab_main(const std::vector<std::string>& args)
{
  using namespace gtopt::stab;
  auto& control = gtopt::ProcessControl::instance();
  std::vector<std::filesystem::path> net_paths;  // merged by uid
  std::vector<std::string> gtopt_case_paths;
  std::string op_dir;
  std::string block_text;
  std::vector<std::filesystem::path> dyn_paths;  // merged by uid
  std::vector<std::string> sc_paths;  // sequence data (unbalanced faults)
  std::string out_path;
  std::string report_path;
  std::string prot_dir;
  gtopt::stab::FrequencyMetricsOptions fm_opts;
  bool progress = false;
  bool check_only = false;
  bool quiet = false;
  CheckOptions check_opts;
  std::optional<std::string> log_level;
  std::string default_log_level {"info"};
  std::vector<std::string> columns;
  std::optional<TrajectoryFormat> out_format;  ///< --out-format
  SignalSelection out_signals;
  SimulationOptions opts;
  bool long_term = false;  ///< --long-term: set_long_term after the loop
  bool h_max_given = false;
  BuildOptions build_opts;
  bool small_signal_mode = false;
  double ss_time = 0.0;
  SmallSignalOptions ss_opts;
  std::string ss_out;
  bool ss_parquet = false;
  std::optional<bool> ntsycs_on;
  std::optional<bool> relay_reset_band;
  std::string ntsycs_dir;
  TrajectoryFormat ntsycs_format {TrajectoryFormat::csv};
  std::optional<Uid> ntsycs_line;
  std::optional<double> ntsycs_t_c;
  std::optional<double> ntsycs_t_clr;
  // --fingerprint: the network hash of a case (gtopt_case.hpp)
  {
    const std::vector<std::string_view> rest(args.begin(), args.end());
    if (auto fp = fingerprint_command(rest)) {
      stab_put(stdout, fp->json);
      return fp->exit_code;
    }
    if (auto sc = short_circuit_command(rest)) {
      std::print("{}", sc->out);
      std::print(stderr, "{}", sc->err);
      return sc->exit_code;
    }
  }
  if (args.empty()) {
    stab_put_usage(stderr);
    stab_put(stderr, "\n");
    return ec::usage;
  }
  for (std::size_t i = 0; i < args.size(); ++i) {
    const std::string_view a = args[i];
    if (a == "-h" || a == "--help") {
      stab_put_usage(stdout);
      stab_put(stdout, "\n");
      return ec::success;
    }
    if (a == "--version") {
      stab_put(stdout, stab_version_text());
      return ec::success;
    }
    if (a == "--dump-schema") {
      stab_put(stdout, dump_schema_json());
      return ec::success;
    }
    if (a == "--dump-models" || a.starts_with("--dump-models=")) {
      // the compiled block graphs as models.json (the bundled library's
      // source); "--dump-models=sexs,esst4b" selects models
      std::vector<std::string_view> names;
      if (const auto eq = a.find('='); eq != std::string_view::npos) {
        for (const auto part : std::views::split(a.substr(eq + 1), ',')) {
          names.emplace_back(part.begin(), part.end());
        }
      }
      const auto json = dump_models_json(names);
      if (!json) {
        stab_err("gtopt_dyn: --dump-models: {}", json.error());
        return ec::usage;
      }
      stab_put(stdout, *json);
      return ec::success;
    }
    if (a == "--check" || a == "--check=structural") {
      check_only = true;
      check_opts.load_flow = a == "--check";
      continue;
    }
    if (a == "-q" || a == "--quiet") {
      quiet = true;
      default_log_level = "warn";
      continue;
    }
    if (a == "-v" || a == "--verbose") {
      default_log_level = "debug";
      continue;
    }
    if (!a.starts_with('-') || a == "-") {
      return stab_usage_error(std::format("unexpected argument '{}'", a));
    }
    if (i + 1 >= args.size()) {
      return stab_usage_error(std::format("missing value for {}", a));
    }
    const std::string_view v = args[++i];
    double x = 0.0;
    const bool num = stab_num(v, x);
    if (!num && std::ranges::contains(k_stab_numeric_options, a)) {
      return stab_usage_error(
          std::format("{}: '{}' is not a finite number", a, v));
    }
    if (a == "--log-level") {
      log_level = std::string {v};
    } else if (a == "--signal-handling") {
      // consumed by gtopt::SignalManager::early_init; validated here
      if (!gtopt::enum_from_name<gtopt::SignalHandling>(v)) {
        return stab_usage_error(
            std::format("--signal-handling '{}': expected graceful or os", v));
      }
    } else if (a == "--case") {
      net_paths.emplace_back(v);
    } else if (a == "--gtopt-case") {
      gtopt_case_paths.emplace_back(v);
    } else if (a == "--operating-point") {
      op_dir = v;
    } else if (a == "--block") {
      block_text = v;
    } else if (a == "--dyn") {
      dyn_paths.emplace_back(v);
    } else if (a == "--sc") {
      sc_paths.emplace_back(v);
    } else if (a == "--sc-loads") {
      if (v != "on" && v != "off") {
        return stab_usage_error(
            std::format("--sc-loads '{}': expected on or off", v));
      }
      build_opts.unbalanced.loads_in_negative_sequence = v == "on";
    } else if (a == "--out") {
      out_path = v;
    } else if (a == "--report") {
      report_path = v;
    } else if (a == "--protection-out") {
      prot_dir = v;
    } else if (a == "--t-event") {
      fm_opts.t_event = x;
    } else if (a == "--rocof-window") {
      fm_opts.rocof_window = x;
    } else if (num && a == "--ntsycs") {
      ntsycs_on = x != 0.0;
    } else if (a == "--ntsycs-out") {
      ntsycs_dir = v;
    } else if (a == "--ntsycs-format") {
      const auto f = parse_trajectory_format(v);
      if (!f) {
        std::println(
            stderr, "--ntsycs-format '{}': expected csv or parquet", v);
        return 2;
      }
      ntsycs_format = *f;
    } else if (num && a == "--ntsycs-line") {
      ntsycs_line = static_cast<Uid>(x);
    } else if (num && a == "--ntsycs-t-contingency") {
      ntsycs_t_c = x;
    } else if (num && a == "--ntsycs-t-clear") {
      ntsycs_t_clr = x;
    } else if (a == "--progress") {
      progress = x != 0.0;
    } else if (a == "--column") {
      columns.emplace_back(v);
    } else if (a == "--out-format") {
      const auto f = parse_trajectory_format(v);
      if (!f) {
        return stab_usage_error(
            std::format("--out-format '{}': expected csv or parquet", v));
      }
      out_format = f;
    } else if (a == "--out-signals") {
      auto sel = parse_signal_selection(v);
      if (!sel) {
        return stab_usage_error(sel.error());
      }
      out_signals = std::move(*sel);
    } else if (a == "--pi-sliding") {
      build_opts.pi_sliding = x != 0.0;
    } else if (a == "--work-limit") {
      opts.work.on = x != 0.0;
    } else if (a == "--strict-root-policy") {
      build_opts.strict_root_policy = x != 0.0;
    } else if (a == "--ltc-load-flow") {
      build_opts.ltc_load_flow = x != 0.0;
    } else if (a == "--long-term") {
      long_term = x != 0.0;
    } else if (a == "--event-state") {
      const auto e = parse_event_state(v);
      if (!e) {
        return stab_usage_error(std::format(
            "--event-state '{}': expected consistent or interpolant", v));
      }
      opts.dae.event_state = *e;
    } else if (a == "--solver") {
      opts.solver = v;
    } else if (a == "--lu") {
      opts.dae.linear_solver = v;
    } else if (a == "--cheb-linear") {
      opts.dae.cheb_linear = v;
    } else if (a == "--cheb-h-freeze") {
      opts.dae.cheb_h_freeze = x;
    } else if (a == "--cheb-refactor-tol") {
      opts.dae.cheb_refactor_tol = x;
    } else if (a == "--consistent-output") {
      opts.consistent_output = x != 0.0;
    } else if (a == "--output-projection-tol") {
      opts.output_projection_tol = x;
    } else if (num && a == "--lu-threshold-fallback") {
      opts.dae.lu_threshold_fallback = x != 0.0;
    } else if (num && a == "--lu-growth-trigger") {
      opts.dae.lu_growth_trigger = x;
    } else if (a == "--cheb-node-major") {
      opts.dae.cheb_coupled_node_major = x != 0.0;
    } else if (a == "--t-end") {
      opts.t_end = x;
      check_opts.t_end = x;
    } else if (a == "--dt") {
      opts.output_dt = x;
    } else if (a == "--lf-tol") {
      build_opts.load_flow.tolerance = x;
    } else if (a == "--lf-tol-fallback") {
      build_opts.load_flow.fallback_tolerance = x;
    } else if (a == "--lf-fallback-mode") {
      const auto mode = parse_lf_fallback_mode(v);
      if (!mode) {
        return stab_usage_error(std::format(
            "--lf-fallback-mode '{}': expected stall or exhaust", v));
      }
      build_opts.load_flow.fallback_mode = *mode;
    } else if (a == "--lf-stall-window") {
      build_opts.load_flow.stall_window = static_cast<int>(x);
    } else if (a == "--lf-q-limits") {
      build_opts.load_flow.q_limits = x != 0.0;
    } else if (a == "--rtol") {
      opts.dae.rtol = x;
    } else if (a == "--atol") {
      opts.dae.atol = x;
    } else if (a == "--root-rearm-tol") {
      opts.dae.root_rearm_tol = x;
    } else if (a == "--root-hold") {
      opts.dae.root_hold = x != 0.0;
    } else if (a == "--continue-logic-roots") {
      opts.dae.continue_logic_roots = x != 0.0;
    } else if (a == "--keep-reinit-factors") {
      opts.dae.reinit.keep_factors = x != 0.0;
    } else if (a == "--mode-hold") {
      opts.dae.mode_hold = x != 0.0;
    } else if (a == "--newton-noise-floor") {
      opts.dae.newton_noise_floor = x != 0.0;
    } else if (a == "--algebraic-weight-floor") {
      opts.dae.algebraic_weight_floor = x != 0.0;
    } else if (a == "--roundoff-factor") {
      opts.dae.roundoff_factor = x;
    } else if (a == "--roundoff-stats") {
      opts.dae.roundoff_stats = x != 0.0;
    } else if (a == "--lu-scaling") {
      const auto sc = parse_lu_scaling(v);
      if (!sc) {
        return stab_usage_error(
            std::format("--lu-scaling '{}': expected none, row or weights", v));
      }
      opts.dae.lu_scaling = *sc;
    } else if (a == "--var-scaling") {
      const auto vs = parse_var_scaling(v);
      if (!vs) {
        return stab_usage_error(
            std::format("--var-scaling '{}': expected none or nominal", v));
      }
      opts.dae.var_scaling = *vs;
    } else if (a == "--var-scale") {
      const auto eq = v.rfind('=');
      double sv = 0.0;
      if (eq == std::string_view::npos || eq == 0
          || !stab_num(v.substr(eq + 1), sv) || !(sv > 0.0))
      {
        return stab_usage_error(std::format(
            "--var-scale '{}': expected KEY=S with S > 0 (KEY a full "
            "unknown name or <model>.<state>)",
            v));
      }
      opts.dae.var_scale_overrides.push_back(
          {.key = std::string {v.substr(0, eq)}, .scale = sv});
    } else if (a == "--collapse-sigma-min") {
      opts.sigma_min_trajectory = x != 0.0;
    } else if (a == "--newton-condest") {
      opts.dae.newton_condest = x != 0.0;
    } else if (a == "--newton-krylov") {
      opts.dae.newton_krylov = x != 0.0;
    } else if (a == "--newton-krylov-restart") {
      if (x < 1.0) {
        return stab_usage_error("--newton-krylov-restart: expected N >= 1");
      }
      opts.dae.newton_krylov_restart = static_cast<int>(x);
    } else if (a == "--newton-krylov-max-iter") {
      if (x < 1.0) {
        return stab_usage_error("--newton-krylov-max-iter: expected N >= 1");
      }
      opts.dae.newton_krylov_max_iter = static_cast<int>(x);
    } else if (a == "--newton-krylov-tol") {
      if (!(x > 0.0)) {
        return stab_usage_error("--newton-krylov-tol: expected X > 0");
      }
      opts.dae.newton_krylov_tol = x;
    } else if (a == "--newton-krylov-alpha-window") {
      if (!(x >= 1.67)) {
        return stab_usage_error(
            "--newton-krylov-alpha-window: expected W >= 1.67 (IDA's window)");
      }
      opts.dae.newton_krylov_alpha_window = x;
    } else if (a == "--lu-refine") {
      if (x < 0.0 || x != std::floor(x)) {
        return stab_usage_error("--lu-refine: expected an integer N >= 0");
      }
      opts.dae.lu_refine = static_cast<int>(x);
    } else if (a == "--lu-pivot-perturbation") {
      opts.dae.lu_pivot_perturbation = x != 0.0;
    } else if (a == "--lu-block-pivots") {
      opts.dae.lu_block_pivots = x != 0.0;
    } else if (a == "--lu-stats") {
      opts.dae.lu_stats = x != 0.0;
    } else if (a == "--lu-profile") {
      opts.dae.lu_profile = x != 0.0;
    } else if (a == "--relay-reset-band") {
      relay_reset_band = x != 0.0;
    } else if (a == "--h") {
      opts.dae.h_fixed = x;
    } else if (a == "--degree") {
      opts.dae.cheb_degree = static_cast<int>(x);
    } else if (a == "--window") {
      opts.dae.cheb_window = x;
    } else if (a == "--cheb-fixed") {
      opts.dae.cheb_fixed = x != 0.0;
    } else if (a == "--cheb-be-steps") {
      opts.dae.cheb_post_event_be_steps = static_cast<int>(x);
    } else if (a == "--cheb-be-step") {
      opts.dae.cheb_be_step = x;
    } else if (a == "--h-max") {
      opts.dae.h_max = x;
      h_max_given = true;
    } else if (num && a == "--small-signal") {
      small_signal_mode = x != 0.0;
    } else if (num && a == "--ss-time") {
      ss_time = x;
    } else if (a == "--ss-method") {
      const auto m = parse_eigen_method(v);
      if (!m) {
        std::println(
            stderr, "--ss-method '{}': expected auto, dense or arnoldi", v);
        return 2;
      }
      ss_opts.method = *m;
    } else if (num && stab_small_signal_number(a, x, ss_opts)) {
      continue;  // taken
    } else if (a == "--ss-shifts") {
      ss_opts.shift_hz.clear();
      for (const auto part : std::views::split(v, ',')) {
        double f = 0.0;
        if (!stab_num(std::string_view {part.begin(), part.end()}, f)) {
          std::println(stderr, "--ss-shifts '{}': expected F,F,... [Hz]", v);
          return 2;
        }
        ss_opts.shift_hz.push_back(f);
      }
    } else if (a == "--ss-out") {
      ss_out = v;
    } else if (a == "--ss-format") {
      const auto f = parse_trajectory_format(v);
      if (!f) {
        std::println(stderr, "--ss-format '{}': expected csv or parquet", v);
        return 2;
      }
      ss_parquet = *f == TrajectoryFormat::parquet;
    } else {
      return stab_usage_error(std::format("unknown option {}", a));
    }
  }
  if (long_term) {
    // an explicit --h-max wins over the long-term step limit
    set_long_term(opts, h_max_given ? opts.dae.h_max : k_long_term_h_max);
  }
  if (opts.dae.lu_pivot_perturbation && opts.dae.lu_refine < 1
      && !(opts.dae.newton_krylov && opts.solver == "bdf"))
  {
    return stab_usage_error(
        "--lu-pivot-perturbation 1 needs --lu-refine N >= 1 (or "
        "--newton-krylov 1 with --solver bdf): the perturbed factors alone "
        "solve a perturbed matrix");
  }
  if (net_paths.empty() == gtopt_case_paths.empty() || dyn_paths.empty()) {
    return stab_usage_error(
        "needs --dyn and exactly one of --case / --gtopt-case");
  }
  const bool out_stdout = out_path == "-";
  const bool report_stdout = report_path == "-";
  if (out_stdout && report_stdout) {
    return stab_usage_error("--out - and --report - both want stdout");
  }
  const auto trajectory_format =
      resolve_trajectory_format(out_path, out_format);
  if (!trajectory_format) {
    return stab_usage_error(trajectory_format.error());
  }
  if (const auto problem = trajectory_format_problem(ntsycs_format)) {
    return stab_usage_error(
        std::format("--ntsycs-format parquet: {}", *problem));
  }
  if (const auto problem = trajectory_format_problem(
          ss_parquet ? TrajectoryFormat::parquet : TrajectoryFormat::csv))
  {
    return stab_usage_error(std::format("--ss-format parquet: {}", *problem));
  }
  StabStatus status;
  if (quiet) {
    status.stream = nullptr;
  } else if (out_stdout || report_stdout) {
    status.stream = stderr;  // stdout carries the data
  }
  if (auto lg = setup_stderr_logger(log_level.value_or(default_log_level)); !lg)
  {
    return stab_usage_error(std::format("--log-level: {}", lg.error()));
  }
  // a stop requested before the integration: nothing to write
  const auto stopped_before = [&control](std::string_view where)
  {
    stab_err("gtopt_dyn: stopped by {} {}; no outputs written",
             control.stop_source(),
             where);
    return ec::stopped_incomplete;
  };
  using clock = std::chrono::steady_clock;
  const auto secs = [](clock::time_point a, clock::time_point b)
  { return std::chrono::duration<double>(b - a).count(); };
  const auto t_load = clock::now();
  std::expected<NetworkCase, std::string> net;
  std::vector<ZipLoad> gtopt_zip_loads;  // the planning's Demand.zip
  if (!net_paths.empty()) {
    net = load_network_files(net_paths);
  } else {
    // a gtopt planning + its AC operating point: the same system gtopt
    // solved (gtopt_case.hpp)
    const auto key = parse_op_key(block_text);
    if (op_dir.empty() || !key) {
      return stab_usage_error(
          "--gtopt-case needs --operating-point DIR and --block s,t,b");
    }
    auto gc = load_gtopt_case(gtopt_case_paths, op_dir, *key);
    if (!gc) {
      net = std::unexpected(gc.error());
    } else {
      for (const auto& a : gc->approximations) {
        status.line("approximation: {}", a);
      }
      status.line("network sha256:{}", gc->network_sha256);
      gtopt_zip_loads = std::move(gc->zip_loads);
      net = std::move(gc->network);
    }
  }
  auto dyn = load_dynamic_files(dyn_paths);
  if (dyn && !gtopt_zip_loads.empty()) {
    const auto n = merge_zip_loads(*dyn, gtopt_zip_loads);
    status.line(
        "zip loads from the planning: {} of {} (the dyn.json's "
        "own records win)",
        n,
        gtopt_zip_loads.size());
  }
  if (dyn && relay_reset_band) {
    dyn->options.relay_reset_band = relay_reset_band;  // the CLI wins
  }
  if (!sc_paths.empty()) {
    auto sc = load_short_circuit_files(sc_paths);
    if (!sc) {
      stab_err("gtopt_dyn: --sc: {}", sc.error());
      return ec::input_error;
    }
    build_opts.unbalanced.sequence_data =
        std::make_shared<const ShortCircuitData>(std::move(*sc));
  }
  const auto t_build = clock::now();
  if (check_only) {
    // the build's verdict, as gtopt's validation report (data: stdout)
    const auto r = check_case(net, dyn, check_opts, build_opts);
    auto text = gtopt::validation_result_to_json(r);
    text += '\n';
    stab_put(stdout, text);
    return r.ok() ? ec::success : ec::non_optimal;
  }
  if (!net || !dyn) {
    stab_err("gtopt_dyn: {}", !net ? net.error() : dyn.error());
    return ec::input_error;
  }
  if (!small_signal_mode) {
    // (--small-signal linearises at --ss-time: later events do not count)
    if (auto r = check_event_horizon(dyn->event_array, opts.t_end); !r) {
      stab_err("gtopt_dyn: {}", r.error());
      return ec::input_error;
    }
  }
  if (control.stop_requested()) {
    return stopped_before("while loading the case");
  }
  // NTSyCS metrics: the side-car's options, then the CLI
  auto nts = ntsycs_options(dyn->options);
  if (!nts) {
    stab_err("gtopt_dyn: {}", nts.error());
    return ec::input_error;
  }
  if (ntsycs_on) {
    nts->enabled = *ntsycs_on;
  }
  if (!ntsycs_dir.empty()) {
    nts->enabled = true;
  }
  if (ntsycs_line) {
    nts->damping_line = ntsycs_line;
  }
  if (ntsycs_t_c) {
    nts->t_contingency = ntsycs_t_c;
  }
  if (ntsycs_t_clr) {
    nts->t_clear = ntsycs_t_clr;
  }
  auto sim = Simulation::build(*net, *dyn, build_opts);
  if (!sim) {
    stab_err("gtopt_dyn: build: {}", sim.error());
    return ec::non_optimal;
  }
  const auto t_built = clock::now();
  log_build_warnings((*sim)->warnings());
  status.line("unknowns {}  init residual {:.2e}",
              (*sim)->problem().size(),
              (*sim)->init_residual());
  if (std::ranges::all_of(net->bus_array,
                          [](const StabBus& b) { return b.vm && b.va_deg; }))
  {
    // the operating point's V re-solved: how much the load flow moved it
    status.line("operating point: max |dV| {:.3e} p.u. after the load flow",
                (*sim)->load_flow().dv_operating_point);
  }
  if (control.stop_requested()) {
    return stopped_before("while building the simulation");
  }
  if (small_signal_mode) {
    ss_opts.linear_solver = opts.dae.linear_solver;
    ss_opts.var_scaling = opts.dae.var_scaling;
    const auto t_ss = clock::now();
    auto ss = small_signal_at(**sim, ss_time, opts, ss_opts);
    if (!ss) {
      std::println(stderr, "small-signal: {}", ss.error());
      return 1;
    }
    const auto sel = select_modes(*ss, ss_opts);
    log_small_signal(*ss, sel, ss_opts.top_participants);
    std::println(
        "small-signal {}: {} states, {} modes, {} selected, {:.3f} s "
        "(linearise {:.3f}, eigen {:.3f})",
        eigen_method_name(ss->method),
        ss->states.size(),
        ss->modes.size(),
        sel.size(),
        secs(t_ss, clock::now()),
        ss->linearize_s,
        ss->eigen_s);
    for (const auto i : sel) {
      const auto& m = ss->modes[i];
      const auto top = top_participants(m, 1);
      std::string_view kind = m.electromechanical ? " EM" : "";
      if (m.reference) {
        kind = " reference";
      }
      std::println(
          "mode {} {:.6f} {:+.6f}j f {:.4f} Hz zeta {:.4f}{} top {}",
          i + 1,
          m.lambda.real(),
          m.lambda.imag(),
          m.freq_hz,
          m.damping,
          kind,
          top.empty() ? std::string {"-"} : ss->states[top.front().first].name);
    }
    if (!ss_out.empty()) {
      if (auto r = write_small_signal(*ss, sel, ss_out, ss_parquet); !r) {
        std::println(stderr, "small-signal output: {}", r.error());
        return 1;
      }
    }
    return 0;
  }
  // apparent impedance of the distance / power-swing elements
  // (impedance.csv), sampled at the output step
  std::optional<ImpedanceProbe> probe;
  if (!prot_dir.empty()) {
    probe.emplace((*sim)->problem(), opts.output_dt);
    if (!probe->empty()) {
      opts.on_step = [&probe, prev = std::move(opts.on_step)](
                         double t, std::span<const double> z)
      {
        probe->sample(t, z);
        if (prev) {
          prev(t, z);
        }
      };
    }
  }
  // The stop request is polled after every accepted step, on the
  // integrating thread (the flag `opts.stop` points to is written and
  // read there only).  Progress: at most ~200 lines per run, flushed for
  // a reader on a pipe.
  bool stop_now = false;
  double t_last = 0.0;
  opts.stop = &stop_now;
  opts.on_progress =
      [&, step = opts.t_end / 200.0, next = 0.0](double t) mutable
  {
    t_last = t;
    if (progress && t >= next) {
      status.line("progress {:.6g}", t);
      if (status.stream != nullptr) {
        std::ignore = std::fflush(status.stream);
      }
      next = t + step;
    }
    if (control.stop_requested()) {
      stop_now = true;
    }
  };
  // --out: the selected signals (--out-signals, --column; none: every
  // unknown) are written while the run goes on, or kept for stdout.  The
  // file takes its name after the run; a failed run leaves none.  Every
  // unknown stays in memory only for the metrics that need them.
  Trajectory traj;
  Trajectory chosen;
  std::optional<SignalRecorder> recorder;
  std::optional<TrajectoryWriter> writer;
  clock::duration out_time {};
  if (!out_path.empty()) {
    std::vector<std::string> names;
    if (out_signals.kind == SignalSelection::Kind::standard) {
      names = standard_signals(**sim);
    } else {
      names = std::move(out_signals.names);
    }
    names.insert(names.end(), columns.begin(), columns.end());
    auto r = SignalRecorder::make(**sim, names);
    if (!r) {
      stab_err("gtopt_dyn: --out-signals: {}", r.error());
      return ec::input_error;
    }
    recorder.emplace(std::move(*r));
    if (out_stdout) {
      chosen.names = recorder->names();
    } else {
      const double samples = std::ceil(opts.t_end / opts.output_dt) + 1.0;
      auto w = samples >= 1.0 && samples < 1e9
          ? TrajectoryWriter::open(out_path,
                                   recorder->names(),
                                   *trajectory_format,
                                   static_cast<std::size_t>(samples))
          : TrajectoryWriter::open(
                out_path, recorder->names(), *trajectory_format);
      if (!w) {
        stab_err("gtopt_dyn: trajectory: {}", w.error());
        return ec::output_failure;
      }
      writer.emplace(std::move(*w));
    }
    opts.on_sample = [&](double t, std::span<const double> z)
    {
      const auto t0 = clock::now();
      const auto row = recorder->row(t, z);
      if (writer) {
        writer->append(t, row);
      } else {
        chosen.t.push_back(t);
        chosen.z.push_back(row);
      }
      out_time += clock::now() - t0;
    };
  }
  opts.keep_trajectory = !prot_dir.empty() || nts->enabled;
  auto rep = (*sim)->run(opts, traj);
  if (!rep) {
    // name the unknown of an LU column ("... at column N ...")
    std::string where;
    const std::string_view msg = rep.error();
    constexpr std::string_view k_col = "at column ";
    if (const auto at = msg.find(k_col); at != std::string_view::npos) {
      int col = -1;
      const auto* first = msg.data() + at + k_col.size();
      (void)std::from_chars(first, msg.data() + msg.size(), col);
      const auto lu = (*sim)->problem().lu_of_var();
      const auto& vars = (*sim)->problem().vars();
      for (std::size_t i = 0; i < lu.size() && i < vars.size(); ++i) {
        if (lu[i] == col) {
          where =
              std::format(" [LU column {} is unknown '{}']", col, vars[i].name);
        }
      }
    }
    stab_err("gtopt_dyn: run: {}{}", rep.error(), where);
    if (const auto& sg = (*sim)->sigma_min_trajectory(); !sg.empty()) {
      const auto lo = std::ranges::min_element(sg, {}, &SigmaSample::sigma_min);
      stab_err(
          "gtopt_dyn: sigma_min(dg/dy) up to the failure: {} samples, min "
          "{:.3e} p.u. at t = {:.6f} s, last {:.3e} p.u. at t = {:.6f} s",
          sg.size(),
          lo->sigma_min,
          lo->t,
          sg.back().sigma_min,
          sg.back().t);
    }
    return ec::non_optimal;
  }
  const bool stopped = rep->stopped_early;
  if (stopped) {
    stab_err("gtopt_dyn: stopped by {} at t = {:.6g} s of {:.6g} s",
             control.stop_source(),
             t_last,
             opts.t_end);
    if (control.fast_stop_requested()) {
      stab_err("gtopt_dyn: fast stop: no outputs written");
      return ec::stopped_incomplete;
    }
  }
  // a stopped run's outputs are complete up to the stop; a failed write
  // then leaves them incomplete
  const int write_failed =
      stopped ? ec::stopped_incomplete : ec::output_failure;
  const auto& s = rep->stats;
  status.line(
      "{}: {:.3f} s wall, steps {} (rejected {}/{}), Newton {}, jac {}, "
      "LU {} ({}), roots {}, events {}",
      opts.solver,
      rep->wall_seconds,
      s.steps,
      s.rejected_error,
      s.rejected_newton,
      s.newton_iters,
      s.jac_evals,
      s.factorizations,
      rep->linear_backend,
      s.roots,
      rep->scheduled_events);
  for (const auto& [tag, sk] : {std::pair {"all", &s.roundoff_all},
                                std::pair {"last", &s.roundoff_last}})
  {
    if (sk->count > 0) {
      // |dz_i| / (eps * s_i), quantiles to the decade (upper bin edge)
      status.line(
          "roundoff {}: n {}, zero {}, median {:.1e}, p99 {:.1e}, max {:.2e}",
          tag,
          sk->count,
          sk->zeros,
          sk->quantile(0.5),
          sk->quantile(0.99),
          sk->max);
    }
  }
  if (const auto& c = s.condition; c.count > 0 || c.failures > 0) {
    status.line(
        "newton kappa_1 ({}): min {:.2e}, median {:.2e}, max {:.2e} at t = "
        "{:.6f} s ({}), estimates {} (failed {}), solves {}",
        c.matrix,
        c.min,
        c.median(),
        c.max,
        c.t_max,
        c.event_max,
        c.count,
        c.failures,
        c.solves);
  }
  if (s.krylov_solves > 0) {
    status.line(
        "newton krylov (fgmres): solves {}, iterations {} (mean {:.2f}, "
        "max {}), unconverged {}, max residual {:.2e}",
        s.krylov_solves,
        s.krylov_iters,
        static_cast<double>(s.krylov_iters)
            / static_cast<double>(s.krylov_solves),
        s.krylov_max_iters,
        s.krylov_unconverged,
        s.krylov_max_residual);
  }
  if (const auto& l = s.lu; l.shown) {
    status.line(
        "newton lu: factors {}, growth max {:.3g} (last {:.3g}), "
        "perturbed pivots {} in {} factors, 2x2 pivots {}",
        l.factors,
        l.growth_max,
        l.growth_last,
        l.perturbations,
        l.perturbed_factors,
        l.block_pivots);
  }
  if (const auto& l = s.lu; l.shown && l.refined_solves > 0) {
    status.line(
        "newton lu refinement: solves {}, steps {} (max {}), berr "
        "max {:.2e} (before {:.2e})",
        l.refined_solves,
        l.refine_steps,
        l.refine_steps_max,
        l.berr_max,
        l.berr_initial_max);
  }
  if (!rep->sigma_min.empty()) {
    const auto& sg = rep->sigma_min;
    const auto lo = std::ranges::min_element(sg, {}, &SigmaSample::sigma_min);
    const auto& vars = (*sim)->problem().vars();
    status.line(
        "sigma_min(dg/dy): {} samples, first {:.3e}, min {:.3e} p.u. at t "
        "= {:.6f} s ('{}'), last {:.3e}",
        sg.size(),
        sg.front().sigma_min,
        lo->sigma_min,
        lo->t,
        lo->var < vars.size() ? vars[lo->var].name : std::string {},
        sg.back().sigma_min);
  }
  status.line("output projection: Newton {}, LU {}",
              rep->output.newton_iters,
              rep->output.factorizations);
  log_run_stats(
      RunLogContext {
          .solver = opts.solver,
          .t_end = opts.t_end,
          .unknowns = static_cast<std::size_t>((*sim)->problem().size()),
          .jacobian_nnz =
              static_cast<std::size_t>((*sim)->problem().pattern().nnz()),
      },
      *rep);
  // workspace size: the numeric part one worker owns (oracle env)
  status.line(
      "sizes: unknowns {}, jacobian nnz {}, LU nnz(L+U) {}, "
      "Newton system {}",
      (*sim)->problem().size(),
      (*sim)->problem().pattern().nnz(),
      s.lu_nnz,
      s.system_size);
  const auto t_out = clock::now();
  if (!prot_dir.empty()) {
    if (auto r = write_protection_outputs(prot_dir,
                                          **sim,
                                          traj,
                                          net->options.fbase(),
                                          fm_opts,
                                          probe ? &*probe : nullptr);
        !r)
    {
      stab_err("gtopt_dyn: protection outputs: {}", r.error());
      return write_failed;
    }
  }
  // (without --ntsycs there is nothing to judge)
  auto ntsycs_verdict = Verdict::pass;
  std::string ntsycs_result;
  if (nts->enabled) {
    auto nr = evaluate_ntsycs(**sim, *net, *dyn, traj, *nts);
    if (!nr) {
      stab_err("gtopt_dyn: ntsycs: {}", nr.error());
      return ec::non_optimal;
    }
    log_ntsycs(*nr);
    ntsycs_verdict = nr->verdict();
    ntsycs_result = std::format(
        "ntsycs verdict {}: {} rows, {} failed, {} not evaluated",
        verdict_name(ntsycs_verdict),
        nr->rows.size(),
        std::ranges::count(nr->rows, Verdict::fail, &NtsycsRow::verdict),
        std::ranges::count(
            nr->rows, Verdict::not_evaluated, &NtsycsRow::verdict));
    status.line("{}", ntsycs_result);
    if (!ntsycs_dir.empty()) {
      if (auto r = write_ntsycs(*nr, ntsycs_dir, ntsycs_format); !r) {
        stab_err("gtopt_dyn: ntsycs output: {}", r.error());
        return write_failed;
      }
    }
  }
  if (!out_path.empty()) {
    if (out_stdout) {
      auto text = chosen.csv_text();
      if (!text) {
        stab_err("gtopt_dyn: trajectory: {}", text.error());
        return write_failed;
      }
      stab_put(stdout, *text);
    } else if (auto r = writer->commit(); !r) {
      stab_err("gtopt_dyn: trajectory: {}", r.error());
      return write_failed;
    }
    status.line("trajectory: {} ({})",
                out_path,
                trajectory_format_name(*trajectory_format));
  }
  const gtopt::stab::RunPhases phases {
      .load_s = secs(t_load, t_build),
      .build_s = secs(t_build, t_built),
      // the samples written during the run count as writing
      .integrate_s =
          rep->wall_seconds - std::chrono::duration<double>(out_time).count(),
      .write_s = secs(t_out, clock::now())
          + std::chrono::duration<double>(out_time).count(),
  };
  status.line(
      "phases [s]: load {:.6f}, build+init {:.6f}, integrate {:.6f}, "
      "write {:.6f}",
      phases.load_s,
      phases.build_s,
      phases.integrate_s,
      phases.write_s);
  if (!report_path.empty()) {
    auto out = make_run_output(*net, **sim, opts, *rep);
    out.phases = phases;
    if (stopped) {
      out.t_stopped = t_last;
    }
    if (report_stdout) {
      stab_put(stdout, run_output_json(out));
    } else if (auto r = write_run_output(report_path, out); !r) {
      stab_err("gtopt_dyn: report: {}", r.error());
      return write_failed;
    }
  }
  if (stopped) {
    return ec::stopped;
  }
  if (ntsycs_verdict != Verdict::pass) {
    stab_err("gtopt_dyn: {}", ntsycs_result);
    return ec::non_optimal;
  }
  return ec::success;
}

}  // namespace

int main(int argc, char** argv)
{
  const std::vector<std::string> args(
      std::from_range, std::views::counted(argv, argc) | std::views::drop(1));
  // Logs on stderr from the start (the signal dispatcher logs through
  // spdlog's default logger); --log-level re-configures it later.
  std::ignore = gtopt::stab::setup_stderr_logger("info");
  // gtopt's signal manager FIRST, before any thread exists: it blocks the
  // handled signals (every later thread inherits the mask), ignores
  // SIGPIPE and starts the one dispatcher thread.  `--signal-handling os`
  // (or $GTOPT_SIGNAL_HANDLING=os) keeps the operating-system defaults.
  std::ignore = gtopt::SignalManager::early_init(args);
  int rc = ec::internal_error;
  try {
    rc = stab_main(args);
  } catch (const std::exception& e) {
    stab_put(stderr, "gtopt_dyn: internal error: ");
    stab_put(stderr, e.what());
    stab_put(stderr, "\n");
  } catch (...) {
    stab_put(stderr, "gtopt_dyn: internal error: unknown exception\n");
  }
  // Join the dispatcher, then give the signals back to the operating
  // system for the teardown (SIGPIPE stays ignored: the final flush
  // reports EPIPE as a failed stream).
  gtopt::SignalManager::shutdown();
  std::ignore = gtopt::SignalManager::restore_defaults();
  const bool output_ok = std::fflush(stdout) == 0 && std::ferror(stdout) == 0;
  if constexpr (gtopt::platform::is_windows) {
    // ExitProcess ends the other threads before the DLLs' destructors
    // run: stop spdlog's workers while they still run (as gtopt does).
    spdlog::shutdown();
  }
  return gtopt::final_exit_status(rc, output_ok);
}
