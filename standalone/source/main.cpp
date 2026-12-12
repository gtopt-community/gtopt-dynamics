// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      main.cpp
 * @brief     gtopt_stab: time-domain simulation of a case + side-car
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cstdio>
#include <exception>
#include <expected>
#include <filesystem>
#include <format>
#include <print>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <gtopt/validation/report.hpp>
#include <gtopt_stability/case_files.hpp>
#include <gtopt_stability/frequency_metrics.hpp>
#include <gtopt_stability/gtopt_case.hpp>
#include <gtopt_stability/run_log.hpp>
#include <gtopt_stability/run_output.hpp>
#include <gtopt_stability/schema.hpp>
#include <gtopt_stability/simulation.hpp>
#include <gtopt_stability/trajectory_output.hpp>
namespace
{

void stab_usage()
{
  std::println(
      "usage: gtopt_stab --case NET.json --dyn NET.dyn.json [options]\n"
      "       gtopt_stab --gtopt-case PLANNING.json --operating-point DIR\n"
      "                  --block s,t,b --dyn NET.dyn.json [options]\n"
      "                           (the network and the state of block\n"
      "                           s,t,b from gtopt's AC operating point)\n"
      "  --case, --dyn and --gtopt-case repeat: the files of each set are\n"
      "  merged in order by uid (gtopt's merge_by_uid, as gtopt\n"
      "  --dump-case; a conflict names both files)\n"
      "  --solver bdf|trap|cheb   integrator (default bdf)\n"
      "  --t-end S                final time [s] (default 10)\n"
      "  --dt S                   output interval [s] (default 0.01)\n"
      "  --rtol X --atol X        error tolerances (bdf, cheb)\n"
      "  --root-rearm-tol X       root re-arm band after a restart, times\n"
      "                           the root's scale (1e-7; 0 = none)\n"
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
      "  --lu NAME                builtin (default; auto = builtin) |\n"
      "                           klu|eigen|superlu: pivoting backends run\n"
      "                           only when named, never as a fallback\n"
      "  --out FILE               trajectory (t + the signals)\n"
      "  --out-format NAME        csv (default) | parquet (zstd)\n"
      "  --out-signals SET        all (default: every unknown) |\n"
      "                           standard (bus vm [p.u.] / va [deg],\n"
      "                           machine delta, dw, pe, qe [p.u.,\n"
      "                           machine base], controller outputs) |\n"
      "                           NAME,NAME,... (unknowns or the derived\n"
      "                           <bus>.vm, <bus>.va, <machine>.pe/.qe)\n"
      "  --column NAME            add a signal to the list (repeatable)\n"
      "  --pi-sliding 0|1         block-graph pi limits slide instead of\n"
      "                           chattering held/free (0)\n"
      "  --report FILE.json       run summary + AC operating point\n"
      "  --protection-out DIR     events.csv, shed_by_stage.csv and\n"
      "                           frequency_metrics.csv (nadir, RoCoF, QSS)\n"
      "  --t-event S              start of the frequency metrics [s] (0)\n"
      "  --rocof-window S         RoCoF window of the metrics [s] (0.5)"
      "\n"
      "  --progress 0|1           print 'progress T' lines while solving\n"
      "  --log-level NAME         trace|debug|info|warn|error|off (info):\n"
      "                           run statistics and build warnings on\n"
      "                           stderr (stdout keeps the result lines)\n"
      "  --check                  validate the case (no run): gtopt's JSON\n"
      "                           validation report on stdout; exit 0 when\n"
      "                           it has no errors, 1 otherwise; includes\n"
      "                           the load flow and the initialisation\n"
      "                           (rules lf.*, init.*)\n"
      "  --check=structural       the same without the load-flow stage\n"
      "  --dump-schema            print the input schema registry (JSON)\n"
      "  --fingerprint            print the network fingerprint (JSON) of\n"
      "                           --case NET.json, or of --gtopt-case\n"
      "                           PLANNING.json [--operating-point DIR\n"
      "                           --block s,t,b]; --rows adds the rows");
}

bool stab_num(std::string_view s, double& v)
{
  const auto r = std::from_chars(s.data(), s.data() + s.size(), v);
  return r.ec == std::errc {} && r.ptr == s.data() + s.size();
}

int stab_main(int argc, char** argv)
{
  using namespace gtopt::stab;
  const std::span<char*> args(argv, static_cast<std::size_t>(argc));
  std::vector<std::filesystem::path> net_paths;  // merged by uid
  std::vector<std::string> gtopt_case_paths;
  std::string op_dir;
  std::string block_text;
  std::vector<std::filesystem::path> dyn_paths;  // merged by uid
  std::string out_path;
  std::string report_path;
  std::string prot_dir;
  gtopt::stab::FrequencyMetricsOptions fm_opts;
  bool progress = false;
  bool check_only = false;
  CheckOptions check_opts;
  std::string log_level {"info"};
  std::vector<std::string> columns;
  TrajectoryFormat out_format {TrajectoryFormat::csv};
  SignalSelection out_signals;
  SimulationOptions opts;
  BuildOptions build_opts;
  // --fingerprint: the network hash of a case (gtopt_case.hpp)
  {
    std::vector<std::string_view> rest;
    for (std::size_t i = 1; i < args.size(); ++i) {
      rest.emplace_back(args[i]);
    }
    if (auto fp = fingerprint_command(rest)) {
      std::print("{}", fp->json);
      return fp->exit_code;
    }
  }
  for (std::size_t i = 1; i < args.size(); ++i) {
    const std::string_view a = args[i];
    if (a == "-h" || a == "--help") {
      stab_usage();
      return 0;
    }
    if (a == "--dump-schema") {
      std::print("{}", dump_schema_json());
      return 0;
    }
    if (a == "--check" || a == "--check=structural") {
      check_only = true;
      check_opts.load_flow = a == "--check";
      continue;
    }
    if (i + 1 >= args.size()) {
      std::println(stderr, "missing value for {}", a);
      return 2;
    }
    const std::string_view v = args[++i];
    double x = 0.0;
    const bool num = stab_num(v, x);
    if (a == "--log-level") {
      log_level = v;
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
    } else if (a == "--out") {
      out_path = v;
    } else if (a == "--report") {
      report_path = v;
    } else if (a == "--protection-out") {
      prot_dir = v;
    } else if (num && a == "--t-event") {
      fm_opts.t_event = x;
    } else if (num && a == "--rocof-window") {
      fm_opts.rocof_window = x;
    } else if (num && a == "--progress") {
      progress = x != 0.0;
    } else if (a == "--column") {
      columns.emplace_back(v);
    } else if (a == "--out-format") {
      const auto f = parse_trajectory_format(v);
      if (!f) {
        std::println(stderr, "--out-format '{}': expected csv or parquet", v);
        return 2;
      }
      out_format = *f;
    } else if (a == "--out-signals") {
      auto sel = parse_signal_selection(v);
      if (!sel) {
        std::println(stderr, "{}", sel.error());
        return 2;
      }
      out_signals = std::move(*sel);
    } else if (num && a == "--pi-sliding") {
      build_opts.pi_sliding = x != 0.0;
    } else if (a == "--solver") {
      opts.solver = v;
    } else if (a == "--lu") {
      opts.dae.linear_solver = v;
    } else if (a == "--cheb-linear") {
      opts.dae.cheb_linear = v;
    } else if (num && a == "--cheb-h-freeze") {
      opts.dae.cheb_h_freeze = x;
    } else if (num && a == "--cheb-refactor-tol") {
      opts.dae.cheb_refactor_tol = x;
    } else if (num && a == "--consistent-output") {
      opts.consistent_output = x != 0.0;
    } else if (num && a == "--cheb-node-major") {
      opts.dae.cheb_coupled_node_major = x != 0.0;
    } else if (num && a == "--t-end") {
      opts.t_end = x;
    } else if (num && a == "--dt") {
      opts.output_dt = x;
    } else if (num && a == "--lf-tol") {
      build_opts.load_flow.tolerance = x;
    } else if (num && a == "--lf-tol-fallback") {
      build_opts.load_flow.fallback_tolerance = x;
    } else if (a == "--lf-fallback-mode") {
      const auto mode = parse_lf_fallback_mode(v);
      if (!mode) {
        std::println(
            stderr, "--lf-fallback-mode '{}': expected stall or exhaust", v);
        return 2;
      }
      build_opts.load_flow.fallback_mode = *mode;
    } else if (num && a == "--lf-stall-window") {
      build_opts.load_flow.stall_window = static_cast<int>(x);
    } else if (num && a == "--lf-q-limits") {
      build_opts.load_flow.q_limits = x != 0.0;
    } else if (num && a == "--rtol") {
      opts.dae.rtol = x;
    } else if (num && a == "--atol") {
      opts.dae.atol = x;
    } else if (num && a == "--root-rearm-tol") {
      opts.dae.root_rearm_tol = x;
    } else if (num && a == "--h") {
      opts.dae.h_fixed = x;
    } else if (num && a == "--degree") {
      opts.dae.cheb_degree = static_cast<int>(x);
    } else if (num && a == "--window") {
      opts.dae.cheb_window = x;
    } else if (num && a == "--cheb-fixed") {
      opts.dae.cheb_fixed = x != 0.0;
    } else if (num && a == "--cheb-be-steps") {
      opts.dae.cheb_post_event_be_steps = static_cast<int>(x);
    } else if (num && a == "--cheb-be-step") {
      opts.dae.cheb_be_step = x;
    } else if (num && a == "--h-max") {
      opts.dae.h_max = x;
    } else {
      std::println(stderr, "bad option {} {}", a, v);
      stab_usage();
      return 2;
    }
  }
  if (net_paths.empty() == gtopt_case_paths.empty() || dyn_paths.empty()) {
    stab_usage();
    return 2;
  }
  if (auto lg = setup_stderr_logger(log_level); !lg) {
    std::println(stderr, "--log-level: {}", lg.error());
    return 2;
  }
  using clock = std::chrono::steady_clock;
  const auto secs = [](clock::time_point a, clock::time_point b)
  { return std::chrono::duration<double>(b - a).count(); };
  const auto t_load = clock::now();
  std::expected<NetworkCase, std::string> net;
  if (!net_paths.empty()) {
    net = load_network_files(net_paths);
  } else {
    // a gtopt planning + its AC operating point: the same system gtopt
    // solved (gtopt_case.hpp)
    const auto key = parse_op_key(block_text);
    if (op_dir.empty() || !key) {
      std::println(stderr,
                   "--gtopt-case needs --operating-point DIR and --block "
                   "s,t,b");
      return 2;
    }
    auto gc = load_gtopt_case(gtopt_case_paths, op_dir, *key);
    if (!gc) {
      net = std::unexpected(gc.error());
    } else {
      for (const auto& a : gc->approximations) {
        std::println("approximation: {}", a);
      }
      std::println("network sha256:{}", gc->network_sha256);
      net = std::move(gc->network);
    }
  }
  auto dyn = load_dynamic_files(dyn_paths);
  const auto t_build = clock::now();
  if (check_only) {
    // the build's verdict, as gtopt's validation report
    const auto r = check_case(net, dyn, check_opts, build_opts);
    std::println("{}", gtopt::validation_result_to_json(r));
    return r.ok() ? 0 : 1;
  }
  if (!net || !dyn) {
    std::println(stderr, "{}", !net ? net.error() : dyn.error());
    return 1;
  }
  auto sim = Simulation::build(*net, *dyn, build_opts);
  if (!sim) {
    std::println(stderr, "build: {}", sim.error());
    return 1;
  }
  const auto t_built = clock::now();
  log_build_warnings((*sim)->warnings());
  std::println("unknowns {}  init residual {:.2e}",
               (*sim)->problem().size(),
               (*sim)->init_residual());
  if (std::ranges::all_of(net->bus_array,
                          [](const StabBus& b) { return b.vm && b.va_deg; }))
  {
    // the operating point's V re-solved: how much the load flow moved it
    std::println("operating point: max |dV| {:.3e} p.u. after the load flow",
                 (*sim)->load_flow().dv_operating_point);
  }
  if (progress) {
    // at most ~200 lines per run, flushed for a reader on a pipe
    const double step = opts.t_end / 200.0;
    opts.on_progress = [step, next = 0.0](double t) mutable
    {
      if (t >= next) {
        std::println("progress {:.6g}", t);
        (void)std::fflush(stdout);
        next = t + step;
      }
    };
  }
  Trajectory traj;
  auto rep = (*sim)->run(opts, traj);
  if (!rep) {
    std::println(stderr, "run: {}", rep.error());
    return 1;
  }
  const auto& s = rep->stats;
  std::println(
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
  std::println("output projection: Newton {}, LU {}",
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
  std::println(
      "sizes: unknowns {}, jacobian nnz {}, LU nnz(L+U) {}, "
      "Newton system {}",
      (*sim)->problem().size(),
      (*sim)->problem().pattern().nnz(),
      s.lu_nnz,
      s.system_size);
  const auto t_out = clock::now();
  if (!prot_dir.empty()) {
    if (auto r = write_protection_outputs(
            prot_dir, **sim, traj, net->options.fbase(), fm_opts);
        !r)
    {
      std::println(stderr, "protection outputs: {}", r.error());
      return 1;
    }
  }
  if (!out_path.empty()) {
    // the selected signals (--out-signals, --column); all: as run
    std::vector<std::string> names;
    if (out_signals.kind == SignalSelection::Kind::standard) {
      names = standard_signals(**sim);
    } else {
      names = std::move(out_signals.names);
    }
    names.insert(names.end(), columns.begin(), columns.end());
    std::expected<Trajectory, std::string> selected;
    if (!names.empty()) {
      selected = select_signals(**sim, traj, names);
      if (!selected) {
        std::println(stderr, "--out-signals: {}", selected.error());
        return 1;
      }
    }
    if (auto r = write_trajectory(
            names.empty() ? traj : *selected, out_path, out_format);
        !r)
    {
      std::println(stderr, "trajectory: {}", r.error());
      return 1;
    }
  }
  const gtopt::stab::RunPhases phases {
      .load_s = secs(t_load, t_build),
      .build_s = secs(t_build, t_built),
      .integrate_s = rep->wall_seconds,
      .write_s = secs(t_out, clock::now()),
  };
  std::println(
      "phases [s]: load {:.6f}, build+init {:.6f}, integrate {:.6f}, "
      "write {:.6f}",
      phases.load_s,
      phases.build_s,
      phases.integrate_s,
      phases.write_s);
  if (!report_path.empty()) {
    auto out = make_run_output(*net, **sim, opts, *rep);
    out.phases = phases;
    if (auto r = write_run_output(report_path, out); !r) {
      std::println(stderr, "report: {}", r.error());
      return 1;
    }
  }
  return 0;
}

}  // namespace

int main(int argc, char** argv)
{
  try {
    return stab_main(argc, argv);
  } catch (const std::exception& e) {
    (void)std::fputs(e.what(), stderr);
    (void)std::fputs("\n", stderr);
  } catch (...) {
    (void)std::fputs("unknown exception\n", stderr);
  }
  return 1;
}
