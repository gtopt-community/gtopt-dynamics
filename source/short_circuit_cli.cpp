// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      short_circuit_cli.cpp
 * @brief     `gtopt_dyn --short-circuit`: IEC 60909 currents and SCR
 * @date      2026-12-08
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <charconv>
#include <chrono>
#include <filesystem>
#include <format>
#include <fstream>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <gtopt_stability/case_files.hpp>
#include <gtopt_stability/gtopt_case.hpp>
#include <gtopt_stability/short_circuit.hpp>

namespace gtopt::stab
{
namespace
{

bool sc_num(std::string_view s, double& v)
{
  const auto r = std::from_chars(s.data(), s.data() + s.size(), v);
  return r.ec == std::errc {} && r.ptr == s.data() + s.size();
}

std::vector<std::string_view> split_commas(std::string_view s)
{
  std::vector<std::string_view> out;
  while (!s.empty()) {
    const auto p = s.find(',');
    out.push_back(s.substr(0, p));
    if (p == std::string_view::npos) {
      break;
    }
    s.remove_prefix(p + 1);
  }
  return out;
}

ScCommandResult fail(int code, std::string msg)
{
  return ScCommandResult {.exit_code = code, .out = {}, .err = std::move(msg)};
}

}  // namespace

std::string_view short_circuit_usage() noexcept
{
  return "usage: gtopt_dyn --short-circuit --case NET.json [--case ...]\n"
         "                  [--sc NET.sc.json ...] [--dyn NET.dyn.json ...]\n"
         "  IEC 60909-0:2016 short-circuit currents (equivalent voltage\n"
         "  source; docs/short-circuit.md)\n"
         "  --fault LIST       3ph,2ph,1ph,2phg (default 3ph)\n"
         "  --sc-case max|min  (default max)\n"
         "  --bus UID          fault location (repeatable; default every\n"
         "                     bus with a nominal voltage)\n"
         "  --kappa b|c        peak factor method (default c)\n"
         "  --ibr off|iec|limited  converter contribution (default iec:\n"
         "                     I_skPF = k·I_r, IEC 60909-0:2016; limited:\n"
         "                     reactive injection min(k_dv·ΔU, k)·I_r)\n"
         "  --tk S             fault duration of I_th [s] (1)\n"
         "  --tmin S           minimum time delay of I_b [s] (0.1)\n"
         "  --lv-tol 6|10      LV voltage tolerance [%] (10)\n"
         "  --c-max X --c-min X  override the voltage factors\n"
         "  --line-temp C      conductor end temperature, min case (80)\n"
         "  --r-fault OHM --x-fault OHM  fault impedance (0)\n"
         "  --missing default|skip|error  generators without data\n"
         "  --scr              also SCR per POI, WSCR / CSCR per group\n"
         "                     (plain network: c = --scr-c, no K factor)\n"
         "  --scr-c X          c of the SCR's S''k (1)\n"
         "  --scr-min X --escr-min X  compliance limits (3, 1.5; AT IBR\n"
         "                     Art. 4-8): a warning below them, 0 = off\n"
         "  --escr-mode cigre|at_ibr_2026  ESCR definition (default\n"
         "                     cigre: (S''k - Q_sh)/P_r, Q_sh the POI's\n"
         "                     shunts / filters at U_n, P_r the rating;\n"
         "                     at_ibr_2026: S''k/(P_r + K), the AT text);\n"
         "                     MIESCR (CIGRE TB 364) always reported\n"
         "  --out FILE.json    the report (else the table on stdout)\n";
}

std::optional<ScCommandResult> short_circuit_command(
    const std::vector<std::string_view>& args)
{
  if (std::ranges::find(args, std::string_view {"--short-circuit"})
      == args.end())
  {
    return std::nullopt;
  }
  std::vector<std::filesystem::path> net_paths;
  std::vector<std::filesystem::path> dyn_paths;
  std::vector<std::string> sc_paths;
  std::vector<std::string> gtopt_case_paths;
  std::string op_dir;
  std::string block_text;
  std::vector<FaultType> faults {FaultType::three_phase};
  std::vector<Uid> buses;
  std::string out_path;
  bool want_scr = false;
  ScOptions opts;
  double r_fault = 0.0;
  double x_fault = 0.0;
  for (std::size_t i = 0; i < args.size(); ++i) {
    const auto a = args[i];
    if (a == "--short-circuit") {
      continue;
    }
    if (a == "-h" || a == "--help") {
      return ScCommandResult {.exit_code = 0,
                              .out = std::string {short_circuit_usage()},
                              .err = {}};
    }
    if (a == "--scr") {
      want_scr = true;
      continue;
    }
    if (i + 1 >= args.size()) {
      return fail(2, std::format("missing value for {}", a));
    }
    const auto v = args[++i];
    double x = 0.0;
    const bool num = sc_num(v, x);
    if (a == "--case") {
      net_paths.emplace_back(v);
    } else if (a == "--dyn") {
      dyn_paths.emplace_back(v);
    } else if (a == "--sc") {
      sc_paths.emplace_back(v);
    } else if (a == "--gtopt-case") {
      gtopt_case_paths.emplace_back(v);
    } else if (a == "--operating-point") {
      op_dir = v;
    } else if (a == "--block") {
      block_text = v;
    } else if (a == "--fault") {
      faults.clear();
      for (const auto f : split_commas(v)) {
        const auto ft = parse_fault_type(f);
        if (!ft) {
          return fail(2,
                      std::format("--fault '{}': expected 3ph, 2ph, 1ph "
                                  "or 2phg",
                                  f));
        }
        faults.push_back(*ft);
      }
    } else if (a == "--sc-case") {
      if (v != "max" && v != "min") {
        return fail(2, std::format("--sc-case '{}': expected max or min", v));
      }
      opts.sc_case = v == "max" ? ScCase::max : ScCase::min;
    } else if (num && a == "--bus") {
      buses.push_back(static_cast<Uid>(x));
    } else if (a == "--kappa") {
      if (v != "b" && v != "c") {
        return fail(2, std::format("--kappa '{}': expected b or c", v));
      }
      opts.kappa = v == "b" ? KappaMethod::b : KappaMethod::c;
    } else if (a == "--ibr") {
      const auto m = parse_ibr_mode(v);
      if (!m) {
        return fail(2,
                    std::format("--ibr '{}': expected off, iec or limited", v));
      }
      opts.ibr = *m;
    } else if (num && a == "--tk") {
      opts.tk = x;
    } else if (num && a == "--tmin") {
      opts.tmin = x;
    } else if (num && a == "--lv-tol") {
      opts.lv_tol_pct = x;
    } else if (num && a == "--c-max") {
      opts.c_max = x;
    } else if (num && a == "--c-min") {
      opts.c_min = x;
    } else if (num && a == "--line-temp") {
      opts.line_end_temp_c = x;
    } else if (num && a == "--r-fault") {
      r_fault = x;
    } else if (num && a == "--x-fault") {
      x_fault = x;
    } else if (num && a == "--scr-c") {
      opts.scr_c = x;
    } else if (num && a == "--scr-min") {
      opts.scr_min = x;
    } else if (num && a == "--escr-min") {
      opts.escr_min = x;
    } else if (a == "--escr-mode") {
      const auto m = parse_escr_mode(v);
      if (!m) {
        return fail(
            2,
            std::format("--escr-mode '{}': expected cigre or at_ibr_2026", v));
      }
      opts.escr_mode = *m;
    } else if (a == "--missing") {
      if (v == "default") {
        opts.missing = MissingMachine::default_data;
      } else if (v == "skip") {
        opts.missing = MissingMachine::skip;
      } else if (v == "error") {
        opts.missing = MissingMachine::error;
      } else {
        return fail(2,
                    std::format("--missing '{}': expected default, skip or "
                                "error",
                                v));
      }
    } else if (a == "--out") {
      out_path = v;
    } else {
      return fail(
          2, std::format("bad option {} {}\n{}", a, v, short_circuit_usage()));
    }
  }
  opts.z_fault_ohm = {r_fault, x_fault};
  if (net_paths.empty() == gtopt_case_paths.empty()) {
    return fail(2,
                std::format("--short-circuit needs --case or --gtopt-case\n{}",
                            short_circuit_usage()));
  }
  using clock = std::chrono::steady_clock;
  const auto t0 = clock::now();
  std::expected<NetworkCase, std::string> net;
  if (!net_paths.empty()) {
    net = load_network_files(net_paths);
  } else {
    const auto key = parse_op_key(block_text);
    if (op_dir.empty() || !key) {
      return fail(2,
                  "--gtopt-case needs --operating-point DIR and --block s,t,b");
    }
    auto gc = load_gtopt_case(gtopt_case_paths, op_dir, *key);
    if (!gc) {
      net = std::unexpected(gc.error());
    } else {
      net = std::move(gc->network);
    }
  }
  if (!net) {
    return fail(1, net.error());
  }
  std::optional<DynamicSystem> dyn;
  if (!dyn_paths.empty()) {
    auto d = load_dynamic_files(dyn_paths);
    if (!d) {
      return fail(1, d.error());
    }
    dyn = std::move(*d);
  }
  auto data = load_short_circuit_files(sc_paths);
  if (!data) {
    return fail(1, data.error());
  }
  const DynamicSystem* dp = dyn ? &*dyn : nullptr;
  auto model = ShortCircuitModel::build(*net, *data, dp, opts);
  if (!model) {
    return fail(1, model.error());
  }
  ShortCircuitReport rep;
  rep.sc_case = opts.sc_case == ScCase::max ? "max" : "min";
  rep.ibr_mode = std::string {ibr_mode_name(opts.ibr)};
  rep.tk = opts.tk;
  rep.tmin = opts.tmin;
  rep.warnings = (*model)->warnings();
  for (const auto f : faults) {
    if (buses.empty()) {
      auto all = (*model)->fault_all(f);
      if (!all) {
        return fail(1, all.error());
      }
      rep.results.insert(rep.results.end(), all->begin(), all->end());
    } else {
      for (const auto b : buses) {
        auto r = (*model)->fault(b, f);
        if (!r) {
          return fail(1, r.error());
        }
        rep.results.push_back(std::move(*r));
      }
    }
  }
  if (want_scr) {
    auto nopts = opts;
    nopts.nominal = true;
    nopts.ibr = IbrMode::off;
    auto nominal = ShortCircuitModel::build(*net, *data, dp, nopts);
    if (!nominal) {
      return fail(1, nominal.error());
    }
    auto s = (*nominal)->scr();
    if (!s) {
      return fail(1, s.error());
    }
    rep.warnings.insert(
        rep.warnings.end(), s->warnings.begin(), s->warnings.end());
    rep.scr = std::move(*s);
  }
  rep.seconds = std::chrono::duration<double>(clock::now() - t0).count();

  ScCommandResult res;
  for (const auto& w : rep.warnings) {
    res.err += std::format("warning: {}\n", w);
  }
  if (!out_path.empty()) {
    std::ofstream os(out_path);
    os << short_circuit_report_json(rep);
    if (!os) {
      return fail(1, std::format("cannot write {}", out_path));
    }
  }
  std::string& o = res.out;
  o += std::format(
      "{:>8} {:<28} {:>5} {:>8} {:>10} {:>10} {:>10} {:>10} {:>10} {:>6}\n",
      "bus",
      "name",
      "fault",
      "Un[kV]",
      "Ik''[kA]",
      "ip[kA]",
      "Ib[kA]",
      "Ith[kA]",
      "S''k[MVA]",
      "kappa");
  for (const auto& r : rep.results) {
    o += std::format(
        "{:>8} {:<28.28} {:>5} {:>8.2f} {:>10.4f} {:>10.4f} {:>10.4f} "
        "{:>10.4f} {:>10.2f} {:>6.4f}\n",
        r.bus,
        r.name,
        fault_type_name(r.fault),
        r.un_kv,
        r.ikss_ka,
        r.ip_ka,
        r.ib_ka,
        r.ith_ka,
        r.skss_mva,
        r.kappa);
  }
  if (rep.scr) {
    o += std::format(
        "{:>8} {:<28} {:>8} {:>12} {:>10} {:>8} {:>10} {:>10} {:>8} "
        "{:>8} {}\n",
        "poi",
        "name",
        "Un[kV]",
        "S''k[MVA]",
        "P[MW]",
        "SCR",
        "Qsh[MVAr]",
        "K[MW]",
        "ESCR",
        "MIESCR",
        "ok");
    for (const auto& p : rep.scr->pois) {
      o += std::format(
          "{:>8} {:<28.28} {:>8.2f} {:>12.2f} {:>10.2f} {:>8.3f} {:>10.2f} "
          "{:>10.2f} {:>8.3f} {:>8.3f} {}\n",
          p.bus,
          p.name,
          p.un_kv,
          p.s_sc_mva,
          p.p_mw,
          p.scr,
          p.q_shunt_mvar,
          p.k_mw,
          p.escr,
          p.miescr,
          p.compliant ? "yes" : "NO (EMT)");
    }
    o += std::format("ESCR: {} convention\n",
                     escr_mode_name(rep.scr->escr_mode));
    for (const auto& g : rep.scr->groups) {
      o += std::format(
          "group {} '{}': P {:.2f} MW, WSCR {:.3f}, CSCR {:.3f} (composite "
          "S''k {:.2f} MVA, {} POIs)\n",
          g.uid,
          g.name,
          g.p_mw,
          g.wscr,
          g.cscr,
          g.cs_sc_mva,
          g.pois.size());
    }
  }
  o += std::format("short-circuit: {} results in {:.3f} s\n",
                   rep.results.size(),
                   rep.seconds);
  return res;
}

}  // namespace gtopt::stab
