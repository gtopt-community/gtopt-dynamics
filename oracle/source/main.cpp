// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      main.cpp
 * @brief     gtopt_oracle: stability verdict of a system state + contingency
 * @date      2026-12-13
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * The oracle prototype as a program (; the master-slave
 * loop's subprocess phase): reads one request JSON
 * (system state + models.json reference + contingency + horizon), runs
 * the RMS evaluation and writes the verdict JSON — stable with one
 * signed margin per criterion — to --out or stdout.  Exit code 0 means
 * the verdict was produced (whatever it says); 1 an error; 2 usage.
 */

#include <charconv>
#include <cstdio>
#include <exception>
#include <expected>
#include <filesystem>
#include <format>
#include <print>
#include <span>
#include <string>
#include <string_view>
#include <system_error>

#include <gtopt/json/json_parse_policy.hpp>
#include <gtopt/compressed_text_file.hpp>
#include <gtopt_stability/oracle.hpp>
#include <gtopt_stability/trajectory_output.hpp>

namespace
{

void oracle_usage()
{
  std::println(
      "usage: gtopt_oracle REQUEST.json [options]\n"
      "  REQUEST.json   an oracle request (format gtopt-stab-oracle/1);\n"
      "                 models_file resolves against its directory\n"
      "  --out FILE     verdict JSON (default: stdout)\n"
      "  --trajectory FILE\n"
      "                 also write the run's trajectory (.csv or .parquet;\n"
      "                 other names: the build's default); implies\n"
      "                 record_trajectories\n"
      "  --solver NAME  bdf | trap | cheb (default bdf, as the request)\n"
      "  --t-end S      horizon override [s] (default: the request)\n"
      "  --rtol X --atol X   error tolerances (bdf, cheb)\n"
      "  --dt S         trajectory sampling [s] (default 0.01)\n"
      "\n"
      "exit: 0 = the verdict was written (stable or not),\n"
      "      1 = an error (on stderr), 2 = usage");
}

bool oracle_num(std::string_view s, double& v)
{
  const auto r = std::from_chars(s.data(), s.data() + s.size(), v);
  return r.ec == std::errc {} && r.ptr == s.data() + s.size();
}

int oracle_main(int argc, char** argv)
{
  using namespace gtopt::stab;
  const std::span<char*> args(argv, static_cast<std::size_t>(argc));
  std::string request_path;
  std::string out_path;
  std::string traj_path;
  bool solver_set = false;
  bool t_end_set = false;
  bool rtol_set = false;
  bool atol_set = false;
  bool dt_set = false;
  std::string solver;
  double t_end = 0.0;
  double rtol = 0.0;
  double atol = 0.0;
  double dt = 0.0;
  for (std::size_t i = 1; i < args.size(); ++i) {
    const std::string_view a = args[i];
    if (a == "-h" || a == "--help") {
      oracle_usage();
      return 0;
    }
    if (request_path.empty() && !a.starts_with("-")) {
      request_path = a;
      continue;
    }
    if (i + 1 >= args.size()) {
      std::println(stderr, "missing value for {}", a);
      return 2;
    }
    const std::string_view v = args[++i];
    double x = 0.0;
    const bool num = oracle_num(v, x);
    if (a == "--out") {
      out_path = v;
    } else if (a == "--trajectory") {
      traj_path = v;
    } else if (a == "--solver") {
      solver = v;
      solver_set = true;
    } else if (num && a == "--t-end") {
      t_end = x;
      t_end_set = true;
    } else if (num && a == "--rtol") {
      rtol = x;
      rtol_set = true;
    } else if (num && a == "--atol") {
      atol = x;
      atol_set = true;
    } else if (num && a == "--dt") {
      dt = x;
      dt_set = true;
    } else {
      std::println(stderr, "bad option {} {}", a, v);
      oracle_usage();
      return 2;
    }
  }
  if (request_path.empty()) {
    oracle_usage();
    return 2;
  }
  const std::filesystem::path base =
      std::filesystem::path {request_path}.parent_path();
  auto text = gtopt::read_text_file(gtopt::resolve_json_file(request_path));
  if (!text) {
    std::println(stderr, "{}", text.error());
    return 1;
  }
  auto request = parse_oracle_request(std::move(*text), base);
  if (!request) {
    std::println(stderr, "request: {}", request.error());
    return 1;
  }
  if (solver_set) {
    request->options.solver = solver;
  }
  if (t_end_set) {
    request->horizon_t = t_end;
  }
  if (rtol_set) {
    request->options.dae.rtol = rtol;
  }
  if (atol_set) {
    request->options.dae.atol = atol;
  }
  if (dt_set) {
    request->output_dt = dt;
  }
  if (!traj_path.empty()) {
    request->record_trajectories = true;
  }
  const auto traj_format = resolve_trajectory_format(traj_path, {});
  if (!traj_format) {
    std::println(stderr, "trajectory: {}", traj_format.error());
    return 2;
  }
  auto verdict = oracle_evaluate(*request);
  if (!verdict) {
    std::println(stderr,
                 "oracle: [{}] {}",
                 env_status_name(verdict.error().code),
                 verdict.error().message);
    return 1;
  }
  const std::string json = oracle_verdict_to_json(*verdict);
  if (!traj_path.empty() && verdict->trajectories) {
    if (auto r =
            write_trajectory(*verdict->trajectories, traj_path, *traj_format);
        !r)
    {
      std::println(stderr, "trajectory: {}", r.error());
      return 1;
    }
  }
  if (out_path.empty()) {
    std::print("{}", json);
  } else {
    std::FILE* f = std::fopen(out_path.c_str(), "wb");
    if (f == nullptr) {
      std::println(stderr, "cannot write '{}'", out_path);
      return 1;
    }
    const std::size_t n = std::fwrite(json.data(), 1, json.size(), f);
    if (std::fclose(f) != 0 || n != json.size()) {
      std::println(stderr, "error writing '{}'", out_path);
      return 1;
    }
  }
  return 0;
}

}  // namespace

int main(int argc, char** argv)
{
  try {
    return oracle_main(argc, argv);
  } catch (const std::exception& e) {
    (void)std::fputs(e.what(), stderr);
    (void)std::fputs("\n", stderr);
  } catch (...) {
    (void)std::fputs("unknown exception\n", stderr);
  }
  return 1;
}
