// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_helpers.hpp
 * @brief     Shared helpers of the stability tests
 */

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <format>
#include <numbers>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include <gtopt/csv_table_writer.hpp>
#include <gtopt_stability/simulation.hpp>

namespace gtopt::stab::test
{

inline std::filesystem::path case_path(const std::string& rel)
{
  return std::filesystem::path {GTOPT_STAB_CASES_DIR} / rel;
}

struct LoadedCase
{
  NetworkCase net {};
  DynamicSystem dyn {};
};

inline LoadedCase load_case(const std::string& net_rel,
                            const std::string& dyn_rel)
{
  LoadedCase c;
  auto n = load_network_case(case_path(net_rel));
  auto d = load_dynamic_system(case_path(dyn_rel));
  if (!n || !d) {
    throw std::runtime_error(!n ? n.error() : d.error());
  }
  c.net = std::move(*n);
  c.dyn = std::move(*d);
  return c;
}

/// Reference series (t, value) from a CSV without a header row (the
/// first line is data) or with one (non-numeric first cell).
inline std::vector<std::pair<double, double>> read_xy(
    const std::filesystem::path& path, std::size_t col_t, std::size_t col_y)
{
  auto csv = read_csv_strings_file(path);
  if (!csv) {
    throw std::runtime_error(csv.error());
  }
  std::vector<std::pair<double, double>> out;
  auto take = [&](const std::vector<std::string>& row)
  {
    if (row.size() <= std::max(col_t, col_y)) {
      return;
    }
    try {
      out.emplace_back(std::stod(row[col_t]), std::stod(row[col_y]));
    } catch (const std::exception&) {  // header / text cell
    }
  };
  take(csv->header);
  for (const auto& r : csv->rows) {
    take(r);
  }
  return out;
}

/// Max and mean |a(t) − ref(t)| over the reference times in [t0, t1].
struct ErrStats
{
  double max {0.0};
  double mean {0.0};
  std::size_t n {0};
};

template<typename F>
inline ErrStats compare(const std::vector<std::pair<double, double>>& ref,
                        F&& value_at,
                        double t0,
                        double t1)
{
  ErrStats e;
  double sum = 0.0;
  for (const auto& [t, y] : ref) {
    if (t < t0 || t > t1) {
      continue;
    }
    const double d = std::abs(value_at(t) - y);
    e.max = std::max(e.max, d);
    sum += d;
    ++e.n;
  }
  e.mean = e.n > 0 ? sum / static_cast<double>(e.n) : 0.0;
  return e;
}

/// Common rotation of a state by `theta`: every absolute angle state
/// (".delta" of the machines, ".theta" of future PLL-type states) gets
/// +theta, every bus voltage (".vr", ".vi" pairs) and every device
/// phasor state in the network frame (".re", ".im" pairs, e.g. the
/// induction motor's internal voltages, rows in the same layout) is
/// multiplied by e^{j theta}.  Without an infinite bus the RMS equations must not see
/// it: phi(rotate(z)) == phi(z), and its tangent r (`rotation_tangent`)
/// is a zero eigenvector, J r = 0 (the neutral angle mode).
inline std::vector<double> rotate_state(const DaeProblem& pb,
                                        std::span<const double> z,
                                        double theta)
{
  std::vector<double> out(z.begin(), z.end());
  const double c = std::cos(theta);
  const double s = std::sin(theta);
  for (int i = 0; i < pb.size(); ++i) {
    const auto& name = pb.var(i).name;
    const auto u = static_cast<std::size_t>(i);
    if (name.ends_with(".delta") || name.ends_with(".theta")) {
      out[u] += theta;
    } else if (name.ends_with(".vr") || name.ends_with(".re")) {
      const auto j = static_cast<std::size_t>(pb.size());
      // the paired ".vi" (bus) / ".im" (device phasor state) unknown
      std::size_t k = j;
      const auto stem = name.substr(0, name.size() - 3);
      const auto pair = name.ends_with(".vr") ? ".vi" : ".im";
      for (int q = 0; q < pb.size(); ++q) {
        if (pb.var(q).name == stem + pair) {
          k = static_cast<std::size_t>(q);
          break;
        }
      }
      if (k == j) {
        continue;
      }
      out[u] = (c * z[u]) - (s * z[k]);
      out[k] = (s * z[u]) + (c * z[k]);
    }
  }
  return out;
}

/// Tangent of `rotate_state` at theta = 0: 1 on the angles, j V on the
/// bus phasors (r_vr = −vi, r_vi = vr).
inline std::vector<double> rotation_tangent(const DaeProblem& pb,
                                            std::span<const double> z)
{
  // d/dθ of R(θ)z at 0 = R(π/2) z − z on the phasors, 1 on the angles
  const auto q = rotate_state(pb, z, std::numbers::pi / 2.0);
  std::vector<double> r(z.size(), 0.0);
  for (int i = 0; i < pb.size(); ++i) {
    const auto& name = pb.var(i).name;
    const auto u = static_cast<std::size_t>(i);
    if (name.ends_with(".delta") || name.ends_with(".theta")) {
      r[u] = 1.0;
    } else if (name.ends_with(".vr") || name.ends_with(".vi")
               || name.ends_with(".re") || name.ends_with(".im"))
    {
      r[u] = q[u];
    }
  }
  return r;
}

/// Equivariance of phi under the common rotation R(theta):
/// max_i |phi(R z) − R phi(z)|, where R rotates the current-balance row
/// pairs (re owned by ".vi", im by ".vr") like the phasors and leaves
/// every other row alone, and max_i |J r − R'(0) phi(z)| for the tangent
/// (at a steady state, phi = 0: J r = 0, the neutral angle mode).
struct RotationCheck
{
  double phi_change {0.0};
  double jr {0.0};
  double r_norm {0.0};  ///< max |r_i| (non-trivial direction)
};

/// Rotate the current-balance rows of a residual (same pairing as the
/// bus unknowns: re row of ".vi", im row of ".vr").
inline std::vector<double> rotate_residual(const DaeProblem& pb,
                                           std::span<const double> f,
                                           double theta)
{
  // the residual pairs live on the same unknowns as the phasors, with
  // re on ".vi" and im on ".vr": swap into the phasor layout of
  // rotate_state (real part on ".vr"), rotate, swap back
  std::vector<double> sw(f.begin(), f.end());
  const auto swap_pairs = [&](std::vector<double>& v)
  {
    for (int i = 0; i < pb.size(); ++i) {
      const auto& name = pb.var(i).name;
      if (!name.ends_with(".vr")) {
        continue;
      }
      const auto stem = name.substr(0, name.size() - 3);
      for (int q = 0; q < pb.size(); ++q) {
        if (pb.var(q).name == stem + ".vi") {
          std::swap(v[static_cast<std::size_t>(i)],
                    v[static_cast<std::size_t>(q)]);
          break;
        }
      }
    }
  };
  swap_pairs(sw);
  auto rot = rotate_state(pb, sw, theta);
  // rotate_state also shifts the angle rows: undo that (rows only rotate)
  for (int i = 0; i < pb.size(); ++i) {
    const auto& name = pb.var(i).name;
    if (name.ends_with(".delta") || name.ends_with(".theta")) {
      rot[static_cast<std::size_t>(i)] = sw[static_cast<std::size_t>(i)];
    }
  }
  swap_pairs(rot);
  return rot;
}

inline RotationCheck rotation_check(const DaeProblem& pb,
                                    std::span<const double> z,
                                    double t,
                                    double theta)
{
  const auto n = static_cast<std::size_t>(pb.size());
  RotationCheck rc;
  std::vector<double> f0(n);
  std::vector<double> f1(n);
  pb.phi(t, z, f0);
  pb.phi(t, rotate_state(pb, z, theta), f1);
  const auto rf0 = rotate_residual(pb, f0, theta);
  for (std::size_t i = 0; i < n; ++i) {
    rc.phi_change = std::max(rc.phi_change, std::abs(f1[i] - rf0[i]));
  }
  // R'(0) f0 = R(π/2) f0 − f0 on the current-balance pairs, 0 elsewhere
  const auto q = rotate_residual(pb, f0, std::numbers::pi / 2.0);
  std::vector<double> df(n, 0.0);
  for (int i = 0; i < pb.size(); ++i) {
    const auto& name = pb.var(i).name;
    if (name.ends_with(".vr") || name.ends_with(".vi")
        || name.ends_with(".re") || name.ends_with(".im"))
    {
      df[static_cast<std::size_t>(i)] = q[static_cast<std::size_t>(i)];
    }
  }
  // J r from the CSC values (LU order) back in unknown order
  const auto& pat = pb.pattern();
  std::vector<double> jv(static_cast<std::size_t>(pat.nnz()));
  pb.jacobian_phi(t, z, jv);
  const auto r = rotation_tangent(pb, z);
  std::vector<double> r_lu(n);
  pb.to_lu(r, r_lu);
  std::vector<double> jr_lu(n, 0.0);
  for (std::size_t c = 0; c < n; ++c) {
    for (auto q = pat.col_ptr[static_cast<Index>(c)];
         q < pat.col_ptr[static_cast<Index>(c) + 1];
         ++q)
    {
      jr_lu[static_cast<std::size_t>(pat.row_idx[q])] +=
          jv[static_cast<std::size_t>(q)] * r_lu[c];
    }
  }
  std::vector<double> df_lu(n);
  pb.to_lu(df, df_lu);
  for (std::size_t i = 0; i < n; ++i) {
    rc.jr = std::max(rc.jr, std::abs(jr_lu[i] - df_lu[i]));
    rc.r_norm = std::max(rc.r_norm, std::abs(r[i]));
  }
  return rc;
}

/// Entries of jacobian_phi at (t, z) that disagree with centred finite
/// differences of phi (or are nonzero outside the pattern); the first
/// `report` are listed in `out`.  The device modes stay as they are.
inline int fd_jacobian_mismatches(const DaeProblem& pb,
                                  std::vector<double> z,
                                  double t,
                                  std::vector<std::string>* out = nullptr,
                                  double rel = 1e-5)
{
  const auto n = static_cast<std::size_t>(pb.size());
  const auto& pat = pb.pattern();
  std::vector<double> jv(static_cast<std::size_t>(pat.nnz()));
  pb.jacobian_phi(t, z, jv);
  const auto lu_of = pb.lu_of_var();
  std::vector<std::size_t> var_of(n);
  for (std::size_t i = 0; i < n; ++i) {
    var_of[static_cast<std::size_t>(lu_of[i])] = i;
  }
  std::vector<double> dense(n * n, 0.0);
  std::vector<std::uint8_t> in_pattern(n * n, 0);
  for (std::size_t c = 0; c < n; ++c) {
    for (auto q = pat.col_ptr[static_cast<Index>(c)];
         q < pat.col_ptr[static_cast<Index>(c) + 1];
         ++q)
    {
      const auto r = var_of[static_cast<std::size_t>(pat.row_idx[q])];
      dense[(r * n) + var_of[c]] += jv[static_cast<std::size_t>(q)];
      in_pattern[(r * n) + var_of[c]] = 1;
    }
  }
  std::vector<double> fp(n);
  std::vector<double> fm(n);
  int bad = 0;
  for (std::size_t j = 0; j < n; ++j) {
    const double h = 1e-6 * std::max(1.0, std::abs(z[j]));
    const double zj = z[j];
    z[j] = zj + h;
    pb.phi(t, z, fp);
    z[j] = zj - h;
    pb.phi(t, z, fm);
    z[j] = zj;
    for (std::size_t i = 0; i < n; ++i) {
      const double fd = (fp[i] - fm[i]) / (2.0 * h);
      const double an = dense[(i * n) + j];
      const bool wrong = std::abs(fd - an) > rel * std::max(1.0, std::abs(fd))
          || (in_pattern[(i * n) + j] == 0 && std::abs(fd) > 1e-7);
      if (wrong && ++bad <= 20 && out != nullptr) {
        out->push_back(std::format("d phi[{}] / d {}: analytic {} fd {}",
                                   pb.var(static_cast<int>(i)).name,
                                   pb.var(static_cast<int>(j)).name,
                                   an,
                                   fd));
      }
    }
  }
  return bad;
}

}  // namespace gtopt::stab::test
