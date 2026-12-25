// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      test_helpers.hpp
 * @brief     Shared helpers of the stability tests
 */

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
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
  return std::filesystem::path {GTOPT_DYN_CASES_DIR} / rel;
}

/// The committed golden dump of the library models (the parity gate
/// checks the bundled library against it, record by record).
inline std::filesystem::path golden_models_path()
{
  return std::filesystem::path {GTOPT_DYN_GOLDEN_MODELS};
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
/// multiplied by e^{j theta}.  Without an infinite bus the RMS equations must
/// not see it: phi(rotate(z)) == phi(z), and its tangent r (`rotation_tangent`)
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
    if (name.ends_with(".vr") || name.ends_with(".vi") || name.ends_with(".re")
        || name.ends_with(".im"))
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

/// jacobian_phi at (t, z) as a dense n × n matrix in unknown order
/// (row-major), and which entries are in the pattern.
struct DenseJacobian
{
  std::size_t n {0};
  std::vector<double> val {};
  std::vector<std::uint8_t> in_pattern {};
};

inline DenseJacobian dense_jacobian(const DaeProblem& pb,
                                    std::span<const double> z,
                                    double t)
{
  DenseJacobian d;
  d.n = static_cast<std::size_t>(pb.size());
  const auto n = d.n;
  const auto& pat = pb.pattern();
  std::vector<double> jv(static_cast<std::size_t>(pat.nnz()));
  pb.jacobian_phi(t, z, jv);
  const auto lu_of = pb.lu_of_var();
  std::vector<std::size_t> var_of(n);
  for (std::size_t i = 0; i < n; ++i) {
    var_of[static_cast<std::size_t>(lu_of[i])] = i;
  }
  d.val.assign(n * n, 0.0);
  d.in_pattern.assign(n * n, 0);
  for (std::size_t c = 0; c < n; ++c) {
    for (auto q = pat.col_ptr[static_cast<Index>(c)];
         q < pat.col_ptr[static_cast<Index>(c) + 1];
         ++q)
    {
      const auto r = var_of[static_cast<std::size_t>(pat.row_idx[q])];
      d.val[(r * n) + var_of[c]] += jv[static_cast<std::size_t>(q)];
      d.in_pattern[(r * n) + var_of[c]] = 1;
    }
  }
  return d;
}

/// The relative steps of the finite-difference Jacobian checks, h =
/// s·max(1, |z_j|).  One fixed step cannot serve every entry: a row
/// carrying terms of 1e6 (an exciter VE forced to its 1e3 bound read
/// through VFE, a take-over gate forced to ±1e4) loses ~eps·|phi| / h to
/// rounding at h = 1e-6, i.e. 1e-5..1e-4 relative on entries of 1..50,
/// while h = 1e-4 agrees to 1e-7.  An entry passes when ONE step agrees
/// to the check's tolerance (unchanged); a wrong analytic entry agrees
/// at none.
inline constexpr std::array<double, 4> k_fd_steps {1e-4, 1e-5, 1e-6, 1e-7};

/// One analytic entry that no step of the sweep matches.
struct FdMismatch
{
  std::size_t row {0};
  std::size_t col {0};
  double analytic {0.0};
  double fd {0.0};  ///< centred, h = 1e-6·max(1, |z_j|) (or the last step)
  double fwd {0.0};  ///< one-sided, same h
  double bwd {0.0};
  bool in_pattern {true};
};

/// Entries of `jac` that disagree with centred finite differences of
/// phi at (t, z) at every step of `steps`: |fd − an| > rel·max(1, |fd|).
/// `kinks`: a point exactly on a kink (a limited output at its bound, a
/// forced mode's root) also passes when the one-sided differences
/// disagree by more than that tolerance and the analytic entry is one
/// of them (to 1e-4 relative).  An entry outside the pattern is wrong
/// when its centred difference at h = 1e-6·max(1, |z_j|) exceeds 1e-7.
/// The device modes stay as they are.
inline std::vector<FdMismatch> fd_sweep_mismatches(
    const DaeProblem& pb,
    const DenseJacobian& jac,
    std::vector<double> z,
    double t,
    double rel,
    bool kinks,
    std::span<const double> steps = k_fd_steps)
{
  const auto n = jac.n;
  std::vector<std::uint8_t> ok(n * n, 0);
  std::vector<FdMismatch> shown_d(n * n);
  std::vector<double> f0(n);
  std::vector<double> fp(n);
  std::vector<double> fm(n);
  pb.phi(t, z, f0);
  // the step whose differences are reported: 1e-6, else the last
  const auto it = std::ranges::find(steps, 1e-6);
  const std::size_t shown = it != steps.end()
      ? static_cast<std::size_t>(it - steps.begin())
      : steps.size() - 1;
  for (std::size_t j = 0; j < n; ++j) {
    for (std::size_t si = 0; si < steps.size(); ++si) {
      const double h = steps[si] * std::max(1.0, std::abs(z[j]));
      const double zj = z[j];
      z[j] = zj + h;
      pb.phi(t, z, fp);
      z[j] = zj - h;
      pb.phi(t, z, fm);
      z[j] = zj;
      for (std::size_t i = 0; i < n; ++i) {
        const std::size_t k = (i * n) + j;
        const double an = jac.val[k];
        const double fd = (fp[i] - fm[i]) / (2.0 * h);
        const double fwd = (fp[i] - f0[i]) / h;
        const double bwd = (f0[i] - fm[i]) / h;
        const double tol = rel * std::max(1.0, std::abs(fd));
        const auto near = [&](double d)
        { return std::abs(d - an) <= 1e-4 * std::max(1.0, std::abs(d)); };
        const bool kink =
            kinks && std::abs(fwd - bwd) > tol && (near(fwd) || near(bwd));
        if (std::abs(fd - an) <= tol || kink) {
          ok[k] = 1;
        }
        if (si == shown) {
          shown_d[k] = {.row = i,
                        .col = j,
                        .analytic = an,
                        .fd = fd,
                        .fwd = fwd,
                        .bwd = bwd,
                        .in_pattern = jac.in_pattern[k] != 0};
        }
      }
    }
  }
  std::vector<FdMismatch> bad;
  for (std::size_t k = 0; k < n * n; ++k) {
    const bool outside =
        jac.in_pattern[k] == 0 && std::abs(shown_d[k].fd) > 1e-7;
    if (ok[k] == 0 || outside) {
      bad.push_back(shown_d[k]);
    }
  }
  return bad;
}

/// Entries of jacobian_phi at (t, z) that disagree with centred finite
/// differences of phi at every step of k_fd_steps (or are nonzero
/// outside the pattern); the first 20 are listed in `out`.  The device
/// modes stay as they are.
inline int fd_jacobian_mismatches(const DaeProblem& pb,
                                  std::vector<double> z,
                                  double t,
                                  std::vector<std::string>* out = nullptr,
                                  double rel = 1e-5)
{
  const auto jac = dense_jacobian(pb, z, t);
  const auto bad = fd_sweep_mismatches(pb, jac, std::move(z), t, rel, false);
  if (out != nullptr) {
    for (std::size_t m = 0; m < std::min<std::size_t>(bad.size(), 20); ++m) {
      const auto& b = bad[m];
      out->push_back(std::format("d phi[{}] / d {}: analytic {} fd {}",
                                 pb.var(static_cast<int>(b.row)).name,
                                 pb.var(static_cast<int>(b.col)).name,
                                 b.analytic,
                                 b.fd));
    }
  }
  return static_cast<int>(bad.size());
}

}  // namespace gtopt::stab::test
