// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      lapack_dense.cpp
 * @brief     dgeevx / zgees / ztrsen / ztrevc wrappers
 * @date      2026-12-08
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 */

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <expected>
#include <format>
#include <span>
#include <string>
#include <vector>

#include <gtopt_stability/lapack_dense.hpp>

#ifdef GTOPT_STAB_HAVE_LAPACK
// The Fortran entry points (reference LAPACK / OpenBLAS ABI: every
// argument by reference, hidden string lengths last).  LAPACK's
// COMPLEX*16 is layout-compatible with std::complex<double>.
extern "C"
{
// NOLINTBEGIN(readability-identifier-naming,bugprone-easily-swappable-parameters)
void dgeevx_(const char* balanc,
             const char* jobvl,
             const char* jobvr,
             const char* sense,
             const int* n,
             double* a,
             const int* lda,
             double* wr,
             double* wi,
             double* vl,
             const int* ldvl,
             double* vr,
             const int* ldvr,
             int* ilo,
             int* ihi,
             double* scale,
             double* abnrm,
             double* rconde,
             double* rcondv,
             double* work,
             const int* lwork,
             int* iwork,
             int* info,
             std::size_t,
             std::size_t,
             std::size_t,
             std::size_t);
void zgees_(const char* jobvs,
            const char* sort,
            int (*select)(const std::complex<double>*),
            const int* n,
            std::complex<double>* a,
            const int* lda,
            int* sdim,
            std::complex<double>* w,
            std::complex<double>* vs,
            const int* ldvs,
            std::complex<double>* work,
            const int* lwork,
            double* rwork,
            int* bwork,
            int* info,
            std::size_t,
            std::size_t);
void ztrsen_(const char* job,
             const char* compq,
             const int* select,
             const int* n,
             std::complex<double>* t,
             const int* ldt,
             std::complex<double>* q,
             const int* ldq,
             std::complex<double>* w,
             int* m,
             double* s,
             double* sep,
             std::complex<double>* work,
             const int* lwork,
             int* info,
             std::size_t,
             std::size_t);
void ztrevc_(const char* side,
             const char* howmny,
             const int* select,
             const int* n,
             std::complex<double>* t,
             const int* ldt,
             std::complex<double>* vl,
             const int* ldvl,
             std::complex<double>* vr,
             const int* ldvr,
             const int* mm,
             int* m,
             std::complex<double>* work,
             double* rwork,
             int* info,
             std::size_t,
             std::size_t);
// NOLINTEND(readability-identifier-naming,bugprone-easily-swappable-parameters)
}
#endif

namespace gtopt::stab::lapack
{

bool lapack_available() noexcept
{
#ifdef GTOPT_STAB_HAVE_LAPACK
  return true;
#else
  return false;
#endif
}

#ifdef GTOPT_STAB_HAVE_LAPACK

namespace
{

/// Unit 2-norm of column j of a complex column-major matrix.
void normalize_column(std::vector<Complex>& m, std::size_t n, std::size_t j)
{
  double s = 0.0;
  for (std::size_t i = 0; i < n; ++i) {
    s += std::norm(m[(j * n) + i]);
  }
  s = std::sqrt(s);
  if (s > 0.0) {
    for (std::size_t i = 0; i < n; ++i) {
      m[(j * n) + i] /= s;
    }
  }
}

/// LAPACK's real eigenvector storage (a pair j, j+1 holds re, im of the
/// vector of λ_j = wr + i·wi, wi > 0; λ_{j+1} is its conjugate) unpacked
/// into complex columns.
std::vector<Complex> unpack(std::size_t n,
                            const std::vector<double>& v,
                            const std::vector<double>& wi)
{
  std::vector<Complex> out(n * n);
  for (std::size_t j = 0; j < n; ++j) {
    if (wi[j] == 0.0) {
      for (std::size_t i = 0; i < n; ++i) {
        out[(j * n) + i] = Complex {v[(j * n) + i], 0.0};
      }
    } else if (wi[j] > 0.0 && j + 1 < n) {
      for (std::size_t i = 0; i < n; ++i) {
        const double re = v[(j * n) + i];
        const double im = v[((j + 1) * n) + i];
        out[(j * n) + i] = Complex {re, im};
        out[((j + 1) * n) + i] = Complex {re, -im};
      }
      ++j;
    }
  }
  return out;
}

}  // namespace

std::expected<RealEig, std::string> eig_real(std::size_t n,
                                             std::vector<double> a,
                                             bool condition)
{
  RealEig out;
  out.n = n;
  if (n == 0) {
    return out;
  }
  if (a.size() != n * n) {
    return std::unexpected(
        std::format("eig_real: {} values for a {}x{} matrix", a.size(), n, n));
  }
  const int ni = static_cast<int>(n);
  std::vector<double> wr(n);
  std::vector<double> wi(n);
  std::vector<double> vl(n * n);
  std::vector<double> vr(n * n);
  std::vector<double> scale(n);
  std::vector<double> rconde(n);
  std::vector<double> rcondv(n);
  std::vector<int> iwork(2 * n);
  int ilo = 0;
  int ihi = 0;
  double abnrm = 0.0;
  int info = 0;
  const char balanc = 'B';
  const char jobv = 'V';
  // sense 'E' needs both eigenvector sets (we compute them anyway)
  const char sense = condition ? 'E' : 'N';
  int lwork = -1;
  double wq = 0.0;
  dgeevx_(&balanc,
          &jobv,
          &jobv,
          &sense,
          &ni,
          a.data(),
          &ni,
          wr.data(),
          wi.data(),
          vl.data(),
          &ni,
          vr.data(),
          &ni,
          &ilo,
          &ihi,
          scale.data(),
          &abnrm,
          rconde.data(),
          rcondv.data(),
          &wq,
          &lwork,
          iwork.data(),
          &info,
          1,
          1,
          1,
          1);
  if (info != 0) {
    return std::unexpected(
        std::format("dgeevx workspace query: info {}", info));
  }
  lwork = std::max(1, static_cast<int>(wq));
  std::vector<double> work(static_cast<std::size_t>(lwork));
  dgeevx_(&balanc,
          &jobv,
          &jobv,
          &sense,
          &ni,
          a.data(),
          &ni,
          wr.data(),
          wi.data(),
          vl.data(),
          &ni,
          vr.data(),
          &ni,
          &ilo,
          &ihi,
          scale.data(),
          &abnrm,
          rconde.data(),
          rcondv.data(),
          work.data(),
          &lwork,
          iwork.data(),
          &info,
          1,
          1,
          1,
          1);
  if (info != 0) {
    return std::unexpected(
        std::format("dgeevx: info {} (QR iteration failed to converge)", info));
  }
  out.lambda.resize(n);
  for (std::size_t j = 0; j < n; ++j) {
    out.lambda[j] = Complex {wr[j], wi[j]};
  }
  out.right = unpack(n, vr, wi);
  out.left = unpack(n, vl, wi);
  for (std::size_t j = 0; j < n; ++j) {
    normalize_column(out.right, n, j);
    normalize_column(out.left, n, j);
  }
  out.norm = abnrm;
  if (condition) {
    out.rconde = std::move(rconde);
  }
  return out;
}

std::expected<ComplexSchur, std::string> ComplexSchur::of(
    std::size_t n, std::span<const Complex> s)
{
  ComplexSchur out;
  out.n = n;
  if (n == 0) {
    return out;
  }
  if (s.size() != n * n) {
    return std::unexpected("ComplexSchur: size mismatch");
  }
  out.t.assign(s.begin(), s.end());
  out.q.assign(n * n, Complex {});
  const int ni = static_cast<int>(n);
  std::vector<Complex> w(n);
  std::vector<double> rwork(n);
  int sdim = 0;
  int info = 0;
  const char jobvs = 'V';
  const char sort = 'N';
  int lwork = -1;
  Complex wq {};
  zgees_(&jobvs,
         &sort,
         nullptr,
         &ni,
         out.t.data(),
         &ni,
         &sdim,
         w.data(),
         out.q.data(),
         &ni,
         &wq,
         &lwork,
         rwork.data(),
         nullptr,
         &info,
         1,
         1);
  if (info != 0) {
    return std::unexpected(std::format("zgees workspace query: info {}", info));
  }
  lwork = std::max(1, static_cast<int>(wq.real()));
  std::vector<Complex> work(static_cast<std::size_t>(lwork));
  zgees_(&jobvs,
         &sort,
         nullptr,
         &ni,
         out.t.data(),
         &ni,
         &sdim,
         w.data(),
         out.q.data(),
         &ni,
         work.data(),
         &lwork,
         rwork.data(),
         nullptr,
         &info,
         1,
         1);
  if (info != 0) {
    return std::unexpected(std::format("zgees: info {}", info));
  }
  return out;
}

std::expected<void, std::string> ComplexSchur::reorder(
    std::span<const int> select)
{
  if (select.size() != n) {
    return std::unexpected("ComplexSchur::reorder: select size");
  }
  if (n == 0) {
    return {};
  }
  const int ni = static_cast<int>(n);
  std::vector<Complex> w(n);
  int m = 0;
  double s = 0.0;
  double sep = 0.0;
  int info = 0;
  const char job = 'N';
  const char compq = 'V';
  const int lwork = std::max(1, ni);
  std::vector<Complex> work(static_cast<std::size_t>(lwork));
  ztrsen_(&job,
          &compq,
          select.data(),
          &ni,
          t.data(),
          &ni,
          q.data(),
          &ni,
          w.data(),
          &m,
          &s,
          &sep,
          work.data(),
          &lwork,
          &info,
          1,
          1);
  if (info != 0) {
    return std::unexpected(std::format("ztrsen: info {}", info));
  }
  return {};
}

std::expected<std::vector<Complex>, std::string>
ComplexSchur::leading_eigenvectors(std::size_t k) const
{
  if (k > n) {
    return std::unexpected("leading_eigenvectors: k > n");
  }
  if (k == 0) {
    return std::vector<Complex> {};
  }
  // the leading block of T is itself upper triangular
  std::vector<Complex> tk(k * k);
  for (std::size_t j = 0; j < k; ++j) {
    for (std::size_t i = 0; i < k; ++i) {
      tk[(j * k) + i] = t[(j * n) + i];
    }
  }
  const int ki = static_cast<int>(k);
  std::vector<Complex> vr(k * k);
  std::vector<Complex> work(2 * k);
  std::vector<double> rwork(k);
  int m = 0;
  int info = 0;
  const char side = 'R';
  const char howmny = 'A';
  Complex vl_dummy {};
  const int one = 1;
  ztrevc_(&side,
          &howmny,
          nullptr,
          &ki,
          tk.data(),
          &ki,
          &vl_dummy,
          &one,
          vr.data(),
          &ki,
          &ki,
          &m,
          work.data(),
          rwork.data(),
          &info,
          1,
          1);
  if (info != 0) {
    return std::unexpected(std::format("ztrevc: info {}", info));
  }
  for (std::size_t j = 0; j < k; ++j) {
    normalize_column(vr, k, j);
  }
  return vr;
}

#else  // no LAPACK

namespace
{
std::string no_lapack()
{
  return "this gtopt-dynamics build has no LAPACK (install liblapack-dev "
         "and reconfigure): the small-signal analysis needs it";
}
}  // namespace

std::expected<RealEig, std::string> eig_real(std::size_t /*n*/,
                                             std::vector<double> /*a*/,
                                             bool /*condition*/)
{
  return std::unexpected(no_lapack());
}

std::expected<ComplexSchur, std::string> ComplexSchur::of(
    std::size_t /*n*/, std::span<const Complex> /*s*/)
{
  return std::unexpected(no_lapack());
}

std::expected<void, std::string> ComplexSchur::reorder(
    std::span<const int> /*select*/)
{
  return std::unexpected(no_lapack());
}

std::expected<std::vector<Complex>, std::string>
ComplexSchur::leading_eigenvectors(std::size_t /*k*/) const
{
  return std::unexpected(no_lapack());
}

#endif

}  // namespace gtopt::stab::lapack
