// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Strong index domains (indices.hpp): mixing two domains, or an index
 * with a raw integer, must not compile.  The checks are compile-time
 * (requires-expressions); the runtime cases cover the bridges and the
 * typed access helpers.
 */
#include <cstddef>
#include <span>
#include <stdexcept>
#include <type_traits>
#include <vector>

#include <doctest/doctest.h>
#include <gtopt_stability/dae_problem.hpp>
#include <gtopt_stability/indices.hpp>

using namespace gtopt::stab;
using gtopt::Index;

namespace
{

template<class A, class B>
concept constructible_from = requires(B b) { A {b}; };
template<class A, class B>
concept comparable = requires(A a, B b) { a == b; };
template<class V, class I>
concept subscriptable = requires(V& v, I i) { v[i]; };
template<class I>
concept reads_state = requires(std::span<const double> z, I i) { at(z, i); };
template<class I>
concept writes_residual = requires(std::span<double> phi, I i) { row(phi, i); };

// construction: only from exactly an Index, never from size_t / other domain
static_assert(constructible_from<VarIdx, Index>);
static_assert(!constructible_from<VarIdx, std::size_t>);
static_assert(!constructible_from<VarIdx, EqIdx>);
static_assert(!constructible_from<BusIdx, VarIdx>);
static_assert(!constructible_from<GenIdx, BusIdx>);
static_assert(!constructible_from<RootIdx, NodeIdx>);
static_assert(!std::is_convertible_v<VarIdx, Index>);
static_assert(!std::is_convertible_v<Index, VarIdx>);

// comparison across domains does not compile
static_assert(comparable<VarIdx, VarIdx>);
static_assert(!comparable<VarIdx, EqIdx>);
static_assert(!comparable<BusIdx, BranchIdx>);
static_assert(!comparable<LuPos, VarIdx>);

// containers take their own domain only
static_assert(subscriptable<VarVector<double>, VarIdx>);
static_assert(!subscriptable<VarVector<double>, EqIdx>);
static_assert(!subscriptable<VarVector<double>, Index>);
static_assert(!subscriptable<VarVector<double>, std::size_t>);
static_assert(subscriptable<BusVector<int>, BusIdx>);
static_assert(!subscriptable<BusVector<int>, GenIdx>);
static_assert(!subscriptable<GenVector<int>, DemandIdx>);

// the state is read by unknown, the residual written by equation
static_assert(reads_state<VarIdx>);
static_assert(!reads_state<EqIdx>);
static_assert(!reads_state<Index>);
static_assert(writes_residual<EqIdx>);
static_assert(!writes_residual<VarIdx>);
static_assert(!writes_residual<Index>);

// the bridges are the identity on the value and constexpr
static_assert(eq_of(VarIdx {Index {7}}).value_of() == 7);
static_assert(var_of_eq(EqIdx {Index {3}}) == VarIdx {Index {3}});
static_assert(lu_row(LuPos {Index {4}}).value_of() == 4);
static_assert(lu_col(LuPos {Index {4}}).value_of() == 4);

}  // namespace

TEST_CASE("Strong indices: typed access and bridges")  // NOLINT
{
  std::vector<double> z {1.0, 2.0, 3.0};
  std::vector<double> phi(3, 0.0);
  const VarIdx v {Index {2}};
  CHECK(at(std::span<const double> {z}, v) == doctest::Approx(3.0));
  at(std::span<double> {z}, v) = 5.0;
  CHECK(z[2] == doctest::Approx(5.0));
  row(std::span<double> {phi}, eq_of(v)) += 1.5;
  CHECK(phi[2] == doctest::Approx(1.5));
  CHECK(var_of_eq(eq_of(v)) == v);

  SUBCASE("narrowing is checked")
  {
    CHECK(gtopt::narrow_idx<VarTag>(std::size_t {5}).value_of() == 5);
    CHECK_THROWS_AS((void)gtopt::narrow_idx<VarTag>(std::size_t {1} << 40U),
                    std::length_error);
  }
  SUBCASE("typed vector sized by its count")
  {
    BusVector<int> bv(BusCount {Index {4}}, 0);
    CHECK(bv.size() == BusCount {Index {4}});
    int n = 0;
    for (const BusIdx b : bv.indices()) {
      bv[b] = ++n;
    }
    CHECK(bv[BusIdx {Index {3}}] == 4);
  }
}

// The device API takes a row (EqIdx) and a column (VarIdx): swapped or
// untyped arguments do not compile.
template<class R, class C>
concept sink_accepts =
    requires(JacobianSink& j, R r, C c) { j.add_unsymmetric(r, c, 1.0); };
static_assert(sink_accepts<EqIdx, VarIdx>);
static_assert(!sink_accepts<VarIdx, VarIdx>);
static_assert(!sink_accepts<EqIdx, EqIdx>);
static_assert(!sink_accepts<int, int>);
static_assert(!sink_accepts<VarIdx, EqIdx>);

TEST_CASE("BusVars: the KCL rows are owned by the swapped unknowns")  // NOLINT
{
  const BusVars bv {.vr = VarIdx {Index {4}}, .vi = VarIdx {Index {5}}};
  CHECK(bv.kcl_re() == EqIdx {Index {5}});
  CHECK(bv.kcl_im() == EqIdx {Index {4}});
  static_assert(std::is_same_v<decltype(bv.kcl_re()), EqIdx>);
  static_assert(std::is_same_v<decltype(bv.vr), VarIdx>);
}
