// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      indices.hpp
 * @brief     Strong index domains of gtopt-dynamics (gtopt `Idx<Tag>`)
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * The DAE layer mixes many int32 domains: DAE unknowns, the equation
 * rows they own, LU positions (the symmetric permutation), CSC slots,
 * buses, branches, generators, demands, devices, root functions and
 * Chebyshev nodes.  Each one is a gtopt `Idx<Tag>` (gtopt/strict_index.hpp):
 * built explicitly from an `Index`, never decays to an integer, and
 * mixing two domains does not compile.  Containers indexed by one domain
 * are `IndexVector<Idx<Tag>, T>` (gtopt/index_vector.hpp), views
 * `ISpan<Idx<Tag>, T>`.  The one checked `std::size_t -> Idx` narrowing
 * is gtopt's `narrow_idx<Tag>` / `narrow_count<Tag>`.
 *
 * Uid vs index.  A `gtopt::Uid` is the user's identifier of an element
 * in the JSON; the `*Idx` types are positions in this build's arrays.
 * They are converted only by the lookups of the case builder.
 *
 * Unknown / equation pairing.  Unknown i owns equation i (dae_problem.hpp),
 * but a row and a column are different things in a Jacobian entry, so
 * they are different domains; `eq_of` / `var_of_eq` are the only bridges.
 */

#pragma once

#include <cassert>
#include <cstddef>
#include <span>

#include <gtopt/index_type.hpp>
#include <gtopt/index_vector.hpp>
#include <gtopt/sparse_lu.hpp>
#include <gtopt/strict_index.hpp>

namespace gtopt::stab
{

// ---- tags -------------------------------------------------------------

struct VarTag  ///< DAE unknown (declaration order of `DaeProblem`)
{
};
struct EqTag  ///< equation (residual row) in unknown order
{
};
struct LuPosTag  ///< position in the LU's symmetric permutation
{
};
struct BusTag  ///< bus position in the case's `bus_array`
{
};
struct BranchTag  ///< branch position in the case's `line_array`
{
};
struct GenTag  ///< generator position in the case's `generator_array`
{
};
struct DemandTag  ///< demand position in the case's `demand_array`
{
};
struct DeviceTag  ///< device position in `DaeProblem::devices()`
{
};
struct RootTag  ///< global zero-crossing function of `DaeProblem::roots`
{
};
struct NodeTag  ///< Chebyshev–Gauss–Lobatto node of a window (0 = start)
{
};

// ---- index, count and optional-index types -----------------------------

using VarIdx = Idx<VarTag>;
using EqIdx = Idx<EqTag>;
using LuPos = Idx<LuPosTag>;
using BusIdx = Idx<BusTag>;
using BranchIdx = Idx<BranchTag>;
using GenIdx = Idx<GenTag>;
using DemandIdx = Idx<DemandTag>;
using DeviceIdx = Idx<DeviceTag>;
using RootIdx = Idx<RootTag>;
using NodeIdx = Idx<NodeTag>;
/// Position of a value in the CSC value array (gtopt sparse_lu).
using CscSlot = sparse_lu::CscSlot;
/// Ordinal of a `PatternBuilder::add` (the key of the scatter map).
using EntryOrd = sparse_lu::EntryOrd;

using VarCount = Count<VarTag>;
using BusCount = Count<BusTag>;
using RootCount = Count<RootTag>;
using NodeCount = Count<NodeTag>;

using MaybeVar = MaybeIdx<VarTag>;
using MaybeBus = MaybeIdx<BusTag>;

// ---- containers ----------------------------------------------------------

template<class T>
using VarVector = IndexVector<VarIdx, T>;
template<class T>
using EqVector = IndexVector<EqIdx, T>;
template<class T>
using BusVector = IndexVector<BusIdx, T>;
template<class T>
using BranchVector = IndexVector<BranchIdx, T>;
template<class T>
using GenVector = IndexVector<GenIdx, T>;
template<class T>
using DeviceVector = IndexVector<DeviceIdx, T>;

// ---- bridges -------------------------------------------------------------

/// The equation owned by unknown `v` (same position, other domain).
[[nodiscard]] constexpr EqIdx eq_of(VarIdx v) noexcept
{
  return EqIdx {v.value_of()};
}
/// The unknown that owns equation `e`.
[[nodiscard]] constexpr VarIdx var_of_eq(EqIdx e) noexcept
{
  return VarIdx {e.value_of()};
}
/// An LU position as the row / column of gtopt's typed pattern builder
/// (the permutation is symmetric: row p and column p are the same
/// unknown).
[[nodiscard]] constexpr sparse_lu::LuRow lu_row(LuPos p) noexcept
{
  return sparse_lu::LuRow {p.value_of()};
}
[[nodiscard]] constexpr sparse_lu::LuCol lu_col(LuPos p) noexcept
{
  return sparse_lu::LuCol {p.value_of()};
}

// ---- typed access to the untyped solver vectors --------------------------
//
// The integrators hold z, z' and the residual as plain `std::span<double>`
// (unknown order).  These are the one place where a typed index reads
// them: the state by `VarIdx`, the residual by `EqIdx`.  Reading a
// residual with a `VarIdx` (or the state with an `EqIdx`) does not
// compile.

/// z[v] (state or derivative, unknown order).
[[nodiscard]] constexpr double at(std::span<const double> z, VarIdx v) noexcept
{
  assert(v.pos() < z.size());
  return z[v.pos()];
}
[[nodiscard]] constexpr double& at(std::span<double> z, VarIdx v) noexcept
{
  assert(v.pos() < z.size());
  return z[v.pos()];
}
/// phi[e] (residual, equation order).
[[nodiscard]] constexpr double& row(std::span<double> phi, EqIdx e) noexcept
{
  assert(e.pos() < phi.size());
  return phi[e.pos()];
}
[[nodiscard]] constexpr double row(std::span<const double> phi,
                                   EqIdx e) noexcept
{
  assert(e.pos() < phi.size());
  return phi[e.pos()];
}

}  // namespace gtopt::stab
