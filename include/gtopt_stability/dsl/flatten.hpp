// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      flatten.hpp
 * @brief     Macro / composite / frame expansion of DSL definitions into
 *            one flat equation system
 * @date      2026-12-06
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * A DSL model instance (an ElmDsl) is its block definition with every
 * composite diagram expanded, recursively:
 *
 *  - a `ref` element (BlkRef) instantiates its definition under the
 *    prefix `<parent>b<k>.`; the parent names listed by the ref
 *    (params, states, internals, upper / lower limits) are bound
 *    positionally to the child's `sParams`, `sStates`, `sIntern`,
 *    `sUpLimPar` / `sUpLimInp`, `sLowLimPar` / `sLowLimInp`;
 *  - summation points (`sum`, one sign per port), `mul`, `div` (port 0
 *    over the product of the others), `const`, `from` / `goto` tags
 *    become assignments;
 *  - a wire (`BlkSig`) is an assignment `sink = source`; the wire's name
 *    (without its "(k)" branch suffix) is also a variable of the parent,
 *    so the parent's equations (`inc(Se) = ...`) can read it;
 *  - the definition's own equations are copied with every identifier
 *    renamed into the instance.
 *
 * A frame instance (an ElmComp) expands each DSL slot this way under
 * `<slot>.`, binds the parameter values of its ElmDsl as constants,
 * wires the slots by the frame's signals (slot port names matched to
 * the model's input / output names), and records the machine / bus
 * signals it reads (`sources`) and drives (`sinks`) as endpoints.
 * A model input no signal reaches is *free*: a constant fixed at
 * initialisation (PowerFactory's references: `inc(usetp) = u`).
 *
 * Errors name the definition, the line and the construct.
 */

#pragma once

#include <expected>
#include <map>
#include <set>
#include <string>
#include <vector>

#include <gtopt_stability/dsl/ast.hpp>
#include <gtopt_stability/dsl/library.hpp>

namespace gtopt::stab::dsl
{

struct FlatStmt
{
  StmtKind kind {StmtKind::assign};
  std::string target {};  ///< flat variable name
  MaybeExpr expr {};
  Interval range {};
  std::string origin {};  ///< definition key (diagnostics)
  int line {0};
};

/// A signal of a machine / bus slot read or driven by the model.
struct Endpoint
{
  std::string var {};  ///< flat variable
  std::string slot {};  ///< frame slot name
  std::string element_class {};  ///< ElmSym, StaVmea, ...
  std::string signal {};  ///< PowerFactory signal name (ut, ve, pt, ...)
  std::optional<Uid> generator {};
  std::optional<Uid> bus {};
};

struct FlatModel
{
  std::string name {};
  Program prog {};  ///< expression pool (identifiers are flat names)
  std::vector<FlatStmt> stmts {};
  std::set<std::string> states {};  ///< declared states
  std::set<std::string> free_inputs {};  ///< model inputs left unconnected
  std::map<std::string, DslArray> arrays {};  ///< table parameters
  std::vector<Endpoint> sources {};
  std::vector<Endpoint> sinks {};
  std::map<std::string, std::string> units {};  ///< vardef, flat names
  std::vector<std::string> warnings {};
};

struct FlattenOptions
{
  /// Parameter-range violations (limits / limfix) are errors (default:
  /// warnings, as the corpus has vendor defaults outside their ranges).
  bool strict_ranges {false};
};

/// Expand one definition alone (tests, the corpus check): every input
/// is free, parameters stay symbolic unless `params` binds them.
[[nodiscard]] std::expected<FlatModel, DslError> flatten_model(
    const DslLibrarySet& lib,
    const DslBlockDef& def,
    const std::map<std::string, double>& params = {},
    const FlattenOptions& opts = {});

/// Expand a frame instance with the DSL model instances it holds.
[[nodiscard]] std::expected<FlatModel, DslError> flatten_frame(
    const DslLibrarySet& lib,
    const DslFrameInstance& frame,
    const std::vector<DslModelInstance>& models,
    const FlattenOptions& opts = {});

/// "Pg(1)" -> "Pg" (PowerFactory names the branches of one wire).
[[nodiscard]] std::string signal_base(std::string_view name);

}  // namespace gtopt::stab::dsl
