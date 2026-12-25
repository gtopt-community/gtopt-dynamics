// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * @file      param_resolver.hpp
 * @brief     ParamResolver: a record's CON names to their values, the
 *            runtime replacement of the compiled FieldDecl tables
 * @date      2026-12-11
 * @copyright Copyright (c) 2026 Marcelo Matus. Dual-licensed,
 *            see LICENSING.md
 *
 * A compiled `GraphDecl<P>` resolves `"k": "k"` through its
 * `std::span<const FieldDecl<P>>`: one compiled `double(*)(const P&)`
 * per CON name.  A model built at runtime has no such table; the loader
 * resolves every CON name against a `ParamResolver` instead, once per
 * record at case build (build-time work, like `compile_graph`).
 *
 * The per-family name→member maps are generated code: the source of the
 * CON names is `gtopt/scripts/gtopt_shared/dyn_schema.py` (the dyn.json
 * schema, single source since dyn.json v2).  Until that generator lands,
 * `SexsParamResolver` below is the hand-written pilot proving the
 * binding (the simplest record that reads CONs).
 */

#pragma once

#include <optional>
#include <span>
#include <string_view>

#include <gtopt_stability/dynamic.hpp>
#include <gtopt_stability/models/block_graph.hpp>

namespace gtopt::stab
{

/// One record's CON values by name (the runtime `FieldDecl<P>` table).
/// Unknown names return nullopt: the loader reports them as errors
/// naming the model and the CON.
class ParamResolver
{
public:
  ParamResolver() = default;
  ParamResolver(const ParamResolver&) = delete;
  ParamResolver& operator=(const ParamResolver&) = delete;
  ParamResolver(ParamResolver&&) = delete;
  ParamResolver& operator=(ParamResolver&&) = delete;
  virtual ~ParamResolver() = default;

  /// The value of the CON `name` of this record (nullopt: no such CON).
  [[nodiscard]] virtual std::optional<double> find(
      std::string_view name) const = 0;
};

/// Pilot resolver for the SEXS record (`Sexs`, dynamic.hpp): the
/// name→member map, hand-written.  Replaced by the generated maps per
/// family (names from gtopt/scripts/gtopt_shared/dyn_schema.py).
class SexsParamResolver final : public ParamResolver
{
public:
  explicit SexsParamResolver(const Sexs& record)
      : m_rec_(&record)
  {
  }

  [[nodiscard]] std::optional<double> find(std::string_view name) const override
  {
    if (name == "ta_tb") {
      return m_rec_->ta_tb;
    }
    if (name == "tb") {
      return m_rec_->tb;
    }
    if (name == "k") {
      return m_rec_->k;
    }
    if (name == "te") {
      return m_rec_->te;
    }
    if (name == "emin") {
      return m_rec_->emin;
    }
    if (name == "emax") {
      return m_rec_->emax;
    }
    return std::nullopt;
  }

private:
  const Sexs* m_rec_;
};

/// A record's CONs through the `FieldDecl<P>` table of its compiled
/// declaration (derived fields included): the resolver that binds a
/// models.json form of a compiled graph to the same record, so the two
/// compile to the same graph (the parity test, and the bundled library
/// on the records of a dyn.json).
template<class P>
class FieldTableResolver final : public ParamResolver
{
public:
  FieldTableResolver(std::span<const FieldDecl<P>> fields, const P& record)
      : m_fields_(fields)
      , m_rec_(&record)
  {
  }
  [[nodiscard]] std::optional<double> find(std::string_view name) const override
  {
    for (const auto& f : m_fields_) {
      if (f.name == name) {
        return f.get(*m_rec_);
      }
    }
    return std::nullopt;
  }

private:
  std::span<const FieldDecl<P>> m_fields_;
  const P* m_rec_;
};

}  // namespace gtopt::stab
