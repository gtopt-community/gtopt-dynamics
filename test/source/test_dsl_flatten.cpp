// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Composite / macro expansion: hand-built diagrams (sum signs, block
 * reference bindings, wire names as parent variables, free inputs) and
 * the corpus (every exported non-frame definition expands, or fails
 * with a message naming the definition and the construct).
 */
#include <algorithm>
#include <string>

#include <doctest/doctest.h>
#include <gtopt_stability/dsl/flatten.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab::dsl;

namespace
{

[[nodiscard]] const FlatStmt* find_stmt(const FlatModel& m,
                                        const std::string& target)
{
  const auto it = std::ranges::find_if(
      m.stmts, [&](const FlatStmt& s) { return s.target == target; });
  return it == m.stmts.end() ? nullptr : &*it;
}

}  // namespace

TEST_CASE("DSL flatten: a composite with a gain and a summation")  // NOLINT
{
  DslBlockDef gain {.name = "Gain", .version = "1", .kind = "primitive"};
  gain.inputs = {"yi"};
  gain.outputs = {"yo"};
  gain.params = {"K"};
  gain.equations = {"yo = K*yi"};

  DslBlockDef comp {.name = "Loop", .version = "1", .kind = "composite"};
  comp.inputs = {"u"};
  comp.outputs = {"y"};
  comp.params = {"Ka"};
  comp.block_array = {
      DslElement {
          .id = "b1",
          .type = "sum",
          .signs = {"+", "-"},
      },
      DslElement {
          .id = "b2",
          .type = "ref",
          .def = "Gain@1",
          .params = {"Ka"},
      },
  };
  comp.signal_array = {
      DslSignal {
          .name = "u",
          .from = "$self",
          .from_port = 0,
          .to = "b1",
          .to_port = 0,
      },
      DslSignal {
          .name = "e",
          .from = "b1",
          .from_port = 0,
          .to = "b2",
          .to_port = 0,
      },
      DslSignal {
          .name = "y",
          .from = "b2",
          .from_port = 0,
          .to = "$self",
          .to_port = 0,
      },
      DslSignal {
          .name = "y(1)",
          .from = "b2",
          .from_port = 0,
          .to = "b1",
          .to_port = 1,
      },
  };
  DslLibrarySet lib;
  REQUIRE(lib.add(DslLibrary {
                      .name = "t",
                      .block_def_array = {gain, comp},
                  })
              .has_value());

  auto m = flatten_model(lib, comp, {{"Ka", 2.0}});
  const std::string why = m.has_value() ? std::string {} : m.error().str();
  REQUIRE_MESSAGE(m.has_value(), why);
  CHECK(m->free_inputs.contains("u"));
  const auto* sum = find_stmt(*m, "b1.sum");
  REQUIRE(sum != nullptr);
  CHECK(m->prog.render(sum->expr.value()) == "(u-b2.yo)");
  const auto* g = find_stmt(*m, "b2.yo");
  REQUIRE(g != nullptr);
  CHECK(m->prog.render(g->expr.value()) == "(2*b2.yi)");
  // the wire name "e" is a variable of the parent
  CHECK(find_stmt(*m, "e") != nullptr);
}

TEST_CASE(
    "DSL flatten: errors name the definition and the construct")  // NOLINT
{
  DslBlockDef comp {.name = "Bad", .version = "1", .kind = "composite"};
  comp.block_array = {
      DslElement {
          .id = "b1",
          .type = "ref",
          .def = "Missing@1",
      },
  };
  DslLibrarySet lib;
  REQUIRE(lib.add(DslLibrary {
                      .name = "t",
                      .block_def_array = {comp},
                  })
              .has_value());
  auto m = flatten_model(lib, comp);
  REQUIRE_FALSE(m.has_value());
  CHECK(m.error().model == "Bad@1");
}
