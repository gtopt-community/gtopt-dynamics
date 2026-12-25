// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/**
 * Lexer / parser of the PowerFactory DSL: one subcase per construct,
 * the error messages (model, line, construct), and the corpus: every
 * block definition of the VeraGrid DGS exports parses.
 */
#include <string>

#include <doctest/doctest.h>
#include <gtopt_stability/dsl/library.hpp>
#include <gtopt_stability/dsl/parser.hpp>

#include "error_of.hpp"
#include "test_helpers.hpp"

using namespace gtopt::stab::dsl;

namespace
{

Program parse_ok(std::string_view text)
{
  auto p = parse_program_text("t", text);
  if (!p) {
    FAIL(p.error().str());
  }
  return std::move(*p);
}

std::string expr_text(std::string_view text)
{
  Program p;
  auto e = parse_expression(p, "t", text, 1);
  if (!e) {
    return "ERROR: " + e.error().str();
  }
  return p.render(*e);
}

}  // namespace

TEST_CASE("DSL parser: statement forms")  // NOLINT
{
  SUBCASE("derivative and assignment")
  {
    const auto p = parse_ok("x.=(yi-x)/T\nyo = x");
    REQUIRE(p.stmts.size() == 2);
    CHECK(p.stmts[0].kind == StmtKind::deriv);
    CHECK(p.stmts[0].target == "x");
    CHECK(p.render(p.stmts[0].expr.value()) == "((yi-x)/T)");
    CHECK(p.stmts[1].kind == StmtKind::assign);
    CHECK(p.stmts[1].line == 2);
  }
  SUBCASE("derivative with blanks: x2. = ...")
  {
    const auto p = parse_ok("x2. = select(freeze,0,dx2)");
    REQUIRE(p.stmts.size() == 1);
    CHECK(p.stmts[0].kind == StmtKind::deriv);
    CHECK(p.stmts[0].target == "x2");
  }
  SUBCASE("initialisation family")
  {
    const auto p = parse_ok(
        "inc(xr) = u\ninc0(fe)=0\nincfix(a)=1\nloopinc(b)=2\nnewtoninc(c)=3");
    REQUIRE(p.stmts.size() == 5);
    CHECK(p.stmts[0].kind == StmtKind::inc);
    CHECK(p.stmts[1].kind == StmtKind::inc0);
    CHECK(p.stmts[2].kind == StmtKind::incfix);
    CHECK(p.stmts[3].kind == StmtKind::loopinc);
    CHECK(p.stmts[4].kind == StmtKind::newtoninc);
    CHECK(p.stmts[4].target == "c");
  }
  SUBCASE("limits and limfix ranges")
  {
    const auto p = parse_ok(
        "limits(T)=[0,)\nlimits(Ta)=(0,)\nlimfix(Iqrmin) = (,0)\n"
        "limfix(Te) = (0.0,0.02]\nlimits(a,b)=[-1,1]");
    REQUIRE(p.stmts.size() == 6);
    CHECK(p.stmts[0].range.lo.value_or(-1) == doctest::Approx(0.0));
    CHECK(p.stmts[0].range.lo_closed);
    CHECK_FALSE(p.stmts[0].range.hi.has_value());
    CHECK_FALSE(p.stmts[1].range.lo_closed);
    CHECK(p.stmts[2].kind == StmtKind::limfix);
    CHECK_FALSE(p.stmts[2].range.lo.has_value());
    CHECK(p.stmts[2].range.hi.value_or(1) == doctest::Approx(0.0));
    CHECK(p.stmts[3].range.hi_closed);
    CHECK(p.stmts[3].range.hi.value_or(0) == doctest::Approx(0.02));
    CHECK(p.stmts[4].target == "a");
    CHECK(p.stmts[5].target == "b");
    CHECK(p.stmts[5].range.lo.value_or(0) == doctest::Approx(-1.0));
  }
  SUBCASE("vardef with unit and description")
  {
    const auto p =
        parse_ok("vardef(Ka)       ='pu';'Controller Gain'\nvardef(x)='s'");
    REQUIRE(p.stmts.size() == 2);
    CHECK(p.stmts[0].kind == StmtKind::vardef);
    CHECK(p.stmts[0].unit == "pu");
    CHECK(p.stmts[0].description == "Controller Gain");
    CHECK(p.stmts[1].description.empty());
  }
  SUBCASE("output and event are kept")
  {
    const auto p = parse_ok(
        "output(y_min>y_max, 'Lower limit larger than upper limit')\n"
        "event(1,trg,'name=x value=1')");
    REQUIRE(p.stmts.size() == 2);
    CHECK(p.stmts[0].kind == StmtKind::output);
    CHECK(p.stmts[1].kind == StmtKind::event);
  }
  SUBCASE("comments, blank rows and continuations")
  {
    const auto p = parse_ok(
        "! a comment\n\n"
        "dx3 = selfix(QFlag < 0.5,0,\n"
        "&select(x3>=ymax, 1,\n"
        "&select(freeze, 0, 2)))   ! trailing comment\n"
        "yo=x  !x");
    REQUIRE(p.stmts.size() == 2);
    CHECK(p.stmts[0].line == 3);
    CHECK(p.render(p.stmts[0].expr.value())
          == "selfix((QFlag<0.5),0,select((x3>=ymax),1,select(freeze,0,2)))");
    CHECK(p.stmts[1].line == 6);
  }
}

TEST_CASE("DSL parser: expressions")  // NOLINT
{
  CHECK(expr_text("a+b*c") == "(a+(b*c))");
  CHECK(expr_text("-a^2") == "(-(a^2))");
  CHECK(expr_text("a^b^c") == "(a^(b^c))");
  CHECK(expr_text("a-b-c") == "((a-b)-c)");
  CHECK(expr_text("1e-3*x") == "(0.001*x)");
  CHECK(expr_text(".5+x") == "(0.5+x)");
  CHECK(expr_text("a<b .and. c>=d .or. .not. e")
        == "(((a<b).and.(c>=d)).or.(.not.e))");
  CHECK(expr_text("{freeze>=1}") == "(freeze>=1)");
  CHECK(expr_text("db1=0 .and. db2=0") == "((db1=0).and.(db2=0))");
  CHECK(expr_text("pflag<>PFlag") == "(pflag<>PFlag)");
  CHECK(expr_text("T>0.and.x") == "((T>0).and.x)");
  CHECK(expr_text("Lim(x,A,B)") == "lim(x,A,B)");
  CHECK(expr_text("time()-t0") == "(time()-t0)");
  CHECK(expr_text("x.+1") == "(x.+1)");
  CHECK(expr_text("picdro(.not.{yi1 .or. yi2},0,0)")
        == "picdro((.not.(yi1.or.yi2)),0,0)");
  CHECK(expr_text("a ** 2") == "(a^2)");
}

TEST_CASE("DSL parser: errors name model, line and construct")  // NOLINT
{
  auto bad = [](std::string_view text) -> DslError
  {
    auto p = parse_program_text("avr_X", text);
    REQUIRE_FALSE(p.has_value());
    return p.error();
  };
  SUBCASE("unbalanced parenthesis")
  {
    const auto e = bad("yo = 1\nyo=(a+b");
    CHECK(e.model == "avr_X");
    CHECK(e.line == 2);
    CHECK(e.construct == "<end of statement>");
  }
  SUBCASE("unknown character")
  {
    const auto e = bad("yo = a # b");
    CHECK(e.construct == "#");
    CHECK(e.message == "unexpected character");
  }
  SUBCASE("statement form")
  {
    const auto e = bad("3 = a");
    CHECK(e.message.find("statement") != std::string::npos);
    CHECK(bad("yo == a").message == "statement form not recognised");
  }
  SUBCASE("chained comparison")
  {
    CHECK(bad("yo = a < b < c").message == "chained comparison (use .and.)");
  }
  SUBCASE("continuation without a statement")
  {
    CHECK(bad("& a+b").construct == "&");
  }
  SUBCASE("non-numeric range bound")
  {
    const auto e = bad("limits(T)=[a,)");
    CHECK(e.construct == "a");
  }
  SUBCASE("unterminated string")
  {
    CHECK(bad("vardef(a)='pu").message == "unterminated string");
  }
  SUBCASE("message format")
  {
    const auto e = bad("yo = a # b");
    CHECK(e.str() == "DSL model 'avr_X' line 1: unexpected character [#]");
  }
}

TEST_CASE("DSL library: merge and lookup")  // NOLINT
{
  DslBlockDef a {.name = "K", .version = "v1", .kind = "primitive"};
  a.equations = {"yo=K*yi"};
  DslBlockDef b = a;
  b.provenance = DslDefProvenance {.source_file = "other.dgs"};
  DslLibrarySet set;
  REQUIRE(set.add(DslLibrary {.name = "l1", .block_def_array = {a}}));
  SUBCASE("same key, same content (provenance differs): accepted")
  {
    CHECK(set.add(DslLibrary {.name = "l2", .block_def_array = {b}}));
    CHECK(set.defs().size() == 1);
  }
  SUBCASE("same key, different content: fails loudly")
  {
    b.equations = {"yo=2*K*yi"};
    auto r = set.add(DslLibrary {.name = "l2", .block_def_array = {b}});
    REQUIRE_FALSE(r.has_value());
    CHECK(r.error().find("K@v1") != std::string::npos);
    CHECK(r.error().find("l2") != std::string::npos);
  }
  SUBCASE("lookup by name, by name@version, ambiguity")
  {
    CHECK(set.find("K").has_value());
    CHECK(set.find_ref("K@v1").has_value());
    CHECK_FALSE(set.find("K", "v2").has_value());
    b.version = "v2";
    REQUIRE(set.add(DslLibrary {.block_def_array = {b}}));
    CHECK_FALSE(set.find("K").has_value());
    CHECK(set.find("K", "v2").has_value());
  }
}
