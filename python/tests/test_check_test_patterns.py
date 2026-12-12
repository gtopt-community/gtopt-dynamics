# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""tools/check_test_patterns.py: unwraps in lazily built doctest messages."""

# pylint: disable=missing-function-docstring
from __future__ import annotations

import importlib.util
import sys
from pathlib import Path
from types import ModuleType

import pytest

REPO = Path(__file__).resolve().parents[2]


def _load() -> ModuleType:
    path = REPO / "tools" / "check_test_patterns.py"
    spec = importlib.util.spec_from_file_location("check_test_patterns", path)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return mod


ctp = _load()


def lines_of(src: str) -> list[int]:
    return [f.line for f in ctp.scan_source(Path("t.cpp"), src)]


@pytest.mark.parametrize(
    "src",
    [
        "REQUIRE_MESSAGE(x.has_value(), x.error());",
        "CHECK_MESSAGE(ok, x.value());",
        "WARN_FALSE_MESSAGE(bad, p->error());",
        "CHECK_FALSE_MESSAGE(\n  bad,\n  std::string {x.error()});",
        'REQUIRE_MESSAGE(x, "why: " << *opt);',
        "INFO(r.error());",
        "UNSCOPED_INFO(a, *b);",
        "CAPTURE(*it);",
        "CHECK_MESSAGE(p.empty(), p.front());",
        "INFO(v->back());",
    ],
)
def test_flagged(src: str) -> None:
    assert lines_of(src)


@pytest.mark.parametrize(
    "src",
    [
        "REQUIRE_MESSAGE(x.has_value(), error_of(x));",
        # the condition is evaluated eagerly: an unwrap there is not lazy
        'CHECK_MESSAGE(x.error().contains("a"), error_of(x));',
        "REQUIRE(x.value() == 2);",
        "CHECK_MESSAGE(a * b > 0, msg);",
        # in a comment or a string
        "CHECK_MESSAGE(ok, msg);  // not x.error()",
        'CHECK_MESSAGE(ok, "x.error() *p");',
        'CHECK_MESSAGE(ok, R"(x.error())");',
        "/* INFO(x.error()); */",
        # immediate messages follow ordinary control flow
        "if (!x) { MESSAGE(x.error()); }",
        # exemption on the line above or on the macro's own lines
        "// check_test_patterns: ok\nCHECK_MESSAGE(ok, (*sim)->name());",
        "CHECK_MESSAGE(ok, (*sim)->name());  // check_test_patterns: ok",
    ],
)
def test_clean(src: str) -> None:
    assert not lines_of(src)


def test_line_number_and_text() -> None:
    src = "int a = 1'000;\nchar c = '\"';\n\nREQUIRE_MESSAGE(\n  ok,\n  x.error());\n"
    found = list(ctp.scan_source(Path("t.cpp"), src))
    assert [f.line for f in found] == [6]
    assert found[0].text == "x.error()"
    assert "t.cpp:6:" in str(found[0])


def test_main(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    good = tmp_path / "good.cpp"
    good.write_text("REQUIRE_MESSAGE(x, error_of(x));\n", encoding="utf-8")
    assert ctp.main([str(tmp_path)]) == 0
    (tmp_path / "sub").mkdir()
    bad = tmp_path / "sub" / "bad.hpp"
    bad.write_text("\nINFO(x.value());\n", encoding="utf-8")
    assert ctp.main([str(tmp_path)]) == 1
    assert f"{bad}:2:" in capsys.readouterr().out
    assert ctp.main([str(good)]) == 0
    assert ctp.main([str(tmp_path / "missing.cpp")]) == 2


def test_repo_tests_clean() -> None:
    """The shipped test sources carry no such unwrap."""
    assert ctp.main([str(REPO / "test" / "source")]) == 0
