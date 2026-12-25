# SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
"""Read the Modelica subset of OpenIPSL test models, flatten one model.

Enough of Modelica to flatten the hand-written cross-validation wrappers
(``cases/openipsl_*/reference/*.mo``) and the OpenIPSL tests they extend:
``within``, (nested) classes, ``extends`` with modifiers, component
declarations with (nested / ``redeclare``) modifiers, model parameters,
``connect`` equations.  Annotations, algorithms and other equations are
skipped.  Expressions are evaluated by a small safe evaluator (numbers,
arithmetic, ``if``, ``Complex``, a few math functions, references to
parameters).  Nothing is executed.

:func:`flatten` gives components with their evaluated parameters (the
explicit modifiers and, separately, the effective value of every class
parameter that evaluates) and the connections: what
:mod:`._compare_model` compares with an exported model.
"""

# A recursive-descent parser and evaluator: one method per grammar rule.
# pylint: disable=too-many-branches,too-many-statements,too-many-return-statements
# pylint: disable=too-many-public-methods,too-many-locals,too-many-lines
# pylint: disable=missing-function-docstring  # parser methods: one per rule
from __future__ import annotations

import contextlib
import math
import re
from collections.abc import Callable
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

# ---------------------------------------------------------------------------
# tokens

_TOKEN = re.compile(
    r"""
    (?P<ws>\s+)
  | (?P<lcomment>//[^\n]*)
  | (?P<bcomment>/\*.*?\*/)
  | (?P<string>"(?:\\.|[^"\\])*")
  | (?P<number>(?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?)
  | (?P<name>[A-Za-z_][A-Za-z0-9_]*|'(?:\\.|[^'\\])*')
  | (?P<op><>|<=|>=|==|:=|\.\^|\.\*|\./|\.\+|\.-|[-+*/^=(){}\[\],;.:<>])
    """,
    re.VERBOSE | re.DOTALL,
)


class ParseError(ValueError):
    """Text outside the supported subset."""


@dataclass(frozen=True)
class Tok:
    """A token."""

    kind: str
    text: str
    pos: int


def tokenize(text: str) -> list[Tok]:
    """The tokens of *text* (comments and blanks dropped)."""
    out: list[Tok] = []
    pos = 0
    while pos < len(text):
        m = _TOKEN.match(text, pos)
        if not m:
            raise ParseError(f"unexpected character {text[pos]!r} at {pos}")
        kind = m.lastgroup or ""
        if kind not in ("ws", "lcomment", "bcomment"):
            out.append(Tok(kind, m.group(), pos))
        pos = m.end()
    out.append(Tok("eof", "", pos))
    return out


# ---------------------------------------------------------------------------
# AST

Expr = (
    Any  # ("num", v) | ("str", s) | ("bool", b) | ("name", n) | ("call", f, args, kw)
)
#            | ("bin", op, a, b) | ("neg", a) | ("not", a) | ("if", [(c, v)], e)
#            | ("array", [items])


@dataclass
class Mod:
    """A modification: ``= value`` and / or nested ``(sub, ...)``."""

    value: Expr | None = None
    sub: dict[str, Mod] = field(default_factory=dict)
    redeclare: str | None = None  # the class of a redeclaration


def merge_mod(base: Mod, top: Mod) -> Mod:
    """*top* applied over *base* (outer modifications win)."""
    out = Mod(
        value=top.value if top.value is not None else base.value,
        sub=dict(base.sub),
        redeclare=top.redeclare or base.redeclare,
    )
    for k, m in top.sub.items():
        out.sub[k] = merge_mod(out.sub[k], m) if k in out.sub else m
    return out


@dataclass
class Decl:
    """A component or parameter declaration."""

    cls: str
    name: str
    mod: Mod
    prefixes: frozenset[str]
    condition: Expr | None = None

    @property
    def is_parameter(self) -> bool:
        """A parameter / constant (not a component)."""
        return bool(self.prefixes & {"parameter", "constant"})


@dataclass
class ClassDef:
    """A parsed class."""

    name: str  # qualified
    kind: str
    extends: list[tuple[str, Mod]] = field(default_factory=list)
    decls: list[Decl] = field(default_factory=list)
    connects: list[tuple[str, str]] = field(default_factory=list)
    imports: dict[str, str] = field(default_factory=dict)  # alias -> name


class _Parser:
    def __init__(self, toks: list[Tok]) -> None:
        self.t = toks
        self.i = 0

    # -- helpers
    @property
    def cur(self) -> Tok:
        return self.t[self.i]

    def peek(self, k: int = 1) -> Tok:
        return self.t[min(self.i + k, len(self.t) - 1)]

    def at(self, *texts: str) -> bool:
        return self.cur.text in texts and self.cur.kind in ("op", "name")

    def eat(self, text: str) -> Tok:
        if self.cur.text != text:
            raise ParseError(
                f"expected {text!r}, got {self.cur.text!r} at {self.cur.pos}"
            )
        tok = self.cur
        self.i += 1
        return tok

    def opt(self, text: str) -> bool:
        if self.cur.text == text and self.cur.kind in ("op", "name"):
            self.i += 1
            return True
        return False

    def name(self) -> str:
        if self.cur.kind != "name":
            raise ParseError(
                f"expected a name, got {self.cur.text!r} at {self.cur.pos}"
            )
        parts = [self.cur.text]
        self.i += 1
        while self.cur.text == "." and self.peek().kind == "name":
            self.i += 1
            parts.append(self.cur.text)
            self.i += 1
        return ".".join(parts)

    def skip_balanced(self) -> None:
        """Skip a parenthesised / braced group starting at the current token."""
        depth = 0
        while True:
            tx = self.cur.text
            if self.cur.kind == "eof":
                raise ParseError("unbalanced brackets")
            if tx in ("(", "{", "["):
                depth += 1
            elif tx in (")", "}", "]"):
                depth -= 1
            self.i += 1
            if depth == 0:
                return

    def skip_to_semicolon(self) -> None:
        while not self.at(";"):
            if self.at("(", "{", "["):
                self.skip_balanced()
            elif self.cur.kind == "eof":
                raise ParseError("missing ';'")
            else:
                self.i += 1
        self.eat(";")

    def comments(self) -> None:
        while self.cur.kind == "string":
            self.i += 1
            while self.at("+") and self.peek().kind == "string":
                self.i += 2

    def annotation(self) -> None:
        if self.opt("annotation"):
            self.skip_balanced()

    # -- expressions
    def expr(self) -> Expr:
        if self.opt("if"):
            branches = [(self.expr(), None)]
            self.eat("then")
            branches[0] = (branches[0][0], self.expr())
            while self.opt("elseif"):
                c = self.expr()
                self.eat("then")
                branches.append((c, self.expr()))
            self.eat("else")
            return ("if", branches, self.expr())
        return self.or_()

    def or_(self) -> Expr:
        a = self.and_()
        while self.opt("or"):
            a = ("bin", "or", a, self.and_())
        return a

    def and_(self) -> Expr:
        a = self.not_()
        while self.opt("and"):
            a = ("bin", "and", a, self.not_())
        return a

    def not_(self) -> Expr:
        if self.opt("not"):
            return ("not", self.not_())
        return self.rel()

    def rel(self) -> Expr:
        a = self.arith()
        if self.at("<", "<=", ">", ">=", "==", "<>"):
            op = self.cur.text
            self.i += 1
            a = ("bin", op, a, self.arith())
        return a

    def arith(self) -> Expr:
        if self.at("-", "+"):
            neg = self.cur.text == "-"
            self.i += 1
            a = self.term()
            a = ("neg", a) if neg else a
        else:
            a = self.term()
        while self.at("+", "-", ".+", ".-"):
            op = self.cur.text.lstrip(".")
            self.i += 1
            a = ("bin", op, a, self.term())
        return a

    def term(self) -> Expr:
        a = self.factor()
        while self.at("*", "/", ".*", "./"):
            op = self.cur.text.lstrip(".")
            self.i += 1
            a = ("bin", op, a, self.factor())
        return a

    def factor(self) -> Expr:
        a = self.primary()
        if self.at("^", ".^"):
            self.i += 1
            b = self.primary() if not self.at("-") else self.arith()
            a = ("bin", "^", a, b)
        return a

    def primary(self) -> Expr:
        tok = self.cur
        if tok.kind == "number":
            self.i += 1
            return ("num", float(tok.text))
        if tok.kind == "string":
            self.i += 1
            return ("str", tok.text[1:-1])
        if tok.text == "(":
            self.i += 1
            e = self.expr()
            while self.opt(","):  # output tuple: keep the first
                self.expr()
            self.eat(")")
            return e
        if tok.text == "[":
            self.skip_balanced()
            return ("array", [])
        if tok.text == "{":
            self.i += 1
            items = []
            if not self.at("}"):
                items.append(self.expr())
                while self.opt(","):
                    items.append(self.expr())
            self.eat("}")
            return ("array", items)
        if tok.kind == "name":
            if tok.text in ("true", "false"):
                self.i += 1
                return ("bool", tok.text == "true")
            n = self.name()
            if self.at("["):
                self.skip_balanced()
            if self.at("("):
                self.i += 1
                args: list[Expr] = []
                kw: dict[str, Expr] = {}
                while not self.at(")"):
                    if self.cur.kind == "name" and self.peek().text == "=":
                        k = self.cur.text
                        self.i += 2
                        kw[k] = self.expr()
                    else:
                        args.append(self.expr())
                    if not self.opt(","):
                        break
                self.eat(")")
                return ("call", n, args, kw)
            return ("name", n)
        raise ParseError(f"unexpected {tok.text!r} at {tok.pos}")

    # -- modifications
    def modification(self) -> Mod:
        mod = Mod()
        if self.at("("):
            mod.sub = self.class_mod()
        if self.opt("=") or self.opt(":="):
            mod.value = self.expr()
        return mod

    def class_mod(self) -> dict[str, Mod]:
        self.eat("(")
        out: dict[str, Mod] = {}
        while not self.at(")"):
            while self.at("each", "final"):
                self.i += 1
            if self.opt("redeclare"):
                while self.at("replaceable", "final", "each"):
                    self.i += 1
                if self.at("model", "block", "record", "package", "function"):
                    self.i += 1
                cls = self.name()
                nm = self.cur.text
                self.i += 1
                m = self.modification()
                m.redeclare = cls
                self.comments()
                if self.at("constrainedby"):
                    self.i += 1
                    self.name()
                    if self.at("("):
                        self.skip_balanced()
                out[nm] = merge_mod(out[nm], m) if nm in out else m
            else:
                path = self.name()
                m = self.modification()
                self.comments()
                parts = path.split(".")
                for p in reversed(parts[1:]):
                    m = Mod(sub={p: m})
                key = parts[0]
                out[key] = merge_mod(out[key], m) if key in out else m
            if not self.opt(","):
                break
        self.eat(")")
        return out

    # -- classes
    def stored_definition(self, within: str = "") -> list[ClassDef]:
        if self.opt("within"):
            within = "" if self.at(";") else self.name()
            self.eat(";")
        out: list[ClassDef] = []
        while self.cur.kind != "eof":
            out += self.class_def(within)
            self.opt(";")
        return out

    _CLASS_KW = (
        "model",
        "package",
        "block",
        "record",
        "connector",
        "function",
        "type",
        "class",
    )

    def class_def(self, scope: str) -> list[ClassDef]:
        while self.at(
            "partial",
            "encapsulated",
            "final",
            "expandable",
            "operator",
            "pure",
            "impure",
            "replaceable",
            "redeclare",
        ):
            self.i += 1
        if not self.at(*self._CLASS_KW):
            raise ParseError(
                f"expected a class, got {self.cur.text!r} at {self.cur.pos}"
            )
        kind = self.cur.text
        self.i += 1
        if self.at("record", "function"):
            self.i += 1
        name = self.cur.text
        self.i += 1
        qual = f"{scope}.{name}" if scope else name
        cd = ClassDef(qual, kind)
        out = [cd]
        if self.opt("="):  # short class definition
            if self.at("enumeration"):
                self.i += 1
                self.skip_balanced()
                self.comments()
                self.annotation()
                return out
            while self.at("input", "output", "flow", "stream"):
                self.i += 1
            base = self.name()
            if self.at("["):
                self.skip_balanced()
            mod = Mod(sub=self.class_mod()) if self.at("(") else Mod()
            cd.extends.append((base, mod))
            self.comments()
            if self.opt("constrainedby"):
                self.name()
                if self.at("("):
                    self.skip_balanced()
                self.comments()
            self.annotation()
            return out
        self.comments()
        section = "public"
        while not (self.at("end") and self.peek().text == name):
            if self.cur.kind == "eof":
                raise ParseError(f"class {name} not closed")
            if self.at("equation", "algorithm"):
                section = self.cur.text
                self.i += 1
                if self.at("equation") or self.at("algorithm"):
                    continue
                continue
            if self.at("initial") and self.peek().text in ("equation", "algorithm"):
                section = "initial"
                self.i += 2
                continue
            if self.at("public", "protected"):
                section = "public"
                self.i += 1
                continue
            if self.at("annotation"):
                self.annotation()
                self.eat(";")
                continue
            if section in ("equation",):
                if self.at("connect"):
                    self.i += 1
                    self.eat("(")
                    a = self.name()
                    if self.at("["):
                        self.skip_balanced()
                    self.eat(",")
                    b = self.name()
                    if self.at("["):
                        self.skip_balanced()
                    self.eat(")")
                    self.comments()
                    self.annotation()
                    self.eat(";")
                    cd.connects.append((a, b))
                else:
                    self._skip_statement()
                continue
            if section in ("algorithm", "initial"):
                self._skip_statement()
                continue
            # declarations
            if self.at("import"):
                self.i += 1
                if self.cur.kind == "name" and self.peek().text == "=":
                    alias = self.cur.text
                    self.i += 2
                    cd.imports[alias] = self.name()
                else:
                    full = self.name()
                    cd.imports[full.rsplit(".", 1)[-1]] = full
                    if self.at(".", ".*"):
                        self.skip_to_semicolon()
                        continue
                self.comments()
                self.eat(";")
                continue
            if self.at("extends"):
                self.i += 1
                base = self.name()
                mod = Mod(sub=self.class_mod()) if self.at("(") else Mod()
                self.annotation()
                self.eat(";")
                cd.extends.append((base, mod))
                continue
            save = self.i
            prefixes = set()
            while self.at(
                "parameter",
                "constant",
                "final",
                "inner",
                "outer",
                "replaceable",
                "input",
                "output",
                "flow",
                "stream",
                "discrete",
                "redeclare",
                "each",
            ):
                prefixes.add(self.cur.text)
                self.i += 1
            if self.at(*self._CLASS_KW) or self.at("partial", "encapsulated"):
                self.i = save
                while self.at("replaceable", "redeclare", "final", "inner", "outer"):
                    self.i += 1
                out += self.class_def(qual)
                self.eat(";")
                continue
            typ = self.name()
            if self.at("["):
                self.skip_balanced()
            while True:
                cname = self.cur.text
                self.i += 1
                if self.at("["):
                    self.skip_balanced()
                mod = self.modification()
                cond = None
                if self.opt("if"):
                    cond = self.expr()
                self.comments()
                if self.at("constrainedby"):
                    self.i += 1
                    self.name()
                    if self.at("("):
                        self.skip_balanced()
                    self.comments()
                self.annotation()
                cd.decls.append(Decl(typ, cname, mod, frozenset(prefixes), cond))
                if not self.opt(","):
                    break
            self.eat(";")
        self.eat("end")
        self.i += 1
        return out

    def _skip_statement(self) -> None:
        """Skip one equation / algorithm statement (structured ones whole)."""
        depth = 0
        first = True
        while True:
            tok = self.cur
            if tok.kind == "eof":
                return
            prev = self.t[self.i - 1].text if self.i else ";"
            if (
                tok.kind == "name"
                and tok.text in ("if", "for", "when", "while")
                and (first or (depth > 0 and prev in (";", "then", "else", "loop")))
            ):
                depth += 1
            first = False
            if tok.text == "end" and self.peek().text in ("if", "for", "when", "while"):
                depth -= 1
                self.i += 2
                if depth <= 0:
                    self.opt(";")
                    return
                continue
            if tok.text in ("(", "{", "["):
                self.skip_balanced()
                continue
            self.i += 1
            if tok.text == ";" and depth <= 0:
                return


def parse_text(text: str, within: str = "") -> list[ClassDef]:
    """The classes of one ``.mo`` text (nested ones too, qualified)."""
    return _Parser(tokenize(text)).stored_definition(within)


def parse_expr(text: str) -> Expr:
    """One expression."""
    p = _Parser(tokenize(text))
    e = p.expr()
    if p.cur.kind != "eof":
        raise ParseError(f"trailing text {p.cur.text!r}")
    return e


# ---------------------------------------------------------------------------
# evaluation

CONSTANTS = {
    "pi": math.pi,
    "e": math.e,
    "eps": 1e-15,
    "inf": 1e60,
    "small": 1e-60,
    "Modelica.Constants.pi": math.pi,
    "Modelica.Constants.eps": 1e-15,
    "Modelica.Constants.inf": 1e60,
    "Modelica.Constants.small": 1e-60,
    "Modelica.Constants.e": math.e,
    "Modelica.ComplexMath.j": complex(0.0, 1.0),
    "j": complex(0.0, 1.0),
}

_FUNCS: dict[str, Callable[..., Any]] = {
    "sqrt": math.sqrt,
    "abs": abs,
    "sin": math.sin,
    "cos": math.cos,
    "tan": math.tan,
    "atan": math.atan,
    "atan2": math.atan2,
    "exp": math.exp,
    "log": math.log,
    "max": max,
    "min": min,
    "integer": int,
    "Integer": int,
    "noEvent": lambda x: x,
    "conj": lambda z: complex(z).conjugate(),
    "real": lambda z: complex(z).real,
    "imag": lambda z: complex(z).imag,
    "arg": lambda z: math.atan2(complex(z).imag, complex(z).real),
}


class EvalError(ValueError):
    """An expression does not evaluate (unknown name or function)."""


def evaluate(e: Expr, lookup: Callable[[str], Any]) -> Any:
    """The value of *e*; names through *lookup* (raises :class:`EvalError`)."""
    tag = e[0]
    if tag in ("num", "str", "bool"):
        return e[1]
    if tag == "name":
        if e[1].startswith("Modelica.") and e[1] in CONSTANTS:
            return CONSTANTS[e[1]]
        try:
            return lookup(e[1])
        except KeyError as exc:
            raise EvalError(f"unknown name {e[1]}") from exc
    if tag == "neg":
        return -evaluate(e[1], lookup)
    if tag == "not":
        return not evaluate(e[1], lookup)
    if tag == "array":
        return [evaluate(x, lookup) for x in e[1]]
    if tag == "if":
        for c, v in e[1]:
            if evaluate(c, lookup):
                return evaluate(v, lookup)
        return evaluate(e[2], lookup)
    if tag == "bin":
        op = e[1]
        a = evaluate(e[2], lookup)
        if op == "and":
            return bool(a) and bool(evaluate(e[3], lookup))
        if op == "or":
            return bool(a) or bool(evaluate(e[3], lookup))
        b = evaluate(e[3], lookup)
        try:
            return {
                "+": lambda: a + b,
                "-": lambda: a - b,
                "*": lambda: a * b,
                "/": lambda: a / b,
                "^": lambda: a**b,
                "<": lambda: a < b,
                "<=": lambda: a <= b,
                ">": lambda: a > b,
                ">=": lambda: a >= b,
                "==": lambda: a == b,
                "<>": lambda: a != b,
            }[op]()
        except (ZeroDivisionError, TypeError, OverflowError) as exc:
            raise EvalError(str(exc)) from exc
    if tag == "call":
        fn = e[1].rsplit(".", 1)[-1] if e[1].startswith(("Modelica.", "C.")) else e[1]
        args = [evaluate(a, lookup) for a in e[2]]
        kw = {k: evaluate(v, lookup) for k, v in e[3].items()}
        if fn == "Complex":
            re_ = kw.get("re", args[0] if args else 0.0)
            im_ = kw.get("im", args[1] if len(args) > 1 else 0.0)
            return complex(float(re_), float(im_))
        if fn in _FUNCS:
            try:
                return _FUNCS[fn](*args)
            except (ValueError, TypeError) as exc:
                raise EvalError(str(exc)) from exc
        raise EvalError(f"function {e[1]} not evaluated")
    raise EvalError(f"expression {tag}")


# ---------------------------------------------------------------------------
# class library and flattening


class Library:
    """Classes by qualified name, loaded on demand from an OpenIPSL tree."""

    def __init__(self, openipsl_root: Path | None = None) -> None:
        #: the directory holding ``OpenIPSL/package.mo``
        self.root = openipsl_root
        self.classes: dict[str, ClassDef] = {}
        self._tried: set[Path] = set()

    def add_file(self, path: Path, within: str = "") -> list[ClassDef]:
        """Parse *path* and register its classes."""
        defs = parse_text(path.read_text(encoding="utf-8"), within)
        for cd in defs:
            self.classes.setdefault(cd.name, cd)
        return defs

    def _load(self, qual: str) -> None:
        if self.root is None:
            return
        parts = qual.split(".")
        for k in range(len(parts), 0, -1):
            base = self.root.joinpath(*parts[:k])
            for cand in (base.with_suffix(".mo"), base / "package.mo"):
                if cand.is_file() and cand not in self._tried:
                    self._tried.add(cand)
                    try:
                        self.add_file(cand)
                    except ParseError:
                        continue
                    if qual in self.classes:
                        return

    def get(self, qual: str) -> ClassDef | None:
        """The class *qual* (loaded from the tree when needed)."""
        if qual not in self.classes:
            self._load(qual)
        return self.classes.get(qual)

    def resolve(self, name: str, scope: str) -> str:
        """The qualified name of *name* seen from class *scope*."""
        if name in CONSTANTS:
            return name
        head = name.split(".", 1)[0]
        parts = scope.split(".") if scope else []
        # imports of the enclosing classes
        for k in range(len(parts), 0, -1):
            cd = self.classes.get(".".join(parts[:k]))
            if cd and head in cd.imports:
                return cd.imports[head] + name[len(head) :]
        for k in range(len(parts), -1, -1):
            cand = ".".join([*parts[:k], name])
            if self.get(cand) is not None:
                return cand
        return name

    def class_parameters(self, qual: str) -> tuple[dict[str, Mod], dict[str, str]]:
        """All parameters of class *qual* (with inherited ones and the
        modifications of its ``extends``) and the declaring scope of each."""
        cd = self.get(qual)
        if cd is None:
            return {}, {}
        params: dict[str, Mod] = {}
        scope: dict[str, str] = {}
        for base, mod in cd.extends:
            bq = self.resolve(base, qual)
            bp, bs = self.class_parameters(bq)
            for k, m in bp.items():
                params[k] = merge_mod(m, mod.sub[k]) if k in mod.sub else m
                scope[k] = bs[k] if k not in mod.sub else qual
            params.update(
                {
                    k: m
                    for k, m in mod.sub.items()
                    if k not in params and m.value is not None
                }
            )
            for k in mod.sub:
                scope.setdefault(k, qual)
        for d in cd.decls:
            if d.is_parameter:
                params[d.name] = d.mod
                scope[d.name] = qual
        return params, scope

    def component_decls(self, qual: str) -> dict[str, Decl]:
        """The (non-parameter) component declarations of *qual*, inherited ones too."""
        cd = self.get(qual)
        if cd is None:
            return {}
        out: dict[str, Decl] = {}
        for base, _ in cd.extends:
            out.update(self.component_decls(self.resolve(base, qual)))
        for d in cd.decls:
            if not d.is_parameter:
                out[d.name] = d
        return out


@dataclass
class FlatComponent:
    """A component of a flat model."""

    cls: str
    mod: Mod
    explicit: dict[str, Any] = field(default_factory=dict)
    effective: dict[str, Any] = field(default_factory=dict)
    unevaluated: list[str] = field(default_factory=list)


@dataclass
class FlatModel:
    """A flattened model."""

    name: str
    components: dict[str, FlatComponent]
    connections: list[tuple[str, str]]
    parameters: dict[str, Any]


#: Classes whose parameters are not compared (sources, sinks).
_BLOCK_PREFIX = ("Modelica.", "OpenIPSL.Electrical.SystemBase")


def _bind(fn: Callable[[str, str, int], Any], comp: str) -> Callable[[str], Any]:
    return lambda n: fn(comp, n, 0)


def _bind_sub(
    fn: Callable[[FlatComponent, dict[str, Mod], str], Any],
    sub: FlatComponent,
    spm: dict[str, Mod],
) -> Callable[[str], Any]:
    return lambda n: fn(sub, spm, n)


def flatten(lib: Library, qual: str) -> FlatModel:
    # pylint: disable=too-many-branches,too-many-statements
    """Flatten model *qual*: components (top level and redeclared /
    modified sub-components as ``a.b``), connections, parameters."""
    comps: dict[str, tuple[str, Mod, str]] = {}  # name -> (cls, mod, scope)
    params: dict[str, tuple[Mod, str]] = {}
    connections: list[tuple[str, str]] = []
    cond: dict[str, Expr] = {}

    def walk(q: str, outer: Mod) -> None:
        cd = lib.get(q)
        if cd is None:
            raise ParseError(f"class {q} not found")
        for base, mod in cd.extends:
            bq = lib.resolve(base, q)
            if bq.startswith("Modelica.Icons") or bq.startswith("OpenIPSL.Icons"):
                continue
            walk(bq, mod)
        for d in cd.decls:
            if d.is_parameter:
                params[d.name] = (d.mod, q)
            else:
                comps[d.name] = (lib.resolve(d.cls, q), d.mod, q)
                if d.condition is not None:
                    cond[d.name] = d.condition
        connections.extend(cd.connects)
        # the extends modification of *this* class applies to everything so far
        for k, m in outer.sub.items():
            if k in comps:
                c, old, sc = comps[k]
                cls = lib.resolve(m.redeclare, sc) if m.redeclare else c
                comps[k] = (cls, merge_mod(old, m), sc)
            elif k in params:
                params[k] = (merge_mod(params[k][0], m), params[k][1])
            else:
                params[k] = (m, q)

    walk(qual, Mod())

    # model parameters
    values: dict[str, Any] = {}

    def lookup_model(name: str, depth: int = 0) -> Any:
        if name in CONSTANTS:
            return CONSTANTS[name]
        if name.startswith("C.") and name[2:] in CONSTANTS:
            return CONSTANTS[name[2:]]
        if name in values:
            return values[name]
        if name in params:
            mod, _ = params[name]
            if mod.value is None:
                raise EvalError(f"parameter {name} has no value")
            v = evaluate(mod.value, lambda n: lookup_model(n, depth + 1))
            values[name] = v
            return v
        head, _, rest = name.partition(".")
        if head in comps and rest:
            return component_value(head, rest, depth + 1)
        raise EvalError(f"unknown name {name}")

    comp_cache: dict[tuple[str, str], Any] = {}

    def component_value(comp: str, param: str, depth: int) -> Any:
        if depth > 60:
            raise EvalError("recursion")
        key = (comp, param)
        if key in comp_cache:
            return comp_cache[key]
        cls, mod, _scope = comps[comp]
        pmods, _ = lib.class_parameters(cls)
        if "." in param:
            sub, _, rest = param.partition(".")
            if (
                sub in mod.sub
                and mod.sub[sub].value is None
                and rest in mod.sub[sub].sub
            ):
                m = mod.sub[sub].sub[rest]
                if m.value is not None:
                    return evaluate(m.value, lambda n: lookup_model(n, depth + 1))
            raise EvalError(f"{comp}.{param}")
        if param in mod.sub and mod.sub[param].value is not None:
            v = evaluate(mod.sub[param].value, lambda n: lookup_model(n, depth + 1))
        elif param in pmods and pmods[param].value is not None:
            v = evaluate(
                pmods[param].value,
                lambda n: inst_lookup(comp, n, depth + 1),
            )
        else:
            raise EvalError(f"{comp}.{param} has no value")
        comp_cache[key] = v
        return v

    def inst_lookup(comp: str, name: str, depth: int) -> Any:
        if name in CONSTANTS:
            return CONSTANTS[name]
        if name.startswith("C.") and name[2:] in CONSTANTS:
            return CONSTANTS[name[2:]]
        if name.startswith("SysData."):
            return lookup_model(name, depth)
        if name.endswith((".SysData.S_b", ".SysData.fn")):
            return lookup_model(name[name.index("SysData.") :], depth)
        head = name.split(".", 1)[0]
        if head in lib.component_decls(comps[comp][0]):
            raise EvalError(f"sub-component reference {name}")
        return component_value(comp, name, depth)

    def _sub_lookup(sub: FlatComponent, spm: dict[str, Mod], n: str) -> Any:
        if n in CONSTANTS:
            return CONSTANTS[n]
        if n in sub.explicit:
            return sub.explicit[n]
        if n in spm and spm[n].value is not None:
            return evaluate(spm[n].value, lambda m: _sub_lookup(sub, spm, m))
        raise EvalError(n)

    out: dict[str, FlatComponent] = {}
    for name, (cls, mod, _scope) in comps.items():
        if name in cond:
            try:
                if not evaluate(cond[name], lookup_model):
                    continue
            except EvalError:
                pass
        fc = FlatComponent(cls, mod)
        pmods, _ = lib.class_parameters(cls)
        for k, m in mod.sub.items():
            if m.value is None:
                continue
            try:
                fc.explicit[k] = evaluate(m.value, lookup_model)
            except EvalError:
                fc.unevaluated.append(k)
        if not cls.startswith(_BLOCK_PREFIX):
            for k in pmods:
                with contextlib.suppress(EvalError, RecursionError):
                    fc.effective[k] = component_value(name, k, 0)
        else:
            fc.effective = dict(fc.explicit)
        out[name] = fc
        # modified / redeclared sub-components
        decls = lib.component_decls(cls)
        for k, m in mod.sub.items():
            if k not in decls or not (m.sub or m.redeclare):
                continue
            if decls[k].condition is not None:
                try:
                    on = evaluate(decls[k].condition, _bind(inst_lookup, name))
                except (EvalError, RecursionError):
                    on = True
                if not on:
                    continue
            scls = (
                lib.resolve(m.redeclare, _scope)
                if m.redeclare
                else lib.resolve(decls[k].cls, cls)
            )
            sub = FlatComponent(scls, m)
            for pk, pm in m.sub.items():
                if pm.value is None:
                    continue
                try:
                    sub.explicit[pk] = evaluate(pm.value, lookup_model)
                except EvalError:
                    sub.unevaluated.append(pk)
            spm, _ = lib.class_parameters(scls)
            for pk in spm:
                if pk in sub.explicit:
                    sub.effective[pk] = sub.explicit[pk]
                    continue
                if spm[pk].value is None:
                    continue
                with contextlib.suppress(EvalError, RecursionError):
                    sub.effective[pk] = evaluate(
                        spm[pk].value, _bind_sub(_sub_lookup, sub, spm)
                    )
            out[f"{name}.{k}"] = sub

    pvals: dict[str, Any] = {}
    for k in params:
        with contextlib.suppress(EvalError, RecursionError):
            pvals[k] = lookup_model(k)
    # only the connections between kept components
    kept = [
        (a, b)
        for a, b in connections
        if a.split(".")[0] in out and b.split(".")[0] in out
    ]
    return FlatModel(qual, out, kept, pvals)
