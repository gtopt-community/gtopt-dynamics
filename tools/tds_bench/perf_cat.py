import re
import sys

CATS = [
    ("LU solve", r"builtin_solve"),
    ("LU factor", r"builtin_factor|sparse_lu.*(factor|analy|symbolic)"),
    ("Jacobian", r"jacobian|JacobianSink|assemble|combine|to_lu|from_lu"),
    ("output (interp+projection)", r"interpolate|AlgebraicProjector|project"),
    (
        "residual: network+loads (incl. complex div, hypot)",
        r"NetworkDae::residual|ZipLoadDae|__divdc3|hypot",
    ),
    (
        "residual: machines+controls (incl. sincos)",
        r"solve_stator|Genrou|Gensal|Machine|BlockDiagram|Sexs|Tgov|__sincos|field_terms|emfs",
    ),
    ("residual: assembly (phi/residual)", r"DaeProblem::(phi|residual)"),
    (
        "integrator logic (norms, predict, step)",
        r"BdfSolver|TrapezoidalSolver|wrms_norm|dd_norm|predict",
    ),
    ("memcpy/memset", r"__mem"),
    (
        "init / load (build, PF, finalize, parse)",
        r"finalize|Simulation::build|load_flow|daw|json|basic_string|do_lookup",
    ),
]
tot = {}
for line in open(sys.argv[1]):
    m = re.match(r"\s*([\d.]+)%\s+\[.\]\s+(.*)", line)
    if not m:
        continue
    p, sym = float(m[1]), m[2]
    for name, pat in CATS:
        if re.search(pat, sym):
            tot[name] = tot.get(name, 0) + p
            break
    else:
        tot["other"] = tot.get("other", 0) + p
for k, v in sorted(tot.items(), key=lambda x: -x[1]):
    print(f"{v:6.1f}%  {k}")
