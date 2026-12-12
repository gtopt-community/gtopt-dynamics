"""Write a PSS/E .dyr holding only the records gtopt-dynamics modelled.

usage: harmonize.py SRC.dyr GTOPT.dyn.json OUT.dyr
Keeps a record iff (MODEL, "bus 'id'") is in the dyn.json provenance_array,
and drops a PSS whose unit has no kept exciter (ANDES/PSD need one).
"""

import json
import sys

EXCITERS = {"SEXS", "IEEET1", "ESST1A", "ESST4B", "EXDC2", "ESST3A", "EXST1", "ESDC2A"}
PSS = {"IEEEST", "STAB1", "PSS1A", "PSS2A", "ST2CUT"}

src, dyn_path, out = sys.argv[1:4]
dyn = json.load(open(dyn_path))
kept = {(p["block"], p["frame"]) for p in dyn["provenance_array"]}
text = open(src).read()
records = [r.strip() for r in text.split("/") if r.strip()]
parsed = []
for r in records:
    tok = r.replace(",", " ").split()
    if not tok[0].isdigit():  # ANDES-only records (Toggle, Fault): dropped
        continue
    model = tok[1].strip("'\"")
    frame = f"{int(tok[0])} '{tok[2].strip(chr(39)).strip()}'"
    parsed.append((model, frame, r))
# blocks the gtopt-dynamics simulator implements (schema-only arrays such
# as IEEEG1, HYGOV, IEEEST are rejected by Simulation::build)
IMPL = {"GENROU", "GENSAL", "GENCLS", "SEXS", "IEEET1", "TGOV1", "STAB1"}
keep = [(m, f, r) for m, f, r in parsed if (m, f) in kept and m in IMPL]
units_exc = {f for m, f, _ in keep if m in EXCITERS}
final = [(m, f, r) for m, f, r in keep if m not in PSS or f in units_exc]
dropped_pss = [(m, f) for m, f, _ in keep if m in PSS and f not in units_exc]
with open(out, "w") as fh:
    for _, _, r in final:
        fh.write(r + " /\n")
print(
    f"{src}: {len(parsed)} records -> {len(final)}; "
    f"PSS without exciter dropped: {dropped_pss}"
)
