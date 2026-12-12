"""gtopt dyn variants: flat (no event) and fault (bolted 3ph fault)."""

import json
import os

CASES = {  # dir: (dyn file, fault bus uid, IEEEST units without exciter)
    "kundur": ("kundur.dyn.json", 7),
    "ieee14a": ("ieee14a.dyn.json", 9),
    "wecc179": ("wecc179.dyn.json", 47),
    "wecc240": ("wecc240.dyn.json", 4005),
    "cenp8": ("CEN_dgs_v2.dyn.json", 2240),
}
EXC = ["sexs_array", "ieeet1_array", "esst1a_array", "esst4b_array"]
H_GENCLS = 3.0  # [s] on MBASE, harmonised stand-in for dropped REGCA units


def raw_generators(raw):
    """(bus, id) -> (mbase, zr, zx) from a PSS/E v32/v33 raw (csv module)."""
    import csv

    lines = open(raw).read().splitlines()
    i0 = next(i for i, l in enumerate(lines) if "Begin Generator data" in l)
    out = {}
    for l in lines[i0 + 1 :]:
        if l.strip().startswith("0 /") or l.strip() == "0":
            break
        f = next(csv.reader([l], skipinitialspace=True))
        out[(int(f[0]), f[1].strip().strip("'").strip())] = (
            float(f[8]),
            float(f[9]),
            float(f[10]),
        )
    return out


def add_gencls(d, cdir):
    """GENCLS for every generator without a machine, in the gtopt dyn and
    appended to the harmonised h.dyr (written once from h0.dyr)."""
    net = json.load(open(os.path.join(cdir, d["network"])))
    withm = {x["generator"] for x in d["genrou_array"]}
    gens = raw_generators(os.path.join(cdir, "wecc240.raw"))
    h0 = os.path.join(cdir, "h0.dyr")
    if not os.path.exists(h0):
        os.rename(os.path.join(cdir, "h.dyr"), h0)
    recs = open(h0).read()
    arr = []
    for g in net["generator_array"]:
        if g["uid"] in withm:
            continue
        bus, gid = g["name"][1:].split("_", 1)
        mb, zr, zx = gens[(int(bus), gid)]
        arr.append(
            {
                "uid": len(arr) + 1,
                "name": f"GENCLS {bus} '{gid}'",
                "generator": g["uid"],
                "mbase": mb,
                "h": H_GENCLS,
                "d": 0.0,
                "ra": zr,
                "xdp": zx,
            }
        )
        recs += f"{bus} 'GENCLS' '{gid}' {H_GENCLS} 0.0 /\n"
    d["gencls_array"] = arr
    open(os.path.join(cdir, "h.dyr"), "w").write(recs)
    print("wecc240 GENCLS added:", len(arr))


root = os.path.join(os.path.dirname(__file__), "..", "cases")
for case, (fname, bus) in CASES.items():
    d = json.load(open(os.path.join(root, case, fname)))
    for a in (
        "hygov_array",
        "ieeeg1_array",
        "ieeest_array",
        "esst1a_array",
        "esst4b_array",
        "pss1a_array",
        "pss2a_array",
    ):
        if d.pop(a, None):
            print(case, "dropped (not implemented):", a)
    gens_exc = {e["generator"] for a in EXC for e in d.get(a, [])}
    if "ieeest_array" in d:
        before = len(d["ieeest_array"])
        d["ieeest_array"] = [p for p in d["ieeest_array"] if p["generator"] in gens_exc]
        print(case, "IEEEST", before, "->", len(d["ieeest_array"]))
    if case in ("wecc179", "cenp8"):
        # wecc179: inj*_BL are negative loads; cenp8: the units without a
        # machine (constant power makes the faulted case diverge) --  in the raw: ANDES/PSD keep them as
        # loads converted to constant impedance in the time domain
        d["options"]["unmodeled_generator"] = "constant_impedance"
    if case == "wecc240":
        add_gencls(d, os.path.join(root, case))
    d.pop("event_array", None)
    json.dump(d, open(os.path.join(root, case, "flat.dyn.json"), "w"), indent=1)
    d["event_array"] = [
        {
            "uid": 1,
            "name": "fault",
            "time": 1.0,
            "type": "bus_fault",
            "bus": bus,
            "r": 0.0,
            "x": 1e-4,
        },
        {"uid": 2, "name": "clear", "time": 1.1, "type": "clear_fault", "bus": bus},
    ]
    json.dump(d, open(os.path.join(root, case, "fault.dyn.json"), "w"), indent=1)
