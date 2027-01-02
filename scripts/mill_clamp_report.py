# SPDX-License-Identifier: MIT OR Apache-2.0
"""Compare reaction heights and A supports with the same PSC 40.

Run without arguments to check archived matrices and print deflection by part.
To regenerate, run scripts/mill_clamp_study.py once for each of single, dual,
short, haunch, axial, limit, previous, reference, pre_pad, pre_bed and combined. Then run this script with --refresh --publish.
The direct-drive matrix comes from ed4915a (build/head_clearance/spectrum_42.json).
Run scripts/mill_tilt_check.py separately for nominal CAD intersections.
"""
import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / "build"
DATA = ROOT / "scripts" / "mill_clamp_data.json"
MACHINES = ROOT / "machines"


def read(path):
    return json.loads(path.read_text(encoding="utf8"))


def collect(states):
    # Archive the pre-relief 7 x 7 matrix with the new static runs.
    # The old solve is the 42 mm spectrum fitted by mill_response.py (ed4915a).
    old = BUILD / "head_clearance" / "spectrum_42.json"
    original = read(DATA)["original"]["compliance"] if DATA.exists() else read(old)["compliance"]
    out = {"original": {"compliance": original}}
    for state in states:
        out[state] = read(BUILD / ("clamp_" + state + ".json"))
    return out


def compare(data):
    current = read(MACHINES / "trunnion_results.json")
    psc = 1000/current["psc40"]["side"]
    # Archived ed4915a fit from 55606b6. The live modal reference follows later gantries.
    original_xy = [18.90869753183671, 18.609594561875245]
    rows = {}
    for name, case in data.items():
        C = np.asarray(case["compliance"])
        np.testing.assert_allclose(C, C.T, atol=1e-8, rtol=1e-6)
        assert np.min(np.linalg.eigvalsh(C)) > 0
        T = np.eye(7)[:2]
        # Force pair at the face and virtual work of the table couple.
        T[0, 6], T[1, 5] = -0.120, 0.120
        frame = 1000*np.diag(T @ C @ T.T)
        if name == "original":
            np.testing.assert_allclose(1/C.diagonal()[:2], original_xy)
        else:
            energy = case["um_per_kN"]
            # Affine couple projection versus the legacy nominal centre on the
            # triangulated disc. Allow 0.01 um/kN discretisation difference.
            np.testing.assert_allclose(frame, [sum(energy[k].values()) for k in "xy"], atol=.01)
            if name in ("single", "combined"):
                ref = [11.731, 13.707] if name == "single" else current["clamped"]["120"][:2]
                np.testing.assert_allclose(1000/frame, ref, atol=.003)
        rows[name] = frame + psc
        print(name, "face-only frame", (1/C.diagonal()[:2]).round(3),
              "at 120 with spindle", (1000/rows[name]).round(3),
              "um/kN", rows[name].round(2))
    rows["released"] = 1000/np.array(current["released"]["120"][:2]) + psc
    return rows, psc


def budget(case, spindle):
    def group(k):
        if k in ("aL", "aR"):
            return "A interfaces"
        if k in ("c", "table"):
            return "C table and bearing"
        if k in ("bridge", "carriage", "cradle", "base"):
            return k.capitalize()
        if k.startswith("mount"):
            return "Spindle flange"
        if k in ("spindle", "ram", "zmotor"):
            return "Ram and spindle housing"
        if len(k) > 1 and k[0] in "xyz" and k[1] in "-1":
            return k[0].upper() + " guides and drive"
        return "Walls, rails, feet and residual"
    rows = {"PSC 40 shaft": np.array([spindle]*2)}
    for i,k in enumerate("xy"):
        for n,v in case["um_per_kN"][k].items():
            rows.setdefault(group(n),np.zeros(2))[i] += v
    return rows


def publish(rows, psc, data):
    sim = MACHINES / "sim.html"
    marker = '<script id="aRates" type="application/json">'
    head, tail = sim.read_text(encoding="utf8").split(marker, 1)
    fe = read(MACHINES / "trunnion_results.json")
    rates = {state: (1000/(1000/np.array(fe[state]["120"][:2]) + psc)).round(6).tolist()
             for state in ("released","clamped")}
    sim.write_text(head + marker + json.dumps(rates) + tail[tail.index("</script>"):],
                   encoding="utf8", newline="\n")
    target = MACHINES / "clamp_study.html"
    html = target.read_text(encoding="utf8")
    start_budget = "<p>At 1 kN the target permits 50 µm of movement."
    lead, rest = html.split(start_budget, 1)
    available = 50 - psc
    html = (lead + start_budget + f" The PSC 40 shaft uses {psc:.2f} µm, leaving "
            f"<strong>{available:.2f} µm for the frame and rotary assembly combined</strong>. "
            f"That requires a bare frame stiffness of {1000/available:.2f} N/µm in each direction.</p>"
            + rest.split("</p>", 1)[1])
    comparison = {}
    for key, values in rows.items():
        entry = {"motion": values.round(4).tolist()}
        if key != "released" and "um_per_kN" in data[key]:
            entry["budget"] = {n:v.round(3).tolist() for n,v in budget(data[key], psc).items()}
        comparison[key] = entry
    frame = MACHINES / "frame.html"
    marker = '<script type="application/json" id="flexData">'
    before, after = frame.read_text(encoding="utf8").split(marker, 1)
    frame.write_text(before + marker + json.dumps(comparison["combined"]["budget"]) +
                     after[after.index("</script>"):], encoding="utf8", newline="\n")
    start = '<script type="application/json" id="results">'
    head, tail = html.split(start, 1)
    tail = tail[tail.index("</script>"):]
    target.write_text(head + start + json.dumps(comparison, separators=(",", ":")) + tail,
                      encoding="utf8", newline="\n")


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--refresh", action="store_true", help="Collect all completed FE studies from build/")
    parser.add_argument("--publish", action="store_true", help="Update the standalone comparison page")
    parser.add_argument("--combined", action="store_true", help="Refresh just the new design using archived comparisons")
    args = parser.parse_args()
    if args.refresh:
        data = collect(["single", "dual", "short", "haunch", "axial", "limit", "previous", "reference", "pre_pad", "pre_bed", "combined"])
    else:
        data = read(DATA)
        if args.combined:
            data["combined"] = read(BUILD / "clamp_combined.json")
    if args.combined or args.refresh:
        # The first three coordinates are in µm/N. Transfer the table
        # reaction from its surface to each evaluation height in metres.
        path = MACHINES/"trunnion_results.json"
        rates = read(path)
        from mill_pack import shaft_rate
        rates["psc40"]=shaft_rate()
        for name,case in (("clamped",data["combined"]),("released",read(BUILD/"clamp_unlocked.json"))):
            C=np.asarray(case["compliance"])
            np.testing.assert_allclose(C,C.T,atol=1e-8,rtol=1e-6)
            assert np.min(np.linalg.eigvalsh(C))>0
            for h in (0,70,120):
                T=np.eye(7)[:3]
                T[0,6],T[1,5]=-h/1000,h/1000
                rates[name][str(h)]=(1/np.diag(T@C@T.T)).round(3).tolist()
        path.write_text(json.dumps(rates,indent=2)+"\n",encoding="utf8")
        parts = MACHINES/"sim_parts.js"
        raw = parts.read_text(encoding="utf8")
        head, tail = raw.split('"result":',1)
        assert '"joint_mount":true' in head
        parts.write_text(head+'"result":'+json.dumps(rates,separators=(",",":"))+
                         ',"spindle":'+tail.split(',"spindle":',1)[1],encoding="utf8",newline="\n")
    rows, psc = compare(data)
    if args.refresh or args.combined:
        DATA.write_text(json.dumps(data, indent=2) + "\n", encoding="utf8")
    if args.publish:
        publish(rows, psc, data)
    for name, case in data.items():
        if "um_per_kN" not in case:
            continue
        print(name)
        table = budget(case, psc)
        np.testing.assert_allclose(sum(table.values()), rows[name], atol=.01)
        for group, values in table.items():
            print(f"{group:34}", values.round(2))
