# SPDX-License-Identifier: MIT OR Apache-2.0
"""Projecting cartridge option. Indexed 120 mm static cross-check in mm, N, µm."""
from pathlib import Path
import argparse
import json
import sys


def factors():
    # TPI 120, YRTC120-XL. Cap axial stiffness to avoid overestimating tilt
    # with a uniform layer. 18,200 Nm/mrad = 18.2e6 Nm/rad.
    normal = min(5800, 18.2e6 / ((105**2 + 60**2)/4))
    return normal/1500, 3640/400


def quadratic(case):
    import ngsolve as ng
    import mill_structure as ms
    from mill_clamp_study import study

    def support(parts, layers):
        if case.endswith("xl"):
            body, axis, travel, rates, drive = layers["c"]
            layers["c"] = body, axis, travel, tuple(r*k for r,k in zip(rates,factors())), drive

    cfg = dict(ms.FEED_REFERENCE, projecting=case.startswith("nose"), indexed=True)
    if case in ("compact","compactxl","d260"):
        cfg["platter_radius"]=130 if case=="d260" else 125
    else:
        cfg["platter_radius"]=170  # historical nose/XL comparison
    ng.SetNumThreads(4)
    with ng.TaskManager():
        r = ms.solve(cfg, size=42, quiet=True, study_support=support, static_study=study)
    Path("build").mkdir(exist_ok=True)
    Path(f"build/fork_{case}.json").write_text(json.dumps(r,indent=2))


def spindle_cases():
    import contextlib
    import io
    import math
    import numpy as np
    sys.path.insert(0,str(Path(__file__).resolve().parent/"spindle"))
    import c4_lock as lock
    with contextlib.redirect_stdout(io.StringIO()):
        lock.shaft(neck=46)  # original comparison stack
    s, layout = lock.sh, lock.beam.L
    result = {}
    original = layout.front[:]
    try:
        for name,angle,pair,rpm in [("ACE",25,173,36000),("CE",15,73,40000)]:
            for spacing in (2,0):
                layout.front[:] = [lock.p.seat+6.5+(13+spacing)*i for i in range(4)]
                s.rows[:4] = layout.front
                with lock.beam.installed(1):
                    s.kr[:4] = pair*s.d.hybrid/(4*math.tan(math.radians(angle))**2)
                    s.d.ka = 2*pair*s.d.hybrid
                    y,ka,_ = s.stat(s.fe((0,0,0,0)))
                    result[name+str(spacing)] = dict(side=float(1/y[0]),along=float(ka),
                        oilAir=round(.53*rpm),centres=layout.front[:])
    finally:
        layout.front[:] = s.rows[:4] = original
    from mill_pack import shaft_rate
    ref = shaft_rate("baseline")
    for axis in ("side","along"):
        np.testing.assert_allclose(result["ACE2"][axis],ref[axis],rtol=1e-5)
    return result


def publish():
    from mill_coupled_report import quadratic
    import numpy as np
    web = Path("machines")
    ref = json.loads((web/"trunnion_results.json").read_text())
    shaft = spindle_cases()
    shaft.update(json.loads((web/"bearing_study.json").read_text()))
    rows = []
    for case,title in [("stock","260 mm current"),("neck","224 mm X spacing, 54 mm arms"),("pair","260 mm previous shaft and ram"),("deep","260 mm single X support unit"),("precision","260 mm previous saddle"),("lateral","260 mm previous X and shaft"),("feed","260 mm previous ram"),("previous","260 mm previous drives"),("compact","250 mm"),("legacy","340 mm reference"),
                       ("nose","340 projecting"),("stockxl","340 mm + XL"),("compactxl","250 mm + XL"),
                       ("nosexl","340 projecting + XL")]:
        frame = ref["clamped"]["120"] if case=="stock" else quadratic("feed") if case=="feed" else [16.236,17.944,38.15] if case=="previous" else [16.135,17.821,37.941] if case=="legacy" else quadratic(case)
        def combined(name):
            if case in ("stock","neck"):
                name={"ACE2":"neck","CE2":"neck_radial"}[name]
            if case in ("pair","deep"):
                name={"ACE2":"toward_face","CE2":"radial_close"}[name]
            if case=="precision":
                name={"ACE2":"spread","CE2":"radial"}[name]
            s = shaft[name]
            return 1/(1/np.array(frame)+1/np.array([s["side"],s["side"],s["along"]]))
        print(case, np.round(frame,3), "ACE", np.round(combined("ACE2"),3), "CE", np.round(combined("CE2"),3))
        def pair(values):
            return " / ".join(f"{v:.2f}" for v in values[:2])
        rows.append(f"<tr><td>{title}</td><td>{pair(combined('ACE2'))}</td><td>{pair(combined('CE2'))}</td></tr>")
    gpu = []
    for file in ["span/current2","nose/current2","nose/yrtc2","compact/current2"]:
        r = json.loads(Path(f"build/coupled/{file}.json").read_text())
        assert r["pitch"]==2 and r["cells"]==(39120 if file=="span/current2" else 33072) and r["residual"]<1e-5
        assert r["extensionResidual"]<1e-7 and r["returnResidual"]<1e-5
        if file.endswith("current2"):
            assert r["directError"]<1e-6
        gpu.append(pair(r["withShaft"]))
        print(file, gpu[-1],r["residual"],r["hz"][:2])
    current = json.loads(Path("build/coupled/span/current2.json").read_text())
    slow = json.loads(Path("build/coupled/span/yrtc2.json").read_text())
    # Each pack fits the same bearing seats. Only the static spring changes.
    options = []
    for key in ("neck","neck_radial","neck_rear_c"):
        bearing = shaft[key]
        assert bearing["rows"] == shaft["neck"]["rows"]
        options.append({k:bearing[k] for k in ("side","along","side75","modeHz")})
    trial = dict(linear=current["frame"], quadratic=quadratic("span"), packs=options)
    body = f"""
      <p><a href="frame.html?show=carriage&amp;apart=42">400 mm X saddle</a> · <a href="frame.html?show=cradle&amp;apart=42">60 mm cradle arms</a> · <a href="assembly.html#coupled">Compare response curves</a></p>
      <p>At full stroke the X blocks retain 6.95 mm of rail. Fit all 24 Z bolts before the X spacers. <a href="Z_ACCESS.md">Assembly order</a></p>
      <fieldset id="bearingTrial" data-study='{json.dumps(trial)}' style="min-width:0">
        <legend>Indexed cut at 120 mm · bearing comparison</legend>
        <label>Spindle build
          <select style="max-width:100%" aria-label="Spindle bearing comparison">
            <option>25° front · B rear (installed model)</option>
            <option>15° front · B rear (lateral)</option>
            <option>25° front · C rear (heavy preload)</option>
          </select>
        </label>
        <table style="width:100%;font-variant-numeric:tabular-nums">
          <thead><tr><th>N/µm</th><th>X</th><th>Y</th><th>Z</th></tr></thead>
          <tbody><tr><td>Coupled</td><td></td><td></td><td></td></tr>
          <tr><td>Quadratic</td><td></td><td></td><td></td></tr></tbody>
        </table>
        <output aria-live="polite"></output>
        <p class="note">Static comparison only. The front preload is B in every case. The rear angle stays at 15°. A weaker radial contact changes the lateral prediction. The comparison leaves the machine configuration unchanged.</p>
      </fieldset>
      <p>Hardware review required. The estimated 136 kg Z assembly needs 1.18 N·m to lift steadily against a design rating of 0.99 N·m. Recheck the drive and brake.</p>
      <p>First frame mode {current["hz"][0]:.2f} Hz. Peak X / Y response at {pair(current["peak"])} Hz across the 0–{current["limit"]:.0f} Hz sweep. The frequency response excludes shaft and cutter flex.</p>
      <p>The 900 rpm YRTC120-XL trial gives {pair(slow["withShaft"])} N/µm on the same coupled mesh. Keep the ZKLDF120 for turning. <a href="SPAN.md">Bearing and vibration study</a></p>
      <p>Estimated X / Y stiffness in N/µm with shaft. A indexed at zero, load and reaction at 120 mm, no cutter flex. Target 20 / 20.</p>
      <table style="width:100%;font-size:12px;font-variant-numeric:tabular-nums">
        <thead><tr><th>Design</th><th>25° ACE</th><th>15° CE</th></tr></thead>
        <tbody>""" + "\n".join(rows) + """</tbody>
      </table>
      <p>Earlier size trials use the original drives. The current row uses 236 mm X block spacing, 60 mm cradle arms, a 216 mm deep ram and Ø52 shaft neck with the matched X pair and 46 mm nut boss. The previous Ø46 shaft has the same front bearing spacing. Columns compare front sets. Both models use a solid 30 mm disc and distributed reaction. Fixture compliance is excluded. Keep the current ram, ZKLDF120 and 25° SKF 71912 ACE/HCP4A. The 15° option sacrifices axial support. XL substitutes a YRTC120-XL limited to 900 rpm.</p>
      <p class="note">The table uses the more compliant quadratic model. The coupled model with five 2 mm voxel regions estimates """+gpu[0]+" current, "+gpu[1]+" projecting (340 mm) and "+gpu[2]+" projecting with XL and "+gpu[3]+""" with the 250 mm platter on the original ram, all with the 25° set. Both methods favour retaining the guide spread.</p>
      """
    samples = [[shaft[key][prop] for prop in ("side","rigid30","rigid60")]
               for key in ("neck","toward_face")]
    body = body.rstrip() + f"""
      <fieldset id="projectionStudy" data-rates='{json.dumps(samples)}'>
        <legend>Spindle shaft only · Ø52 vs Ø46</legend>
        <label for="rigidArm">Rigid projection from C4 face</label>
        <input type="range" style="width:100%" id="rigidArm" min="0" max="120" step="1" value="60">
        <output for="rigidArm" style="font-variant-numeric:tabular-nums"></output>
        <p class="note">The lever changes shaft bending. The 120 mm machine test above uses work height and loads the gauge face. This separate estimate excludes tool flex and frame motion. <a href="NECK.md">Study details</a></p>
      </fieldset>
      """
    for name in ("frame.html","sim.html"):
        page=web/name
        start,end="<!-- nose-results -->","<!-- /nose-results -->"
        text=page.read_text(encoding="utf8")
        assert text.count(start)==text.count(end)==1
        page.write_text(text.split(start)[0]+start+body+end+text.split(end)[1], encoding="utf8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("case",choices=["nose","nosexl","stockxl","compact","compactxl","d260","shaft","report"])
    case = parser.parse_args().case
    if case == "report":
        publish()
    elif case == "shaft":
        print(spindle_cases())
    else:
        quadratic(case)
