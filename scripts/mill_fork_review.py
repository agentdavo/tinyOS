# SPDX-License-Identifier: MIT OR Apache-2.0
"""Report volume-weighted local H8 indicators. Run from the repository root."""
import csv
import json
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree


def scan(case, suffix):
    stem = Path("build/v2_" + case)
    parent = json.loads(Path(f"build/assembly_{case}.json").read_text())
    if parent.get("bed") != "pad500" or parent["lift"] != 0:
        raise ValueError("Expected current bed at 120 mm")
    info = json.loads(stem.with_suffix(".json").read_text())
    rows = np.fromfile(stem.with_suffix(suffix), "<f4").reshape(-1, 24)
    if np.any(rows[:, 21] > 1.01e-5):
        raise ValueError("Check H8 relative residual")
    if not np.isfinite(rows).all():
        raise ValueError("Non-finite voxel data")
    for tag, name in enumerate(info["names"]):
        if info["mat"][tag] != 1:
            continue  # only steel, no parent-only thin connectors or fill
        for axis in range(2):
            data = rows[(rows[:, 0] == tag) & (rows[:, 1] == axis)].astype(float)
            xyz, weight = data[:, 3:6], data[:, 2]
            if abs(weight.sum()*8/info["volumes"][tag] - 1) > .1:
                raise ValueError(f"Check voxel coverage for {name}")
            tree = cKDTree(xyz)
            neighbours = tree.sparse_distance_matrix(tree, 32, output_type="coo_matrix").tocsr()
            neighbours.data[:] = 1
            count = neighbours @ weight

            def mean(x):
                return (neighbours @ (x*weight))/count

            # Total rotation variance = within-tile + between-tile variance.
            variance = mean(data[:, 12]**2)
            for component in data[:, 9:12].T:
                variance += mean(component**2) - mean(component)**2

            def peak(value):
                mask = count >= 1000
                if not mask.any():
                    raise ValueError(f"No eligible neighbourhoods for {name}")
                i = np.argmax(np.where(mask, value, -1))
                return [round(value[i], 4), *np.rint(xyz[i]).astype(int)]

            yield [case, suffix[1:], "XY"[axis], name, int(weight.sum()),
                   *peak(np.sqrt(mean(data[:, 13]**2))), *peak(np.sqrt(np.maximum(0, variance)))]


def compare():
    supports = json.loads(Path("build/fork_linear.json").read_text())
    baseline = json.loads(Path("scripts/mill_clamp_data.json").read_text())["combined"]
    trial = json.loads(Path("build/fork_quadratic.json").read_text())
    reference = json.loads(Path("machines/trunnion_results.json").read_text())
    modal = json.loads(Path("build/assembly_mounted.json").read_text())
    np.testing.assert_allclose(supports["baseline"]["frame"], modal["heights"]["120"][:2], rtol=1e-5)
    for key, row in supports.items():
        print(key, "linear savings um/kN", np.round(row["saved"], 3))

    # Translate force and work-conjugate displacement to 120 mm.
    transform = np.eye(7)[:2]
    transform[0, 6], transform[1, 5] = -.12, .12
    for name, case in (("current", baseline), ("combined", trial)):
        frame = 1000*np.diag(transform @ case["compliance"] @ transform.T)
        if name == "current":
            np.testing.assert_allclose(1000/frame, reference["clamped"]["120"][:2], atol=.00051)
        total = frame + 1000/reference["psc40"]["side"]
        print(name, "quadratic frame", 1000/frame, "with PSC", 1000/total, "gap um/kN", total-50)


if __name__ == "__main__":
    compare()
    data = [row for pair in (("mounted", ".tiles"), ("mounted", ".shift"), ("free", ".tiles"))
            for row in scan(*pair)]
    with Path("machines/fork_hotspots.csv").open("w", newline="") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow("case grid load_axis steel cubes stress_MPa x_mm y_mm z_mm rotation_urad rot_x_mm rot_y_mm rot_z_mm".split())
        writer.writerows(data)
