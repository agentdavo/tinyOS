# SPDX-License-Identifier: MIT OR Apache-2.0
"""Independent checks on the uncompressed FE basis, H8 kernels and tiled work."""
import argparse
import json
from pathlib import Path
import numpy as np
from mill_voxel_prepare import stiffness


def element_checks():
    # A general affine gradient exercises all normal and off-diagonal terms.
    coords = np.array([[2*((i >> j) & 1)-1 for j in range(3)] for i in range(8)])
    for E, nu in [(210000, .3), (42500, .22), (70000, .3)]:
        k = stiffness(E, nu).reshape(24, 24)
        eigen = np.linalg.eigvalsh(k)
        assert np.max(abs(eigen[:6])) < 1e-7 and eigen[6] > 1
        for direction in np.eye(3):
            for u in (np.tile(direction, (8, 1)), np.cross(direction, coords)):
                np.testing.assert_allclose(k @ u.ravel(), 0, atol=1e-7)
        rng = np.random.default_rng(120)
        for grad in rng.normal(size=(24, 3, 3)):
            strain = (grad+grad.T)/2
            stress = E/(1+nu)*(strain + np.eye(3)*nu/(1-2*nu)*np.trace(strain))
            u = (coords @ grad.T).ravel()
            np.testing.assert_allclose(u @ k @ u, 8*np.sum(stress*strain), rtol=1e-11)
    # Independent implementation used in the fork-stress and tab studies.
    # Its node enumeration runs in Z first, instead of X first.
    from mill_snap_voxel import CORNERS, matrices
    order = (3*(CORNERS @ [1,2,4])[:, None]+np.arange(3)).ravel()
    kernel = stiffness(210000,.30).reshape(24,24)[np.ix_(order,order)]
    for h in (2, 2.5, 5):
        local, _ = matrices(np.full(3,h))
        np.testing.assert_allclose(local, kernel*h/2, atol=1e-8)
    print("H8 patch checks pass for all three solid material laws")


def read_face(xyz, tets, z):
    on = abs(xyz[tets, 2]-z) < 1e-6
    nodes = tets[on.sum(axis=1) == 3]
    tri = nodes[abs(xyz[nodes, 2]-z) < 1e-6].reshape(-1, 3)
    a, b, c = xyz[tri].transpose(1, 0, 2)
    area = np.linalg.norm(np.cross(b-a, c-a), axis=1)/2
    # Exact consistent triangle integrals for a constant or linear traction.
    mass = area[:, None, None]*(np.eye(3)+1)/12
    pressure = np.ones_like(tri, dtype=float)/area.sum()
    return tri, mass, pressure


def check_parent(key):
    stem = Path("build/assembly_"+key)
    row = json.loads(stem.with_suffix(".json").read_text())
    mesh = np.load(stem.with_suffix(".npz"))
    xyz, tets, tags = mesh["xyz"], mesh["tets"], mesh["tags"]
    assert row["bed"] == "pad500" and row["dofs"] == xyz.size
    # Rebuild equivalent loads from face triangles only, independent of NGSolve.
    f = np.zeros((3, *xyz.shape))
    for name, height, sign in (("spindle", 120, 1), ("table", 0, -1)):
        tri, mass, pressure = read_face(xyz, tets[tags == name], height)
        def weights(p):
            return np.einsum("ijk,ik->ij", mass, p)
        for i in range(3):
            np.add.at(f[i, :, i], tri, sign*weights(pressure))
            if i < 2 and name == "table":
                coord = xyz[tri, i]
                arm = coord - np.sum(coord*weights(pressure))
                couple = weights(arm)
                np.add.at(f[i, :, 2], tri, 120*couple/np.sum(arm*couple))
    net = f.sum(axis=1)
    moments = np.cross(xyz, f).sum(axis=1)
    np.testing.assert_allclose(net, 0, atol=1e-10)
    # Small cross-terms from the faceted discs need not vanish exactly.
    assert np.abs(moments).max() < .05, moments
    basis = mesh["fields"]
    projection = np.einsum("ijk,ljk->il", f, basis)
    np.testing.assert_allclose(projection[:, :8]*1000, row["static"], atol=1e-8)
    np.testing.assert_allclose(projection[:, 8:].T, [r["p"] for r in row["modes"]], atol=1e-8)
    print(key, "all 44 fields match. Max unbalanced moment (N mm per N)", abs(moments).max())


def check_tiles(key):
    stem = Path("build/v2_"+key)
    cpu = np.fromfile(stem.with_suffix(".tiles"), "<f4").reshape(-1, 24).astype(float)
    gpu = np.fromfile(stem.with_suffix(".gpu"), "<f4").reshape(-1, 4).astype(float)
    assert len(cpu) == len(gpu) and np.isfinite(gpu).all()
    assert np.all(gpu[:, 1] <= gpu[:, 2]) and np.max(cpu[:, 21]) <= 1.01e-5
    work = cpu[:, 23]-cpu[:, 19]
    # Two float32 values are subtracted on CPU. Bound cancellation by initial work.
    assert np.all(abs(gpu[:, 0]-work) <= 2e-6*abs(cpu[:, 23])+2e-10)
    total = lambda a: a.reshape(-1, 3).sum(axis=0)
    print(key, "tile/load pairs", len(cpu), "work ratio GPU/CPU", total(gpu[:, 0])/total(work))
    np.testing.assert_allclose(total(gpu[:, 0]), total(work), rtol=1e-6)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--gpu", action="store_true", help="Compare local WebGPU corrections")
    args = ap.parse_args()
    element_checks()
    for case in ("mounted", "free"):
        check_parent(case)
        if args.gpu:
            check_tiles(case)
