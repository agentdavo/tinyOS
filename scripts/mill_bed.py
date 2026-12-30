# SPDX-License-Identifier: MIT OR Apache-2.0
"""Isolated welded bed and bonded wall fill. Compare the same load cases, in mm and N.
The wall and A patches prescribe distributed tractions. No tool, bearing, fastener or slip model.
"""
import argparse
import math
import ngsolve as ng
from netgen.occ import Glue, OCCGeometry
import mill_plates as p
import mill_structure as ms


def solve(d, h, four, pocket='all', modes=0, upper=None):
    shop = p.Shop()
    p.base(shop, d)
    base = p.welded(shop.pieces, 'base')
    s = d['skin']
    assert len(base.solids) == 1
    print('welded steel kg', base.mass*p.STEEL, flush=True)
    # The production fill is aft of Y92. Keep it in both lower boxes.
    fill = []
    y0, y1 = {'all':(92,700-s), 'front':(142,391), 'rear':(403,602), 'both':(142,602)}[pocket]
    for sign in (() if d['fill']=='none' else (-1, 1)):
        x0, x1=sorted((sign*(p.CENTRE+s), sign*(p.HALF-s)))
        fill += list((p.box(x0, y0, -580, x1, y1, -90-d['seat'])-base).solids)
    if upper:
        p.walls(shop, d)
        wall = p.welded(shop.pieces, 'walls')
        if upper != "dry":
            for body in p.filling(d, [base, wall]):
                if body.center.z < 0:
                    continue
                if upper == 'all':
                    fill.append(body)
                else:
                    lo, hi = {"front":(-150,226), "back":(238,685), "nose":(-150,0),
                              "first":(12,226), "middle":(238,446)}[upper]
                    clipped = body * p.box(-400, lo, 0, 400, hi, 334)
                    fill.extend(q for q in clipped.solids if q.mass > 1)
        # Approximate clamped joint. Use the complete interface rather than
        # a second set of compliance elements in this comparative screen.
        base = (base + wall).UnifySameDomain()
        assert len(base.solids) == 1
    print('combined steel kg',base.mass*p.STEEL,flush=True)
    print('mineral kg', sum(q.mass for q in fill)*ms.MINERAL[2]*1000, flush=True)
    for q in fill:
        q.mat('fill')

    # Both trunnion seats and distributed wall reaction patches
    pads = []
    for sign in (-1, 1):
        faces = [(x, y, 13, 13, -90) for x, y in p.A_FEET]
        if upper:
            faces.extend((p.Y_RAIL,y,15,75,p.TOP) for y in p.Y_BLOCKS)
        else:
            faces.extend((321,y,40,40,-90) for y in p.PITS)
        for x, y, a, b, z in faces:
            q = p.box(sign*x-a, y-b, z-12, sign*x+a, y+b, z)
            base -= q
            q.mat('steel')
            pads.append(q)
    base.mat('steel')
    whole = Glue([base]+pads+fill)
    for f in whole.faces:
        c = f.center
        if abs(c.z+600) < .001:
            f.name = 'floor'
        if upper and abs(c.z-p.TOP)<.001 and abs(abs(c.x)-p.Y_RAIL)<.01 and min(abs(c.y-y) for y in p.Y_BLOCKS)<.01:
            f.name = "rail"
        if abs(c.z+90) > .001:
            continue
        if abs(abs(c.x)-337.5) < 30 and abs(abs(c.y)-49) < .01:
            f.name = 'right' if c.x > 0 else 'left'
            f.maxh = 8.
        if abs(abs(c.x)-321) < .01 and min(abs(c.y-y) for y in p.PITS) < .01:
            ends = {160:'front', 632:'rear', 287:'second', 507:'fourth'}
            f.name = ends.get(round(c.y), 'wall') if c.x > 0 else 'wall'
    with ng.TaskManager():
        mesh = ng.Mesh(OCCGeometry(whole).GenerateMesh(maxh=h, grading=.4))
        print('mesh', mesh.ne, flush=True)
        V = ng.VectorH1(mesh, order=1 if modes else 2)
        u, v = V.TnT()
        E = mesh.MaterialCF({'steel': ms.WELDED[0], 'fill': d.get('bed_modulus', ms.MINERAL[0])})
        nu = mesh.MaterialCF({'steel': ms.WELDED[1], 'fill': ms.MINERAL[1]})
        G = E/(2*(1+nu))
        lam = 2*G*nu/(1-2*nu)

        def energy(a, b):
            return 2*G*ng.InnerProduct(ng.Sym(ng.Grad(a)), ng.Sym(ng.Grad(b)))+lam*ng.div(a)*ng.div(b)
        L = ng.BilinearForm(V, symmetric=True)
        L += energy(u, v)*ng.dx
        feet = ng.CF(0)
        for x in (-315, 315):
            for y in (-285, 185, 655):
                if y == 185 and four:
                    continue
                feet += ng.IfPos(45**2-(ng.x-x)**2-(ng.y-y)**2, 1, 0)
        L += feet*ms.FOOT*1000/(math.pi*45**2)*u*v*ng.ds('floor')
        L.Assemble()
        inv = L.mat.Inverse(V.FreeDofs(), inverse='sparsecholesky')

        def patch(name, xc, yc, area):
            """Three unit forces then three unit couples about the patch centroid."""
            ds = ng.ds(name)
            x, y = ng.x-xc, ng.y-yc
            def integral(c):
                return ng.Integrate(ng.CF(c)*ds, mesh)
            assert abs(integral(1)-area) < .001 and max(abs(integral(c)) for c in (x, y, x*y)) < .001
            return [v[i]/area*ds for i in range(3)]+[y*v[2]/integral(y*y)*ds, -x*v[2]/integral(x*x)*ds, x*v[1]/integral(x*x)*ds]

        rx, ry, rz, rm, rp, rt = patch('right', 337.5, 0, 2704)
        lx, ly, lz, lm, lp, lt = patch('left', -337.5, 0, 2704)
        if upper:
            import mill_bed_modes
            yc = sum(p.Y_BLOCKS)/len(p.Y_BLOCKS)
            wx, wy, wz, wm, wp, wt = patch('rail', 0, yc, 18000)
            z = 120 - p.TOP
            cases = {
                'loop X': [(1,rx),(115,rp),(95/675,lz),(-95/675,rz),(-1,wx),(-z,wp),(-yc,wt)],
                'loop Y': [(.5,ry),(.5,ly),(-105,rm),(-105,lm),(-1,wy),(z,wm)]
            }
            key = ('empty' if d['fill']=='none' else pocket)+'-'+upper
            return mill_bed_modes.modes(mesh,V,L,inv,energy,cases,modes,h,key)
        yc = sum(p.PITS)/len(p.PITS)
        wx, wy, wz, wm, wp, wt = patch('wall|front|rear|second|fourth', 0, yc, 64000)
        fx, fy, fz, fm, fp, ft = patch('front', 321, 160, 6400)
        bx, by, bz, bm, bp, bt = patch('rear', 321, 632, 6400)
        s2 = patch("second", 321, 287, 6400)
        s4 = patch("fourth", 321, 507, 6400)
        # At Z=120 the X force puts 115 N mm per N into the locating
        # carrier. A 95 N mm couple across the 675 mm span accounts for
        # the remaining offset. Cancel the wall reaction's yaw about Z.
        # Y shares the full 210 mm lever equally across the two sides.
        cases = {'loop X':[(1, rx), (115, rp), (95/675, lz), (-95/675, rz), (-1, wx), (-210, wp), (-yc, wt)],
               'loop Y':[(.5, ry), (.5, ly), (-105, rm), (-105, lm), (-1, wy), (210, wm)],
               'spread':[(1, rx), (-1, lx), (115, rp), (-115, lp)],
               'yaw':[(1, ry), (-1, ly), (-115, rm), (115, lm), (-675, wt)],
               'front roll':[(100, fm)], 'front pitch':[(100, fp)], 'rear roll':[(100, bm)], 'rear pitch':[(100, bp)],
               'second lift':[(1, s2[2])], 'fourth lift':[(1, s4[2])], 'second pitch':[(100, s2[4])], 'fourth pitch':[(100, s4[4])],
               'front lift':[(1, fz)], 'rear lift':[(1, bz)],
               'right X':[(1, rx), (115, rp)], 'right Y':[(1, ry), (-210, rm)]}
        # A 100 Nm pure couple, reacted at the wall seats. Separate roll
        # about A, overturning of the complete span and in-plane yaw.
        moments = {
            "roll X": [(50, rm), (50, lm), (-100, wm)],
            "pitch Y": [(100/675, lz), (-100/675, rz), (-100, wp)],
            "yaw Z": [(100/675, ry), (-100/675, ly), (-100, wt)],
            "right pitch": [(100, rp), (-100, wp)],
            "right yaw": [(100, rt), (-100, wt)],
            "seat counter-twist": [(100, rm), (-100, lm)],
        }
        if modes:
            import mill_bed_modes
            return mill_bed_modes.modes(mesh, V, L, inv, energy, cases, modes, h,
                                        'empty' if d['fill']=='none' else pocket)
        cases.update(moments)
        for name, terms in cases.items():
            f = ng.LinearForm(V)
            for coeff, term in terms:
                f += coeff*term
            f.Assemble()
            sol = ng.GridFunction(V)
            sol.vec.data = inv*f.vec
            # Work per force squared for a unit load. A 100 mm lever gives
            # the motion at 100 mm under 100 Nm, or 10 times that value in urad.
            motion = 1e6*ng.InnerProduct(sol.vec, f.vec)
            assert math.isfinite(motion) and motion > 0
            if name in moments or name.endswith(('roll', 'pitch')):
                print(name, round(10*motion, 5), 'urad/100Nm', flush=True)
            else:
                print(name, round(motion, 5), 'um/kN', flush=True)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--before", action="store_true", help="Original four ribs per side")
    ap.add_argument("--four", action="store_true", help="No support from either middle foot")
    ap.add_argument("--size", type=float, default=46.)
    ap.add_argument("--web", type=float, choices=[12., 15., 20.], help="Relocated ledge rib thickness in mm")
    ap.add_argument("--shift", action="store_true", help="Move first tunnel rib up the tray")
    ap.add_argument("--returns", action="store_true", help="Add one inner return per ledge rib")
    ap.add_argument("--empty", action="store_true", help="Remove mineral casting from the lower boxes")
    ap.add_argument("--pocket", choices=["all", "front", "rear", "both"], default="all")
    ap.add_argument("--modes", type=int, default=0, help="Use linear elements for a modal screen")
    ap.add_argument("--upper", choices=["dry","all","front","back","nose","first","middle"],
                    help="Include upper walls with the indicated fill in the modal screen")
    ap.add_argument("--techcon", action="store_true", help="Test the 42.5 GPa midpoint instead of 35 GPa")
    args = ap.parse_args()
    if args.upper and not args.modes:
        ap.error("--upper requires --modes")
    ng.SetNumThreads(3)
    design = dict(ms.PRE_BED if args.before else ms.R15)
    if args.techcon:
        design["bed_modulus"] = 42500.
    if args.empty:
        design['fill'] = 'none'
    if args.web:
        design["bed_web"] = args.web
    if args.returns and not design.get("bed_web"):
        ap.error("The return requires a relocated ledge rib")
    design.update(bed_shift=args.shift, bed_return=args.returns)
    solve(design, args.size, args.four, args.pocket, args.modes, args.upper)
