# SPDX-License-Identifier: MIT OR Apache-2.0
"""Draw the actual Y=0 sections of the A cartridges. All model units are mm."""
from pathlib import Path
import mill_structure as ms
import mill_plates as p
import mill_trunnion as tr

ink = "#172f43"
palette = dict(shaft="#edac4d", fixed="#ccd9e0", bearing="#3486b7", seal="#637685",
               yoke="#7891a1", collar="#95a8b5", lock="#c15c41", piston="#c15c41",
               padIn="#36a887", padOut="#36a887", encoder="#9368b0", wheel="#829eab",
               tie="#465664", guard="#dee7eb", belt="#334958", cradle="#d8bd94")
svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="1600" height="1193" viewBox="0 0 1600 1193">',
       '<rect width="1600" height="1193" fill="#f5f8fa"/>',
       '<g font-family="Segoe UI,Arial,sans-serif">']


def text(x, y, s, size=20, weight=400, colour=ink, align="start"):
    svg.append(f'<text x="{x}" y="{y}" font-size="{size}" font-weight="{weight}" '
               f'fill="{colour}" text-anchor="{align}">{s}</text>')


def section(q, side):
    # Section is a polygon in this meridian. Reconnect unoriented OCC edges.
    a, b = sorted((side*207, side*500))
    cut = q.solid * p.box(a, 0, -95, b, 1, 145)
    path = []
    for face in cut.faces:
        lo, hi = face.bounding_box
        if max(abs(lo[1]), abs(hi[1])) > .0001:
            continue
        for wire in face.wires:
            def point(v):
                return (round(v[0], 4), round(v[2], 4))
            edges = [(point(e.start), point(e.end)) for e in wire.edges]
            start, tip = edges.pop()
            points = [start, tip]
            while edges:
                j = next(i for i, edge in enumerate(edges) if tip in edge)
                u, v = edges.pop(j)
                tip = v if tip == u else u
                points.append(tip)
            assert tip == start
            path.append("M" + " ".join(f"{x:g},{z:g}" for x,z in points[:-1]) + "Z")
    if path:
        role = "cradle" if q.part == "cradle" else q.role
        svg.append(f'<path d="{" ".join(path)}" fill="{palette[role]}" stroke="{ink}" '
                   f'stroke-width=".32" fill-rule="evenodd"><title>{q.name}</title></path>')


def label(x, y, n):
    svg.append(f'<circle cx="{x}" cy="{y}" r="14" fill="{ink}" stroke="white" stroke-width="1.5"/>')
    text(x,y+6,str(n),17,700,"white","middle")


def draw():
    shop = p.Shop()
    p.cradle(shop, ms.DESIGN)
    parts = tr.parts() + shop.pieces
    text(48,54,"A axis   /   Bearing carriers and disc clamps",38,700)
    text(48,90,"Vertical section through the shaft centres   ·   Y = 0   ·   A = 0°   ·   Clamps released   ·   Dimensions in mm",22)
    for s, cx, title in [(-1,401,"LEFT    /    Floating end"),(1,1199,"RIGHT    /    Locating end")]:
        svg.append(f'<rect x="{cx-375}" y="117" width="750" height="650" rx="14" fill="white"/>')
        text(cx-345,161,title,25,700)
        def x(at):
            return round(cx + s*(at-353.5)*2.4, 2)
        def y(at):
            return round(476-(at-25)*2.4, 2)
        svg.append(f'<g transform="translate({x(0)},536) scale(2.4,-2.4)">')
        for q in parts:
            if q.solid.center.x*s > 0:
                section(q, s)
        svg.append('</g>')
        svg.append(f'<path d="M{cx-366},476h732" stroke="{ink}" stroke-dasharray="14 5 3 5"/>')
        for n, at, z in [(1,262,99),(2,271,111),(3,305,76),(4,324,15),
                         (5,333 if s<0 else 356,68),(6,448,112)]:
            label(x(at), y(-5 if n == 4 and s < 0 else z), n)
        if s < 0:
            label(x(394),y(69),7)
        text(cx,797,"NU 1016    /    22 wide    /    Ø40 service passage" if s<0
             else "7016 ACD    /    back-to-back pair    /    44 wide",20,600,ink,"middle")
        text(cx,826,"Belt side     ←         |         →     Cradle" if s<0 else
             "Cradle     ←         |         →     Belt side",17,400,"#526c7c","middle")
    for i,(a,b) in enumerate([
            ("Integral brake disc","Ø164 × 10. The gold disc turns with the journal."),
            ("Silver clamp assembly","Ø180 collar, Ø178 yoke. Green linings grip the disc."),
            ("Bearing envelopes","Ø80 bore and Ø125 OD. Rolling elements omitted."),
            ("Flanged journal","The cradle bolts to the inboard face with eight M10s."),
            ("Inner locknut","M70 × 2 and a ground spacer retain the inner ring."),
            ("Driven belt pulley","108 teeth, 8 mm pitch. The motor pinion has 18 teeth."),
            ("Left output encoder","The purple ring sits behind the floating cartridge.")]):
        col, row = divmod(i,4)
        x, y = 58+col*796, 895+row*68
        label(x,y-6,i+1)
        text(x+27,y,a,21,700)
        text(x+27,y+26,b,19)
    text(881,1099,"Design review only",21,700,"#a94a30")
    text(881,1125,"Nominal gaps are 0.20 per lining and 0.05 radial at the sleeve.",19)
    text(48,1173,"Section from the CAD solids  ·  Clipped beyond the carriers  ·  Off-plane bolts, hydraulic details and belt teeth omitted",17,400,"#526c7c")
    svg.append("</g></svg>")
    path = Path(__file__).resolve().parents[1] / "machines" / "a_section.svg"
    path.write_text("\n".join(svg)+"\n", encoding="utf8", newline="\n")


if __name__ == "__main__":
    draw()
