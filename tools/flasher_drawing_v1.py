#!/usr/bin/env python3
"""Draw the V1 controller (original SG98 remote: the side-clamp box) for the browser flasher page,
in the style of web-flasher/usb-port.svg (V2, tools/flasher_drawing.py):

    web-flasher/usb-port-v1.svg   with the USB-C plug going into the port underneath
    web-flasher/board-v1.svg      just the box, for the board choice

Seen from the front-right and slightly from below (like a photo of the mounted box, but low enough
to show the bottom): display and START on the front, the knob on the right side, the clamp slot
and the USB-C port in the bottom. Dimensions from the V1 box CAD in the SG-PCB-V2 repo
(V1/3d-print/sidebox-v5_jmc-drive.3mf, knob-lip.stl), copied in below - no files are read.

    python3 tools/flasher_drawing_v1.py
"""
import math
from pathlib import Path

ACCENT = "#2bb04a"
# Box frame: X right (0 = clamp side, 52.8 = knob side), Y up (0 = bottom), Z back (0 = front face)
W, H, D = 52.8, 80.0, 112.0
SLOT_X = 14.0                 # clamp slot depth from the left side
SLOT_Z0, SLOT_Z1 = 13.53, 98.43
SLOT_TOP = 77.5
WIN = (8.8, 44.0, 40.3, 70.6, 4.0)       # display window X0 X1 Y0 Y1 radius
BTN = (26.4, 19.0, 10.0)                  # START: X, Y, r
ENC = (36.3, 24.4)                        # encoder on the right side: Y, Z
LIP_R, LIP_T = 18.0, 6.4                  # knob lip ring
KNOB_R, KNOB_T = 15.0, 16.0               # knob body
USB = (45.3, 18.3, 7.0, 12.7)             # USB-C opening in the bottom: X, Z, width (X), length (Z)

TH, PH = math.radians(16), math.radians(12)
ct, st, cp, sp = math.cos(TH), math.sin(TH), math.cos(PH), math.sin(PH)


def P(X, Y, Z):
    zr = -X * st + Z * ct
    return X * ct + Z * st, -(Y * cp - zr * sp)


def M(a, b, c, d, e, f):
    return f'matrix({a:.5f},{b:.5f},{c:.5f},{d:.5f},{e:.4f},{f:.4f})'

# local 2D frames for the three visible faces
FRONT = M(ct, -st * sp, 0, cp, 0, 0)                                   # (X, -Y)
RIGHT = M(st, ct * sp, 0, cp, W * ct, -W * st * sp)                    # (Z, -Y) at X = W
BOTTOM = M(ct, -st * sp, st, ct * sp, 0, 0)                            # (X, Z) at Y = 0


def path(pts):
    return "M" + " ".join(f"{x:.2f},{y:.2f}" for x, y in pts) + "Z"


def hull(points):
    pts = sorted(set((round(x, 3), round(y, 3)) for x, y in points))
    cross = lambda o, a, b: (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, up = [], []
    for q in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], q) <= 0: lo.pop()
        lo.append(q)
    for q in reversed(pts):
        while len(up) >= 2 and cross(up[-2], up[-1], q) <= 0: up.pop()
        up.append(q)
    return lo[:-1] + up[:-1]


def ring(X, Y, Z, r, n=96):
    return [P(X, Y + r * math.sin(t), Z + r * math.cos(t)) for t in (2 * math.pi * i / n for i in range(n))]


def draw(with_plug):
    s = []
    edge = 'stroke="#141614" stroke-width="0.5" stroke-linejoin="round"'
    # inside of the clamp slot, seen through its open bottom: the back wall's inner face
    s.append(f'<path d="{path([P(0, 0, SLOT_Z1), P(SLOT_X, 0, SLOT_Z1), P(SLOT_X, SLOT_TOP, SLOT_Z1), P(0, SLOT_TOP, SLOT_Z1)])}" '
             f'fill="#121412" {edge}/>')
    # the slot's inner wall (faces the clamp side) and ceiling are hidden from this angle
    # bottom: U shape around the slot
    u = [(0, 0), (W, 0), (W, D), (0, D), (0, SLOT_Z1), (SLOT_X, SLOT_Z1), (SLOT_X, SLOT_Z0), (0, SLOT_Z0)]
    s.append(f'<path transform="{BOTTOM}" d="{path(u)}" fill="#1b1e1b" {edge}/>')
    # right side
    s.append(f'<path transform="{RIGHT}" d="{path([(0, 0), (D, 0), (D, -H), (0, -H)])}" fill="#252925" {edge}/>')
    # front: face, display, START
    x0, x1, y0, y1, r = WIN
    bx, by, br = BTN
    s.append(f'<g transform="{FRONT}">')
    s.append(f'<path d="{path([(0, 0), (W, 0), (W, -H), (0, -H)])}" fill="#2e322e" {edge}/>')
    s.append(f'<rect x="{x0}" y="{-y1}" width="{x1 - x0:.1f}" height="{y1 - y0:.1f}" rx="{r}" fill="#050605" {edge}/>')
    cx, cy = (x0 + x1) / 2, -(y0 + y1) / 2
    s.append(f'<text x="{cx:.2f}" y="{cy + 1:.2f}" font-family="system-ui,sans-serif" font-size="8" font-weight="600" '
             f'fill="#e8ece8" text-anchor="middle">550<tspan font-size="3.5" fill="#8a908a" dx="1.2">RPM</tspan></text>')
    s.append(f'<rect x="{x0 + 4:.2f}" y="{cy + 5:.2f}" width="{x1 - x0 - 8:.2f}" height="0.6" rx="0.3" fill="{ACCENT}"/>')
    s.append(f'<circle cx="{bx}" cy="{-by}" r="{br - 0.3:.2f}" fill="#9aa09a" {edge}/>')
    s.append(f'<circle cx="{bx}" cy="{-by}" r="{br - 2.2:.2f}" fill="none" stroke="{ACCENT}" stroke-width="0.8" opacity="0.8"/>')
    s.append(f'<circle cx="{bx}" cy="{-by}" r="{br - 3.4:.2f}" fill="#c4c9c4"/>')
    s.append('</g>')
    # knob on the right side: lip ring, then the knurled body with its end cap
    ey, ez = ENC
    lip0, lip1 = ring(W, ey, ez, LIP_R), ring(W + LIP_T, ey, ez, LIP_R)
    s.append(f'<path d="{path(hull(lip0 + lip1))}" fill="#1e211e" {edge}/>')
    s.append(f'<path d="{path(lip1)}" fill="#2a2e2a" {edge}/>')
    k0, k1 = ring(W + LIP_T, ey, ez, KNOB_R), ring(W + LIP_T + KNOB_T, ey, ez, KNOB_R)
    s.append(f'<path d="{path(hull(k0 + k1))}" fill="#191c19" {edge}/>')
    for i in range(0, 96, 3):
        t = 2 * math.pi * i / 96
        a = P(W + LIP_T, ey + KNOB_R * math.sin(t), ez + KNOB_R * math.cos(t))
        b = P(W + LIP_T + KNOB_T, ey + KNOB_R * math.sin(t), ez + KNOB_R * math.cos(t))
        s.append(f'<line x1="{a[0]:.2f}" y1="{a[1]:.2f}" x2="{b[0]:.2f}" y2="{b[1]:.2f}" stroke="#363b36" stroke-width="0.4"/>')
    s.append(f'<path d="{path(k1)}" fill="url(#knob)" {edge}/>')

    pts = [P(x, y, z) for x in (0, W) for y in (0, H) for z in (0, D)] + lip0 + lip1 + k0 + k1
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    if with_plug:
        ux, uz, uw, ul = USB
        s.append(f'<rect transform="{BOTTOM}" x="{ux - uw / 2}" y="{uz - ul / 2}" width="{uw}" height="{ul}" rx="2" '
                 f'fill="{ACCENT}" stroke="{ACCENT}" stroke-width="0.4"/>')
        port = P(ux, 0, uz)
        # lowest point of the box at the port's x: the far bottom edge
        a, b = P(0, 0, D), P(W, 0, D)
        edge_y = a[1] + (b[1] - a[1]) * (port[0] - a[0]) / (b[0] - a[0])
        plug_w, plug_h, tongue_w, tongue_h = 12.0, 15.0, 8.4, 3.0
        plug_top = edge_y + 12
        px = port[0]
        s.append(f'<line x1="{px:.2f}" y1="{plug_top - tongue_h - 1:.2f}" x2="{px:.2f}" y2="{port[1] + 2:.2f}" '
                 f'stroke="{ACCENT}" stroke-width="0.7" stroke-dasharray="1.6 1.4"/>')
        s.append(f'<rect x="{px - tongue_w / 2:.2f}" y="{plug_top - tongue_h:.2f}" width="{tongue_w}" height="{tongue_h}" '
                 'rx="1.2" fill="#c9ccc9" stroke="#6b706b" stroke-width="0.4"/>')
        s.append(f'<rect x="{px - plug_w / 2:.2f}" y="{plug_top:.2f}" width="{plug_w}" height="{plug_h}" rx="2.5" '
                 f'fill="#4a4f4a" {edge}/>')
        s.append(f'<rect x="{px - 2.2:.2f}" y="{plug_top + plug_h:.2f}" width="4.4" height="10" fill="#4a4f4a"/>')
        ax = px + plug_w / 2 + 5
        s.append(f'<line x1="{ax:.2f}" y1="{plug_top + plug_h - 1:.2f}" x2="{ax:.2f}" y2="{edge_y + 3:.2f}" '
                 f'stroke="{ACCENT}" stroke-width="1.6" stroke-linecap="round" marker-end="url(#head)"/>')
        s.append(f'<text x="{ax + 3.5:.2f}" y="{plug_top + 6:.2f}" font-family="system-ui,sans-serif" font-size="5" '
                 f'font-weight="700" fill="{ACCENT}">USB-C</text>')
        s.append(f'<text x="{ax + 3.5:.2f}" y="{plug_top + 11.5:.2f}" font-family="system-ui,sans-serif" font-size="3.8" '
                 'fill="#8a908a">underneath, below the knob</text>')
        xs += [ax + 3.5 + 50, px - plug_w / 2]
        ys += [plug_top + plug_h + 10]

    vx0, vx1, vy0, vy1 = min(xs) - 3, max(xs) + 3, min(ys) - 3, max(ys) + 3
    label = ("Original SG98 remote: plug the USB-C cable into the port underneath, below the knob" if with_plug
             else "Original SG98 remote (SG PCB V1): side-clamp box, display and START button on the front, knob on the side")
    head = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="{vx0:.1f} {vy0:.1f} {vx1 - vx0:.1f} {vy1 - vy0:.1f}" '
            f'role="img" aria-label="{label}">',
            '<defs><radialGradient id="knob" cx="40%" cy="35%" r="70%"><stop offset="0" stop-color="#9aa09a"/>'
            '<stop offset="1" stop-color="#3a3e3a"/></radialGradient>'
            '<marker id="head" viewBox="0 0 10 10" refX="5" refY="5" markerWidth="4" markerHeight="4" orient="auto">'
            f'<path d="M0,0L10,5L0,10Z" fill="{ACCENT}"/></marker></defs>']
    return "\n".join(head + s + ["</svg>"]) + "\n"


def main():
    web = Path(__file__).resolve().parent.parent / "web-flasher"
    (web / "usb-port-v1.svg").write_text(draw(True))
    (web / "board-v1.svg").write_text(draw(False))
    print("wrote web-flasher/usb-port-v1.svg and web-flasher/board-v1.svg")


if __name__ == "__main__":
    main()
