#!/usr/bin/env python3
"""Draw web-flasher/usb-port.svg: the controller seen from the front, with the USB-C plug going
into the ESP port, for the browser flasher page. Also web-flasher/board-v2.svg: the same without
the plug, for the board choice. (V1: tools/flasher_drawing_v1.py.)

The outline, display window, encoder hole and button hole are the real front face of the 123 mm
housing (SG-PCB-V2 repo: V2/housing/assembly_in_place/..., PCB coordinates), so positions match the CAD. On top: a 20 mm
knob over the encoder, the screen with a hint of the UI, and a USB-C plug + arrow at the ESP
USB-C port (bottom long side, x = USB_ESP.xc in V2/housing/cad/sg64_parts.py).

    python3 tools/flasher_drawing.py
"""
import re
from collections import defaultdict
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
# The hardware lives in its own repo, cloned next to this one (../SG-PCB-V2)
HW = ROOT.parent / "SG-PCB-V2"
STL = HW / "V2/housing/assembly_in_place/housing_123mm_elbow-fitted-first/front_123mm_elbow-fitted-first.stl"
CAD = HW / "V2/housing/cad/sg64_parts.py"
OUT = ROOT / "web-flasher/usb-port.svg"
OUT_BOARD = ROOT / "web-flasher/board-v2.svg"   # same without the plug: board choice on the page

KNOB_D = 20.0          # knob drawn over the encoder (mm)
ACCENT = "#2bb04a"     # readable on light and dark page backgrounds


def front_face_loops():
    """Boundary loops of the front face (triangles in the top plane), largest first."""
    data = STL.read_bytes()
    n = int.from_bytes(data[80:84], "little")
    tri = np.frombuffer(data[84:84 + n * 50], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))["v"]
    top = tri[:, :, 2].max()
    face = np.round(tri[(np.abs(tri[:, :, 2] - top) < 1e-3).all(1)][:, :, :2].astype(float), 3)
    count = defaultdict(int)
    for t in face:
        for i in range(3):
            count[tuple(sorted((tuple(t[i]), tuple(t[(i + 1) % 3]))))] += 1
    adj = defaultdict(list)
    for (a, b), c in count.items():
        if c == 1:   # boundary edge
            adj[a].append(b)
            adj[b].append(a)
    seen, loops = set(), []
    for start in adj:
        if start in seen:
            continue
        loop, prev, cur = [start], None, start
        seen.add(start)
        while True:
            nxt = [q for q in adj[cur] if q != prev and q not in seen]
            if not nxt:
                break
            prev, cur = cur, nxt[0]
            seen.add(cur)
            loop.append(cur)
        loops.append(np.array(loop))
    return sorted(loops, key=lambda L: -np.ptp(L[:, 0]) * np.ptp(L[:, 1]))


def cad_value(pattern):
    m = re.search(pattern, CAD.read_text(), re.M)
    if not m:
        raise SystemExit(f"not found in {CAD.name}: {pattern}")
    return [float(x) for x in m.groups()]


def path(loop):
    # Front view: x to the right, PCB +y up -> SVG y = -y
    pts = " ".join(f"{x:.2f},{-y:.2f}" for x, y in loop)
    return f"M{pts}Z"


def main():
    OUT.write_text(drawing(True))
    OUT_BOARD.write_text(drawing(False))
    print(f"wrote {OUT.relative_to(ROOT)} and {OUT_BOARD.relative_to(ROOT)}")


def drawing(with_plug):
    outline, window, button, encoder = front_face_loops()[:4]
    usb_x = cad_value(r"^USB_ESP\s*=\s*dict\(xc=([-\d.]+)")[0]
    enc_x, enc_y = cad_value(r"^ENC\s*=\s*\(([-\d.]+),\s*([-\d.]+)\)")
    btn_x, btn_y = button[:, 0].mean(), button[:, 1].mean()
    btn_r = np.ptp(button[:, 0]) / 2

    x0, x1 = outline[:, 0].min(), outline[:, 0].max()
    top, bottom = -outline[:, 1].max(), -outline[:, 1].min()     # SVG y of the long edges
    wx0, wx1 = window[:, 0].min(), window[:, 0].max()
    wy0, wy1 = -window[:, 1].max(), -window[:, 1].min()

    # USB-C plug below the bottom edge, pointing up into the port
    plug_w, plug_h, tongue_w, tongue_h, gap = 12.0, 15.0, 8.4, 3.0, 9.0
    plug_top = bottom + gap
    vb_x0, vb_x1 = x0 - 3, x1 + 3
    vb_y0, vb_y1 = top - 3, (plug_top + plug_h + 12) if with_plug else bottom + 3

    s = []
    s.append(f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="{vb_x0:.1f} {vb_y0:.1f} {vb_x1 - vb_x0:.1f} {vb_y1 - vb_y0:.1f}" '
             'role="img" aria-label="' + ("Plug the USB-C cable into the port on the long side, below the display" if with_plug
                                           else "The One (SG PCB V2): display, knob and START button side by side") + '">')
    s.append('<defs><radialGradient id="knob" cx="40%" cy="35%" r="70%"><stop offset="0" stop-color="#9aa09a"/>'
             '<stop offset="1" stop-color="#3a3e3a"/></radialGradient>'
             f'<marker id="head" viewBox="0 0 10 10" refX="5" refY="5" markerWidth="4" markerHeight="4" orient="auto">'
             f'<path d="M0,0L10,5L0,10Z" fill="{ACCENT}"/></marker></defs>')
    # housing with the window, knob and button holes as holes
    s.append(f'<path d="{path(outline)}{path(window)}{path(button)}{path(encoder)}" fill="#2e322e" fill-rule="evenodd" '
             'stroke="#141614" stroke-width="0.5"/>')
    # screen with a hint of the UI
    s.append(f'<path d="{path(window)}" fill="#050605"/>')
    cx, cy = (wx0 + wx1) / 2, (wy0 + wy1) / 2
    s.append(f'<text x="{cx:.1f}" y="{cy + 1:.1f}" font-family="system-ui,sans-serif" font-size="8" font-weight="600" '
             f'fill="#e8ece8" text-anchor="middle">1000<tspan font-size="3.5" fill="#8a908a" dx="1.2">RPM</tspan></text>')
    s.append(f'<rect x="{wx0 + 6:.1f}" y="{cy + 4.5:.1f}" width="{wx1 - wx0 - 12:.1f}" height="0.6" rx="0.3" fill="{ACCENT}"/>')
    # knob over the encoder, with a pointer line
    ky = -enc_y
    s.append(f'<circle cx="{enc_x:.2f}" cy="{ky:.2f}" r="{KNOB_D / 2:.1f}" fill="url(#knob)" stroke="#141614" stroke-width="0.5"/>')
    s.append(f'<line x1="{enc_x:.2f}" y1="{ky - 3:.2f}" x2="{enc_x:.2f}" y2="{ky - KNOB_D / 2 + 1.5:.2f}" stroke="#e8ece8" '
             'stroke-width="0.9" stroke-linecap="round"/>')
    # start button with its LED ring
    s.append(f'<circle cx="{btn_x:.2f}" cy="{-btn_y:.2f}" r="{btn_r - 0.3:.2f}" fill="#9aa09a" stroke="#141614" stroke-width="0.5"/>')
    s.append(f'<circle cx="{btn_x:.2f}" cy="{-btn_y:.2f}" r="{btn_r - 2.2:.2f}" fill="none" stroke="{ACCENT}" stroke-width="0.8" opacity="0.8"/>')
    s.append(f'<circle cx="{btn_x:.2f}" cy="{-btn_y:.2f}" r="{btn_r - 3.4:.2f}" fill="#c4c9c4"/>')
    if not with_plug:
        s.append("</svg>")
        return "\n".join(s) + "\n"
    # port opening on the edge (highlighted)
    s.append(f'<rect x="{usb_x - 4.65:.2f}" y="{bottom - 0.9:.2f}" width="9.3" height="1.8" rx="0.9" fill="{ACCENT}"/>')
    # plug: metal tongue, overmold, cable
    s.append(f'<rect x="{usb_x - tongue_w / 2:.2f}" y="{plug_top - tongue_h:.2f}" width="{tongue_w}" height="{tongue_h}" rx="1.2" '
             'fill="#c9ccc9" stroke="#6b706b" stroke-width="0.4"/>')
    s.append(f'<rect x="{usb_x - plug_w / 2:.2f}" y="{plug_top:.2f}" width="{plug_w}" height="{plug_h}" rx="2.5" fill="#4a4f4a" '
             'stroke="#141614" stroke-width="0.5"/>')
    s.append(f'<rect x="{usb_x - 2.2:.2f}" y="{plug_top + plug_h:.2f}" width="4.4" height="10" fill="#4a4f4a"/>')
    # arrow pointing into the port, next to the plug
    ax = usb_x + plug_w / 2 + 5
    s.append(f'<line x1="{ax:.2f}" y1="{plug_top + plug_h - 1:.2f}" x2="{ax:.2f}" y2="{bottom + 2.2:.2f}" stroke="{ACCENT}" '
             'stroke-width="1.6" stroke-linecap="round" marker-end="url(#head)"/>')
    s.append(f'<text x="{ax + 3.5:.2f}" y="{plug_top + 6:.2f}" font-family="system-ui,sans-serif" font-size="5" font-weight="700" '
             f'fill="{ACCENT}">USB-C</text>')
    s.append(f'<text x="{ax + 3.5:.2f}" y="{plug_top + 11.5:.2f}" font-family="system-ui,sans-serif" font-size="3.8" '
             'fill="#8a908a">this port, under the display</text>')
    s.append("</svg>")
    return "\n".join(s) + "\n"


if __name__ == "__main__":
    main()
