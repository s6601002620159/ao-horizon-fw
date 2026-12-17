#!/usr/bin/env python3
"""Draw where the bring-up parts are on AO-Horizon Rev A (top view and bottom view).

  python3 -I tools/board_map.py <AO-Horizon.kicad_pcb> docs/board_map.png

Positions, sides, outline and pad numbers come from the kicad_pcb. The bottom view
is mirrored left-right, as you see the board after flipping it over its long side.
"""
import math, re, sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

txt = open(sys.argv[1], encoding='utf-8').read()


def parse(s):
    tok = re.compile(r'\(|\)|"(?:[^"\\]|\\.)*"|[^\s()]+')
    stack = [[]]
    for m in tok.finditer(s):
        t = m.group(0)
        if t == '(':
            stack.append([])
        elif t == ')':
            x = stack.pop()
            stack[-1].append(x)
        else:
            stack[-1].append(t[1:-1] if t.startswith('"') else t)
    return stack[0][0]


root = parse(txt)


def child(node, name):
    for it in node:
        if isinstance(it, list) and it and it[0] == name:
            return it
    return None


fps = {}
edges = []
for it in root:
    if not isinstance(it, list) or not it:
        continue
    if it[0] == 'footprint':
        at = child(it, 'at')
        layer = child(it, 'layer')[1]
        ref = next(p[2] for p in it if isinstance(p, list) and p and p[0] == 'property' and p[1] == 'Reference')
        x, y = float(at[1]), float(at[2])
        rot = float(at[3]) if len(at) > 3 else 0.0
        pads = {}
        for p in it:
            if isinstance(p, list) and p and p[0] == 'pad':
                pat = child(p, 'at')
                px, py = float(pat[1]), float(pat[2])
                a = math.radians(-rot)  # KiCad: y down, rotation counter-clockwise on screen
                pads[p[1]] = (x + px * math.cos(a) - py * math.sin(a), y + px * math.sin(a) + py * math.cos(a))
        fps[ref] = dict(x=x, y=y, rot=rot, layer=layer, pads=pads)
    if it[0] in ('gr_line', 'gr_arc', 'gr_rect', 'gr_circle', 'gr_poly') and child(it, 'layer') and child(it, 'layer')[1] == 'Edge.Cuts':
        pts = []
        for key in ('start', 'mid', 'end', 'center'):
            c = child(it, key)
            if c:
                pts.append((float(c[1]), float(c[2])))
        if it[0] == 'gr_rect' and len(pts) == 2:
            (x0, y0), (x1, y1) = pts
            pts = [(x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0)]
        if it[0] == 'gr_poly':
            pts = [(float(q[1]), float(q[2])) for q in child(it, 'pts') if isinstance(q, list) and q[0] == 'xy']
            pts.append(pts[0])
        edges.append(pts)

allp = [p for e in edges for p in e]
xmin, xmax = min(p[0] for p in allp), max(p[0] for p in allp)
ymin, ymax = min(p[1] for p in allp), max(p[1] for p in allp)

LABELS = {
    'CN601': 'USB-C (power + USB)', 'CN602': 'CN602 debug: SWD + console\n(Pixhawk Debug Mini 6-pin)',
    'B901': 'B901 RESET', 'B902': 'B902 BOOT0 (H743)',
    'TP601': 'TP601 VREF 3V3', 'TP602': 'TP602 F1 TX', 'TP603': 'TP603 SWDIO', 'TP604': 'TP604 SWCLK',
    'TP605': 'TP605 RESET', 'TP606': 'TP606 GND',
    'TP101': 'TP101 +3V3', 'TP102': 'TP102 +5V', 'TP103': 'TP103 +3V3A', 'TP104': 'TP104 GND',
    'U201': 'U201 H743', 'U301': 'U301 F100', 'CN101': 'CN101 power module', 'CN705': 'CN705 GPS1',
    'CN701': 'CN701 TEL1', 'CN702': 'CN702 TEL2', 'CN703': 'CN703 I2C', 'CN704': 'CN704 TEL3/rangefinder',
    'CN706': 'CN706 RC IN', 'CN801': 'CN801 AUX1-4', 'SD1': 'SD1 microSD', 'D901': 'D901 main RGB', 'D902': 'D902 IO RGB',
}
TP_COLOR = '#d62728'

fig = plt.figure(figsize=(17, 11))
gs = fig.add_gridspec(2, 3, height_ratios=[2.2, 1], width_ratios=[1, 1, 0.9])
axes = [fig.add_subplot(gs[0, 0]), fig.add_subplot(gs[0, 1])]
HOT = ('CN602', 'B902', 'B901', 'CN601')
for ax, side in zip(axes, ('F.Cu', 'B.Cu')):
    mir = side == 'B.Cu'

    def X(x, mir=mir):
        return (xmax + xmin - x) if mir else x

    for e in edges:
        ax.plot([X(p[0]) for p in e], [p[1] for p in e], color='0.3', lw=1.2)
    for ref, f in fps.items():
        if f['layer'] == side:
            ax.plot(X(f['x']), f['y'], '.', color='0.8', ms=3)
    for ref, lab in LABELS.items():
        f = fps.get(ref)
        if not f or f['layer'] != side:
            continue
        if ref.startswith('TP6'):
            ax.plot(X(f['x']), f['y'], 'o', color=TP_COLOR, ms=5)
            continue
        if ref.startswith('TP1'):
            ax.plot(X(f['x']), f['y'], 's', color='#ff7f0e', ms=6)
            ax.annotate(lab, (X(f['x']), f['y']), xytext=(X(f['x']) - 1.5, f['y'] + 2.2), fontsize=8.5,
                        color='#d35400', fontweight='bold', ha='right' if ref == 'TP103' else 'center')
            continue
        hot = ref in HOT
        col = TP_COLOR if hot else '#1f77b4'
        ax.plot(X(f['x']), f['y'], 'o', color=col, ms=7 if hot else 4)
        lab1 = lab.split('\n')[0]
        if ref in ('CN704', 'CN702'):  # crowded GH row: stagger
            off = (0, 3.0 if ref == 'CN704' else 5.0)
        elif ref == 'B902':
            off = (-2, -1.5)
        else:
            off = (1.5, -1.2)
        ax.annotate(lab1, (X(f['x']), f['y']), xytext=(X(f['x']) + off[0], f['y'] + off[1]),
                    fontsize=9 if hot else 7.5, color=col, ha='right' if off[0] < 0 else 'left',
                    fontweight='bold' if hot else 'normal',
                    arrowprops=dict(arrowstyle='-', color=col, lw=0.6) if ref in ('CN704', 'CN702') else None)
    if not mir:
        ax.add_patch(Rectangle((174.5, 105), 6, 15, fill=False, ec=TP_COLOR, lw=1.2, ls='--'))
        ax.annotate('F100 SWD pads\n(zoom below)', (174.5, 120), xytext=(160, 128), fontsize=9, color=TP_COLOR,
                    fontweight='bold', arrowprops=dict(arrowstyle='->', color=TP_COLOR))
    ax.set_xlim(xmin - 3, xmax + 3)
    ax.set_ylim(ymax + 3, ymin - 6)
    ax.set_aspect('equal')
    ax.set_xticks([])
    ax.set_yticks([])
    ax.set_title(('TOP side (components, USB-C)' if not mir else 'BOTTOM side (flip the board left-right)') +
                 '\n▲ FWD = silkscreen arrow = JST-GH connector edge', fontsize=11)
    ax.annotate('▲ FWD', (X((xmin + xmax) / 2), ymin - 3), ha='center', fontsize=12, color='green', fontweight='bold')

# zoom 1: F100 test pads (top)
axz = fig.add_subplot(gs[1, 0])
for ref in ('TP601', 'TP602', 'TP603', 'TP604', 'TP605', 'TP606'):
    f = fps[ref]
    axz.add_patch(plt.Circle((f['x'], f['y']), 0.75, color=TP_COLOR, alpha=0.85))
    axz.annotate(LABELS[ref], (f['x'] - 0.9, f['y']), xytext=(168.5, f['y']), va='center', ha='left',
                 fontsize=10, fontweight='bold', arrowprops=dict(arrowstyle='-', color='0.5', lw=0.6))
axz.plot([xmax, xmax], [104, 121], color='0.3', lw=2)
axz.text(xmax + 0.4, 112.5, 'board\nedge', fontsize=8, color='0.3', va='center')
axz.set_xlim(168, 185)
axz.set_ylim(120.5, 104.5)
axz.set_aspect('equal')
axz.set_xticks([])
axz.set_yticks([])
axz.set_title('F100 (px4io) SWD test pads, TOP side (1.5 mm pads)\nSWDIO TP603, SWCLK TP604, GND TP606;\nVREF TP601 only with a genuine ST-LINK', fontsize=9.5)

# zoom 2: CN602 (bottom, mirrored)
axc = fig.add_subplot(gs[1, 1])
f = fps['CN602']
names = {'1': 'VREF 3V3 (sense only)', '2': 'H7 TX  -> USB-UART RX', '3': 'H7 RX  <- USB-UART TX',
         '4': 'SWDIO', '5': 'SWCLK', '6': 'GND'}
for n, (px, py) in f['pads'].items():
    if n.isdigit():
        xx = xmax + xmin - px
        axc.add_patch(Rectangle((xx - 0.3, py - 0.8), 0.6, 1.6, color=TP_COLOR))
        axc.text(xx, py - 1.4, n, ha='center', fontsize=10, fontweight='bold')
cx = xmax + xmin - f['x']
for i, n in enumerate('123456'):
    axc.text(cx - 5.5, f['y'] + 3.4 + 1.05 * i, f'pin {n}: {names[n]}', fontsize=9.5, family='monospace')
axc.set_xlim(cx - 6, cx + 6)
axc.set_ylim(f['y'] + 10.2, f['y'] - 3)
axc.set_aspect('equal')
axc.set_xticks([])
axc.set_yticks([])
axc.set_title('CN602 "DBG" JST-SH 1.0 mm 6-pin, BOTTOM side, board flipped\npin 1 = end with the silkscreen triangle;\nsame pinout as the Pixhawk Debug Mini port', fontsize=9.5)

axt = fig.add_subplot(gs[:, 2])
axt.axis('off')
axt.text(0, 1, """First flash, short version (full guide: docs/BRINGUP_TH.md)

0. USB-C only, nothing else plugged in.
   Measure TP102 +5V, TP101 +3V3, TP103 +3V3A
   (orange squares) to TP104 GND.

1. H743 (FMU), SWD on CN602 (bottom):
     tools/swd.sh h7 probe     (16 MHz osc test)
     tools/swd.sh h7 flash-bl
   then over USB-C:
     tools/upload_usb.sh
   no ST-LINK? Option B: hold B902 BOOT0,
   tap B901 RESET, release -> tools/flash_dfu.sh

2. NSH console: 3.3 V USB-UART on CN602
   pin 2 -> adapter RX, pin 3 -> adapter TX,
   pin 6 GND, 57600 8N1:
     tools/nsh.py /dev/ttyUSB0

3. F100 (px4io), SWD on TP603/TP604/TP606:
     tools/swd.sh io probe
     tools/swd.sh io flash-all

Buttons: B901 RESET (top) resets BOTH MCUs.
B902 BOOT0 is on the bottom, under B901.""", va='top', family='monospace', fontsize=9.5)
fig.suptitle('AO-Horizon Rev A: where to connect for the first flash (positions from AO-Horizon.kicad_pcb @2c7ed02)', fontsize=12)
fig.tight_layout()
fig.savefig(sys.argv[2], dpi=100)
for ref in ('CN602', 'B901', 'B902', 'TP601', 'TP602', 'TP603', 'TP604', 'TP605', 'TP606', 'CN601'):
    f = fps[ref]
    print(f"{ref:6s} {f['layer']:5s} x={f['x']:7.2f} y={f['y']:7.2f} rot={f['rot']:5.0f}")
print('board extents x', xmin, xmax, 'y', ymin, ymax)
