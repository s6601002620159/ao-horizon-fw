#!/usr/bin/env python3
"""Copper continuity check on the KiCad board file, without KiCad (the Rev A file is KiCad 10; the
kicad-cli installed here is 9 and refuses to load it).

For every net: pads, track segments/arcs, vias and filled zone polygons are joined into groups of
touching copper. A net whose pads end up in more than one group has a break in the DESIGN (as
opposed to a bad solder joint). Geometry is permissive (pads are treated as circles of their longer
half-size), so PASS means "a copper path exists in the file", and a FAIL needs a look by eye.

  python3 -I tools/net_continuity.py <board.kicad_pcb> [substring ...]   # substrings filter the report
"""
import re, sys, math


def parse(s):
    tok = re.compile(r'\(|\)|"(?:[^"\\]|\\.)*"|[^\s()]+')
    stack = [[]]
    for m in tok.finditer(s):
        t = m.group(0)
        if t == '(':
            stack.append([])
        elif t == ')':
            x = stack.pop(); stack[-1].append(x)
        else:
            stack[-1].append(t[1:-1] if t.startswith('"') else t)
    return stack[0][0]


def kids(node, name):
    return [x for x in node if isinstance(x, list) and x and x[0] == name]


def kid(node, name):
    k = kids(node, name)
    return k[0] if k else None


def seg_dist(p, a, b):
    ax, ay = a; bx, by = b; px, py = p
    dx, dy = bx - ax, by - ay
    L = dx * dx + dy * dy
    t = 0.0 if L == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def segseg(a1, b1, a2, b2):
    return min(seg_dist(a1, a2, b2), seg_dist(b1, a2, b2), seg_dist(a2, a1, b1), seg_dist(b2, a1, b1))


class Poly:
    def __init__(self, pts):
        self.p = pts
        xs = [p[0] for p in pts]; ys = [p[1] for p in pts]
        self.box = (min(xs), min(ys), max(xs), max(ys))

    def near(self, pt, r):
        x, y = pt
        x0, y0, x1, y1 = self.box
        if x < x0 - r or x > x1 + r or y < y0 - r or y > y1 + r:
            return False
        inside = False
        p = self.p
        ax, ay = p[-1]
        for bx, by in p:
            if (ay > y) != (by > y) and x < ax + (y - ay) * (bx - ax) / (by - ay):
                inside = not inside
            ax, ay = bx, by
        if inside:
            return True                                   # even-odd rule (KiCad fills are fractured polygons)
        ax, ay = p[-1]
        for bx, by in p:
            if min(ax, bx) - r <= x <= max(ax, bx) + r and min(ay, by) - r <= y <= max(ay, by) + r:
                if seg_dist(pt, (ax, ay), (bx, by)) <= r:
                    return True
            ax, ay = bx, by
        return False


def main():
    root = parse(open(sys.argv[1], encoding='utf-8').read())
    want = sys.argv[2:]
    cu = [l[1] for l in kid(root, 'layers') if isinstance(l, list) and l[1].endswith('.Cu')]
    order = ['F.Cu'] + sorted((l for l in cu if l.startswith('In')), key=lambda s: int(s[2:-3])) + ['B.Cu']
    nets = {}

    def add(net, item):
        if net:
            nets.setdefault(net, []).append(item)

    for fp in kids(root, 'footprint'):
        ref = next((p[2] for p in kids(fp, 'property') if p[1] == 'Reference'), '?')
        at = kid(fp, 'at'); fx, fy = float(at[1]), float(at[2]); rot = math.radians(float(at[3]) if len(at) > 3 else 0)
        for pad in kids(fp, 'pad'):
            net = kid(pad, 'net')
            if not net:
                continue
            a = kid(pad, 'at'); px, py = float(a[1]), float(a[2])
            x = fx + px * math.cos(rot) + py * math.sin(rot)
            y = fy - px * math.sin(rot) + py * math.cos(rot)
            sz = kid(pad, 'size'); w, h = float(sz[1]), float(sz[2])
            ls = kid(pad, 'layers')[1:]
            if '*.Cu' in ls:
                lay = set(order)
            elif 'F&B.Cu' in ls:
                lay = {'F.Cu', 'B.Cu'}
            else:
                lay = {l for l in ls if l.endswith('.Cu')}
            if lay:
                add(net[-1], dict(k='pad', name='%s.%s' % (ref, pad[1]), pos=(x, y), r=max(w, h) / 2, lay=lay))
    for s in kids(root, 'segment'):
        st, en = kid(s, 'start'), kid(s, 'end')
        add(kid(s, 'net')[-1] if kid(s, 'net') else None,
            dict(k='seg', a=(float(st[1]), float(st[2])), b=(float(en[1]), float(en[2])),
                 w=float(kid(s, 'width')[1]), lay={kid(s, 'layer')[1]}))
    for s in kids(root, 'arc'):
        if not kid(s, 'net'):
            continue
        pts = [(float(p[1]), float(p[2])) for p in (kid(s, 'start'), kid(s, 'mid'), kid(s, 'end'))]
        for a, b in ((pts[0], pts[1]), (pts[1], pts[2])):
            add(kid(s, 'net')[-1], dict(k='seg', a=a, b=b, w=float(kid(s, 'width')[1]), lay={kid(s, 'layer')[1]}))
    for v in kids(root, 'via'):
        a = kid(v, 'at'); ls = kid(v, 'layers')[1:]
        i, j = sorted(order.index(l) for l in ls[:2])
        add(kid(v, 'net')[-1] if kid(v, 'net') else None,
            dict(k='via', pos=(float(a[1]), float(a[2])), r=float(kid(v, 'size')[1]) / 2, lay=set(order[i:j + 1])))
    nz = 0
    for z in kids(root, 'zone'):
        net = kid(z, 'net')
        for fpoly in kids(z, 'filled_polygon'):
            pts = [(float(p[1]), float(p[2])) for p in kids(kid(fpoly, 'pts'), 'xy')]
            if net and len(pts) >= 3:
                add(net[-1], dict(k='zone', poly=Poly(pts), lay={kid(fpoly, 'layer')[1]})); nz += 1
    print('%d nets, copper layers %s, %d filled zone polygons' % (len(nets), order, nz))

    def touch(a, b):
        if not (a['lay'] & b['lay']):
            return False
        ka, kb = a['k'], b['k']
        if ka > kb:
            a, b, ka, kb = b, a, kb, ka                      # order: pad < seg < via < zone
        if ka == 'pad' and kb == 'pad':
            if a['name'] == b['name']:                       # pieces of one pad (thermal pad + its vias)
                return math.dist(a['pos'], b['pos']) < a['r'] + b['r']
            return math.dist(a['pos'], b['pos']) < 0.01
        if ka == 'pad' and kb == 'seg':
            return seg_dist(a['pos'], b['a'], b['b']) < a['r'] + b['w'] / 4
        if ka == 'pad' and kb == 'via':
            return math.dist(a['pos'], b['pos']) < a['r'] + b['r'] / 2
        if ka == 'seg' and kb == 'seg':
            return segseg(a['a'], a['b'], b['a'], b['b']) < (a['w'] + b['w']) / 2
        if ka == 'seg' and kb == 'via':
            return seg_dist(b['pos'], a['a'], a['b']) < b['r'] + a['w'] / 2
        if ka == 'via' and kb == 'via':
            return math.dist(a['pos'], b['pos']) < a['r'] + b['r']
        if kb == 'zone':
            if ka in ('pad', 'via'):
                return b['poly'].near(a['pos'], a['r'])
            if ka == 'seg':
                return b['poly'].near(a['a'], a['w'] / 2) or b['poly'].near(b_end(a), a['w'] / 2)
        return False                                          # zone-zone joins only through a via or pad

    def b_end(seg):
        return seg['b']

    bad = 0
    for net in sorted(nets):
        items = nets[net]
        pads = [i for i, it in enumerate(items) if it['k'] == 'pad']
        if len(pads) < 2:
            continue
        par = list(range(len(items)))

        def find(i):
            while par[i] != i:
                par[i] = par[par[i]]; i = par[i]
            return i
        for i in range(len(items)):
            for j in range(i + 1, len(items)):
                ri, rj = find(i), find(j)
                if ri != rj and touch(items[i], items[j]):
                    par[ri] = rj
        groups = {}
        for i in pads:
            groups.setdefault(find(i), []).append(items[i]['name'])
        ok = len(groups) == 1
        bad += not ok
        short = net.split('/')[-1]
        if (not ok) or (want and any(s in short for s in want)):
            kinds = {k: sum(1 for it in items if it['k'] == k) for k in ('pad', 'seg', 'via', 'zone')}
            print('%-4s %-26s %s' % ('PASS' if ok else 'FAIL', short, kinds))
            if not ok:
                for g in sorted(groups.values(), key=len, reverse=True):
                    print('        group: ' + ' '.join(sorted(g)[:14]) + (' ... (%d pads)' % len(g) if len(g) > 14 else ''))
            elif want:
                print('        ' + ' '.join(sorted(groups[next(iter(groups))])[:16]))
    print('nets with pads in more than one copper group: %d' % bad)


if __name__ == '__main__':
    main()
