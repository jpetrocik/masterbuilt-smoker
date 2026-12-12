"""Place footprint reference designators: centred Top or Bottom of the courtyard at a fixed gap.

usage: python3 refplace.py <board.kicad_pcb> [--dry-run]

Each visible reference gets the same size, horizontal and upright. Candidates, in order: Top, Bottom
(both centred on the courtyard), then the exceptions Left, Right, and Top/Bottom/Left/Right rotated 90°.
A candidate is free if the text box keeps CLEAR from every pad, hole, silkscreen item, other courtyard,
already-placed reference and board text, and stays EDGE inside the board outline. Parts with the fewest
free candidates are placed first.
"""
import sys

import pcbnew

MM, TO_MM = pcbnew.FromMM, pcbnew.ToMM
TEXT_H, TEXT_T = 1.0, 0.15
GAP = 0.2      # courtyard edge to text box
CLEAR = 0.15   # text box to obstacles
EDGE = 0.5     # text box to board edge

path = sys.argv[1]
dry = '--dry-run' in sys.argv
b = pcbnew.LoadBoard(path)
F_SILK, F_CRTYD = b.GetLayerID('F.Silkscreen'), b.GetLayerID('F.Courtyard')


class Box:
    def __init__(self, l, t, r, btm):
        self.l, self.t, self.r, self.b = l, t, r, btm

    @staticmethod
    def of(bbox, grow=0.0):
        return Box(TO_MM(bbox.GetLeft()) - grow, TO_MM(bbox.GetTop()) - grow,
                   TO_MM(bbox.GetRight()) + grow, TO_MM(bbox.GetBottom()) + grow)

    def hits(self, o):
        return self.l < o.r and o.l < self.r and self.t < o.b and o.t < self.b

    def __repr__(self):
        return '[%.2f %.2f %.2f %.2f]' % (self.l, self.t, self.r, self.b)


edge = Box.of(b.GetBoardEdgesBoundingBox())
inner = Box(edge.l + EDGE, edge.t + EDGE, edge.r - EDGE, edge.b - EDGE)


def courtyard(fp):
    poly = fp.GetCourtyard(F_CRTYD)
    if poly.OutlineCount():
        return Box.of(poly.BBox())
    return Box.of(fp.GetBoundingBox(False))


fps = [fp for fp in b.GetFootprints()
       if fp.Reference().IsVisible() and fp.Reference().GetLayer() == F_SILK and fp.GetLayerName() == 'F.Cu']
crt = {fp.GetReference(): courtyard(fp) for fp in fps}
F_FAB = b.GetLayerID('F.Fab')


def body(fp):
    # The part's real outline (F.Fab graphics); a neighbour's reference may sit in its courtyard margin
    # but not over its body.
    boxes = [Box.of(g.GetBoundingBox()) for g in fp.GraphicalItems()
             if g.GetLayer() == F_FAB and g.GetClass() != 'PCB_FIELD' and g.GetClass() != 'PCB_TEXT']
    if not boxes:
        return courtyard(fp)
    return Box(min(x.l for x in boxes), min(x.t for x in boxes), max(x.r for x in boxes), max(x.b for x in boxes))


bodies = {fp.GetReference(): body(fp) for fp in b.GetFootprints()}

# Obstacles that don't move: pads, silkscreen graphics and visible non-reference fields of every footprint,
# board silkscreen text.
fixed = []  # (owner ref or None, Box)
for fp in b.GetFootprints():
    for pad in fp.Pads():
        if pad.IsOnLayer(pcbnew.F_Cu) or pad.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:
            fixed.append((fp.GetReference(), Box.of(pad.GetBoundingBox(), CLEAR)))
    for g in fp.GraphicalItems():
        if g.GetLayer() == F_SILK and g.GetClass() != 'PCB_FIELD':
            fixed.append((fp.GetReference(), Box.of(g.GetBoundingBox(), CLEAR)))
    for field in fp.GetFields():  # visible labels other than the reference, e.g. a test point's value
        if not field.IsReference() and field.IsVisible() and field.GetLayer() == F_SILK:
            fixed.append((fp.GetReference(), Box.of(field.GetBoundingBox(), CLEAR)))
for d in b.GetDrawings():
    if d.GetLayer() == F_SILK:
        fixed.append((None, Box.of(d.GetBoundingBox(), CLEAR)))


def text_box(fp, x, y, angle):
    r = fp.Reference()
    r.SetTextAngleDegrees(angle)
    r.SetPosition(pcbnew.VECTOR2I(MM(x), MM(y)))
    return Box.of(r.GetBoundingBox())


def candidates(fp):
    c = crt[fp.GetReference()]
    cx, cy = (c.l + c.r) / 2, (c.t + c.b) / 2
    out = []
    for angle, names in ((0, ('Top', 'Bottom', 'Left', 'Right')), (90, ('Top 90', 'Bottom 90', 'Left 90', 'Right 90'))):
        tb = text_box(fp, 0, 0, angle)
        hw, hh = (tb.r - tb.l) / 2, (tb.b - tb.t) / 2
        spots = [(cx, c.t - GAP - hh), (cx, c.b + GAP + hh), (c.l - GAP - hw, cy), (c.r + GAP + hw, cy)]
        out += [(n, angle, x, y) for n, (x, y) in zip(names, spots)]
    return out


def is_free(fp, angle, x, y, placed):
    tb = text_box(fp, x, y, angle)
    if not (inner.l <= tb.l and tb.r <= inner.r and inner.t <= tb.t and tb.b <= inner.b):
        return False
    me = fp.GetReference()
    if any(tb.hits(o) for owner, o in fixed):
        return False
    if any(tb.hits(c) for ref, c in bodies.items() if ref != me):
        return False
    return not any(tb.hits(o) for o in placed)


for fp in fps:
    r = fp.Reference()
    r.SetTextSize(pcbnew.VECTOR2I(MM(TEXT_H), MM(TEXT_H)))
    r.SetTextThickness(MM(TEXT_T))
    r.SetHorizJustify(pcbnew.GR_TEXT_H_ALIGN_CENTER)
    r.SetVertJustify(pcbnew.GR_TEXT_V_ALIGN_CENTER)
    r.SetKeepUpright(True)

# Groups that should read alike: the LED column has resistor refs on the left, LED refs on the right edge.
# The probe jacks all take the nearest free spot so J5-J8 sit alike; J3 has no Top/Bottom room.
PREFER = {ref: ['Left 90'] for ref in ('R6', 'R7', 'R11')}
PREFER.update({ref: ['Right 90'] for ref in ('D1', 'D2', 'D3')})
PREFER.update({ref: ['Nearest'] for ref in ('J3', 'J5', 'J6', 'J7', 'J8')})
# Probe groups (2.54 mm pitch, too tight for side-by-side refs): capacitor above, series resistor below,
# pull-up above (or beside it when a test pad takes the spot).
PREFER.update({ref: ['Top'] for ref in ('C3', 'C4', 'C5', 'C2')})
PREFER.update({ref: ['Bottom'] for ref in ('R16', 'R15', 'R14', 'R13')})
PREFER.update({ref: ['Top', 'Right', 'Left'] for ref in ('R3', 'R2', 'R1', 'R5')})


def nearest_free(fp, placed):
    # Fallback: the free spot closest to the part's body, horizontal preferred (90° costs 0.3 mm).
    me = fp.GetReference()
    own = bodies[me]
    c = crt[me]
    best = None
    for angle, penalty in ((0, 0.0), (90, 0.3)):
        steps = [i * 0.2 for i in range(-40, 41)]
        for dx in steps:
            for dy in steps:
                x, y = (c.l + c.r) / 2 + dx, (c.t + c.b) / 2 + dy
                if not is_free(fp, angle, x, y, placed):
                    continue
                tb = text_box(fp, x, y, angle)
                if tb.hits(own):
                    continue
                gx = max(own.l - tb.r, tb.l - own.r, 0)
                gy = max(own.t - tb.b, tb.t - own.b, 0)
                score = (gx * gx + gy * gy) ** 0.5 + penalty
                if best is None or score < best[0]:
                    best = (score, angle, x, y)
    return best


def ordered_candidates(fp):
    cands = candidates(fp)
    pref = PREFER.get(fp.GetReference())
    if pref:
        return [c for name in pref for c in cands if c[0] == name]
    return cands


FIRST = ('C3', 'C4', 'C5', 'C2', 'R16', 'R15', 'R14', 'R13', 'R3', 'R2', 'R1', 'R5')  # before the jack refs
order = sorted(fps, key=lambda fp: (fp.GetReference() not in FIRST,
                                    sum(is_free(fp, a, x, y, []) for _, a, x, y in candidates(fp))))
placed, result = [], {}
for fp in order:
    cands = [] if PREFER.get(fp.GetReference()) == ['Nearest'] else ordered_candidates(fp)
    choice = next(((n, a, x, y) for n, a, x, y in cands if is_free(fp, a, x, y, placed)), None)
    if choice is None:
        near = nearest_free(fp, placed)
        if near is None:
            result[fp.GetReference()] = 'UNPLACED'
            n, a, x, y = candidates(fp)[0]
        else:
            n, a, x, y = 'Nearest%s' % (' 90' if near[1] == 90 else ''), near[1], near[2], near[3]
            result[fp.GetReference()] = n
    else:
        n, a, x, y = choice
        result[fp.GetReference()] = n
    tb = text_box(fp, x, y, a)
    placed.append(Box(tb.l - CLEAR, tb.t - CLEAR, tb.r + CLEAR, tb.b + CLEAR))

for ref in sorted(result, key=lambda s: (s.rstrip('0123456789'), int(s[len(s.rstrip('0123456789')):] or 0))):
    print(ref, result[ref])
counts = {}
for v in result.values():
    counts[v] = counts.get(v, 0) + 1
print(counts)
if not dry:
    pcbnew.SaveBoard(path, b)
