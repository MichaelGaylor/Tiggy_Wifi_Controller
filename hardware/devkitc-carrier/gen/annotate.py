"""Where each part's reference and value are written on the assembly drawing.

The drawing is two pages off the same board: the outlines with every reference (layer Eco1.User),
and the outlines with every value (layer Eco2.User).  A label goes inside its part's outline where
that is big enough and beside it where it is not; it is never put across another part, another
label, a hole or the silkscreen.  Where there is no room for one at a size that reads, it goes
inside the outline as large as that allows, and place() says which those are.

Run with KiCad's own Python (it is part of gen_pcb.py).
"""
import pcbnew

REFS, VALUES = pcbnew.Eco1_User, pcbnew.Eco2_User
SIZES = (0.8, 0.7, 0.6)                                 # text heights tried, mm
GAP = 0.2                                               # between an outline and a label beside it
MM = pcbnew.ToMM


def _box(bb):
    return [MM(bb.GetLeft()), MM(bb.GetTop()), MM(bb.GetRight()), MM(bb.GetBottom())]


def _union(boxes):
    return [min(b[0] for b in boxes), min(b[1] for b in boxes), max(b[2] for b in boxes), max(b[3] for b in boxes)]


def _hit(a, b, clear=0.06):
    return a[0] < b[2] + clear and b[0] < a[2] + clear and a[1] < b[3] + clear and b[1] < a[3] + clear


def _inside(a, b):
    return a[0] >= b[0] and a[1] >= b[1] and a[2] <= b[2] and a[3] <= b[3]


def _outline(b, body):
    """Is this shape of a footprint its outline (all of it, or a line along one side), not something drawn in it?"""
    near = [abs(b[i] - body[i]) < 0.25 for i in range(4)]
    if all(near):
        return True
    if b[2] - b[0] < 0.3 and (near[0] or near[2]):      # an upright line on the left or right side
        return True
    return b[3] - b[1] < 0.3 and (near[1] or near[3])   # a level line along the top or bottom


def _text_box(t):
    """The ink of a text, which is rather less than KiCad's box round it."""
    b = _box(t.GetBoundingBox())
    size = MM(t.GetTextSize().x)
    cx, cy = (b[0] + b[2]) / 2.0, (b[1] + b[3]) / 2.0
    if abs(t.GetTextAngleDegrees()) % 180 < 1:
        return [b[0] + 0.1 * size, cy - 0.55 * size, b[2] - 0.1 * size, cy + 0.55 * size]
    return [cx - 0.55 * size, b[1] + 0.1 * size, cx + 0.55 * size, b[3] - 0.1 * size]


class _Measure:
    """Width and height of a string at a text height."""

    def __init__(self, board):
        self.t, self.known = pcbnew.PCB_TEXT(board), {}

    def __call__(self, s, size):
        if (s, size) not in self.known:
            self.t.SetText(s)
            self.t.SetTextSize(pcbnew.VECTOR2I(pcbnew.FromMM(size), pcbnew.FromMM(size)))
            self.t.SetTextThickness(pcbnew.FromMM(size * 0.15))
            self.known[(s, size)] = (MM(self.t.GetBoundingBox().GetWidth()) - 0.2 * size, 1.1 * size)
        return self.known[(s, size)]


def _label_box(cx, cy, w, h, upright):
    if upright:
        w, h = h, w
    return [cx - w / 2.0, cy - h / 2.0, cx + w / 2.0, cy + h / 2.0]


def _beside(body, w, h):
    """Places for a label beside an outline, the best first: (x, y, upright)."""
    x0, y0, x1, y1 = body
    cx, cy = (x0 + x1) / 2.0, (y0 + y1) / 2.0
    above = [(x, y0 - GAP - h / 2.0, False) for x in (cx, x0 + w / 2.0, x1 - w / 2.0)]
    below = [(x, y1 + GAP + h / 2.0, False) for x in (cx, x0 + w / 2.0, x1 - w / 2.0)]
    right = [(x1 + GAP + w / 2.0, y, False) for y in (cy, y0 + h / 2.0, y1 - h / 2.0)]
    left = [(x0 - GAP - w / 2.0, y, False) for y in (cy, y0 + h / 2.0, y1 - h / 2.0)]
    up_right = [(x1 + GAP + h / 2.0, y, True) for y in (cy, y0 + w / 2.0, y1 - w / 2.0)]
    up_left = [(x0 - GAP - h / 2.0, y, True) for y in (cy, y0 + w / 2.0, y1 - w / 2.0)]
    up_above = [(x, y0 - GAP - w / 2.0, True) for x in (cx, x0 + h / 2.0, x1 - h / 2.0)]
    up_below = [(x, y1 + GAP + w / 2.0, True) for x in (cx, x0 + h / 2.0, x1 - h / 2.0)]
    if x1 - x0 >= y1 - y0:                              # a part lying down: over or under it first
        return above + below + right + left + up_above + up_below + up_right + up_left
    return right + left + above + below + up_right + up_left + up_above + up_below


def _within(body, w, h):
    """Places for a label inside an outline, the best first: (x, y, upright)."""
    x0, y0, x1, y1 = body
    cx, cy = (x0 + x1) / 2.0, (y0 + y1) / 2.0
    bw, bh = x1 - x0, y1 - y0
    out = []
    for upright in ((False, True) if bw >= bh else (True, False)):
        along, across = (bh, bw) if upright else (bw, bh)
        if w > along - 0.3 or h > across - 0.45:        # (it has to stand clear of the outline to be read)
            continue
        for k in (0, 1, -1, 2, -2, 3, -3):              # rows off the middle
            for f in (0.0, 0.25, -0.25):                # and along it
                a, c = f * (along - w - 0.3), k * (h + 0.25)
                x, y = (cx + c, cy + a) if upright else (cx + a, cy + c)
                if _inside(_label_box(x, y, w, h, upright), [x0 + 0.12, y0 + 0.08, x1 - 0.12, y1 - 0.08]):
                    out.append((x, y, upright))
    return out


def _set(field, layer, x, y, upright, size):
    field.SetLayer(layer)
    field.SetVisible(True)
    field.SetTextSize(pcbnew.VECTOR2I(pcbnew.FromMM(size), pcbnew.FromMM(size)))
    field.SetTextThickness(pcbnew.FromMM(size * 0.15))
    field.SetHorizJustify(pcbnew.GR_TEXT_H_ALIGN_CENTER)
    field.SetVertJustify(pcbnew.GR_TEXT_V_ALIGN_CENTER)
    field.SetKeepUpright(True)
    field.SetTextAngleDegrees(90 if upright else 0)
    field.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(x), pcbnew.FromMM(y)))


def place(board, area, listed=(), fixed=()):
    """Put every reference that is not on the silkscreen, and every value, where it can be read.

    area: the board (x0, y0, x1, y1), which the labels stay inside.  listed: references whose values
    are in a list on the drawing and so are not written at the part.  fixed: references of parts
    whose value is left where the footprint has it, on both pages (the modules).  Returns the labels that had
    to go inside an outline too small for them, as (page, reference, text height).
    """
    measure = _Measure(board)
    always, bodies = [], {}                             # what a label may not cross: boxes, and each part's outline
    for fp in board.GetFootprints():
        ref = fp.GetReference()
        shapes, drop = [], []
        for g in fp.GraphicalItems():
            if g.GetLayer() not in (pcbnew.F_Fab, pcbnew.F_SilkS):
                continue
            if g.GetClass() == "PCB_SHAPE":
                shapes.append((g.GetLayer(), _box(g.GetBoundingBox())))
            elif "${REFERENCE}" in g.GetText():
                drop.append(g)                          # the footprint's own small copy of the reference
            else:
                always.append(_text_box(g))
        for g in drop:
            fp.Remove(g)
        for pad in fp.Pads():
            if pad.HasHole():                           # holes are drawn on every page
                c, d = pad.GetPosition(), pad.GetDrillSize()
                always.append([MM(c.x - d.x / 2), MM(c.y - d.y / 2), MM(c.x + d.x / 2), MM(c.y + d.y / 2)])
        fab = [b for layer, b in shapes if layer == pcbnew.F_Fab] or [b for layer, b in shapes]
        body = _union(fab) if fab else _box(fp.GetBoundingBox(False))
        # what is drawn inside the outline (a diode's symbol, a capacitor's stripe): nothing is written across it
        always += [b for layer, b in shapes if not _outline(b, body)]
        bodies[ref] = dict(fp=fp, body=body, all=_union([b for layer, b in shapes]) if shapes else None,
                           shapes=[b for layer, b in shapes])
    solid = []                                          # (box, whose it is)
    for ref, p in bodies.items():
        holds = [o for o, q in bodies.items() if o != ref
                 and _inside([q["fp"].GetPosition().x / 1e6, q["fp"].GetPosition().y / 1e6] * 2, p["body"])]
        if holds:                                       # a module with parts under it: only its lines count
            for b in p["shapes"]:
                x0, y0, x1, y1 = b
                if min(x1 - x0, y1 - y0) < 0.4:
                    always.append(b)
                else:                                   # a rectangle: its four sides
                    always += [[x0, y0, x1, y0 + 0.1], [x0, y1 - 0.1, x1, y1], [x0, y0, x0 + 0.1, y1], [x1 - 0.1, y0, x1, y1]]
        elif p["all"]:
            solid.append((p["all"], ref))
    for d in board.GetDrawings():
        if d.GetClass() == "PCB_TEXT" and d.GetLayer() in (pcbnew.F_Fab, pcbnew.F_SilkS):
            always.append(_text_box(d))
    for ref, p in bodies.items():
        r = p["fp"].Reference()
        if r.IsVisible() and r.GetLayer() == pcbnew.F_SilkS:
            always.append(_text_box(r))
        if ref in fixed and p["fp"].Value().IsVisible():
            always.append(_text_box(p["fp"].Value()))

    cramped = []
    for page, layer in (("references", REFS), ("values", VALUES)):
        taken = [_text_box(d) for d in board.GetDrawings() if d.GetClass() == "PCB_TEXT" and d.GetLayer() == layer]
        jobs = []
        for ref, p in bodies.items():
            fp = p["fp"]
            field = fp.Reference() if layer == REFS else fp.Value()
            if layer == VALUES and ref in fixed:
                continue
            if layer == REFS and (field.GetLayer() != REFS or not field.IsVisible()):
                continue                                # on the silkscreen, or a part that has no name on the board
            if layer == VALUES and (ref in listed or not field.GetText().strip()):
                field.SetVisible(False)
                continue
            s, body = field.GetText(), p["body"]
            options = []
            for size in SIZES:
                w, h = measure(s, size)
                for x, y, upright in _within(body, w, h):
                    box = _label_box(x, y, w, h, upright)
                    if not any(_hit(box, b) for b in always) and not any(_hit(box, b) for b, o in solid if o != ref):
                        options.append((box, x, y, upright, size))
                if options:
                    break
            if not options:
                for size in SIZES[1:]:
                    w, h = measure(s, size)
                    for x, y, upright in _beside(p["all"] or body, w, h):
                        box = _label_box(x, y, w, h, upright)
                        if (_inside(box, [area[0] + 0.3, area[1] + 0.3, area[2] - 0.3, area[3] - 0.3])
                                and not any(_hit(box, b) for b in always) and not any(_hit(box, b) for b, o in solid)):
                            options.append((box, x, y, upright, size))
            jobs.append((len(options), ref, field, body, s, options))
        for n, ref, field, body, s, options in sorted(jobs, key=lambda j: (j[0], j[1])):   # the hardest first
            for box, x, y, upright, size in options:
                if not any(_hit(box, b) for b in taken):
                    break
            else:                                       # nowhere: inside the outline, as large as will go
                x0, y0, x1, y1 = body
                upright = (y1 - y0) > (x1 - x0)
                along, across = max(x1 - x0, y1 - y0), min(x1 - x0, y1 - y0)
                size = 0.6
                while size > 0.3 and (measure(s, size)[0] > along - 0.1 or measure(s, size)[1] > across - 0.1):
                    size = round(size - 0.05, 2)
                x, y = (x0 + x1) / 2.0, (y0 + y1) / 2.0
                box = _label_box(x, y, measure(s, size)[0], measure(s, size)[1], upright)
                cramped.append((page, ref, size))
            taken.append(box)
            _set(field, layer, x, y, upright, size)
    return cramped
