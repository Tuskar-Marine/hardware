# fence_ship.py: keep the inner logic planes (In1 GND, In2 +3.3V) at least
# FENCE_MM away from every piece of isolated-domain copper on ANY layer.
#
# KiCad clearance rules only compare copper on the same layer, so a ship track
# on F.Cu does not push back the In1 plane 0.1 mm below it. This script builds
# the union of all copper of the isolated net classes (tracks, arcs, vias, pads,
# filled zones, all copper layers), grows it by FENCE_MM, and turns the result
# into "no zone fill" rule areas on In1 and In2. Logic pads and tracks are not
# touched, so the logic pins of isolators keep their plane.
#
# Re-run it after any change to ship-side routing or placement: it deletes the
# rule areas it made last time (zone name FENCE_NAME) and builds new ones.
#
# The report at the end must read "planes too close 0, cross-layer near
# items 0, logic over fence 0". A CROSS-LAYER line means logic copper on one
# outer layer sits closer than FENCE_MM to isolated copper on the other outer
# layer, which DRC cannot see; move one of the two. A LOGIC OVER FENCE line is
# a logic via or through-hole pad that lost its plane, or a logic track with
# no plane under it; move it out, or pull the isolated copper back.
#
# Use, in the KiCad PCB editor scripting console (commit first, KiCad has no
# undo for script changes), then save:
#   exec(open("/Users/digimer/github/hardware/projects/compass-rose/scripts/fence_ship.py").read())
# Test outside KiCad (KiCad's bundled python3, on a copy of the board):
#   python3 fence_ship.py in.kicad_pcb out.kicad_pcb

import sys
import pcbnew

# Barrier spacing between each isolated domain and the logic domain, all
# copper, all layers. 2.5 mm covers a 1.5 kV impulse across uncoated, humid
# board surfaces with margin; it matches the custom DRC barrier rules in the
# project's .kicad_dru file, which enforce the same distance within a layer.
FENCE_MM = 2.5
MARGIN_MM = 0.1            # extra, so arc/round-off never lands under 2.5
CLASSES = ("Ship", "USB")  # isolated net classes
FENCE_NAME = "AUTO-ISO-FENCE"
PLANE_LAYERS = (pcbnew.In1_Cu, pcbnew.In2_Cu)
OUTER = (pcbnew.F_Cu, pcbnew.B_Cu)

FM = pcbnew.FromMM
TM = pcbnew.ToMM
ERR = FM(0.005)


def isolated_nets(board):
    nets = set()
    for name, info in board.GetNetsByName().items():
        cls = str(info.GetNetClassName() or "")
        if any(c in cls.split(",") for c in CLASSES):
            nets.add(str(name))
    return nets


def board_outline(board):
    outline = pcbnew.SHAPE_POLY_SET()
    board.GetBoardPolygonOutlines(outline, False)
    return outline


def add_shape(item, layer, polys):
    item.TransformShapeToPolygon(polys, layer, 0, ERR, pcbnew.ERROR_OUTSIDE)


def copper_layers_of(item):
    if item.GetClass() == "PCB_VIA":
        return list(OUTER) + list(PLANE_LAYERS)
    if item.GetClass() == "PAD":
        return [l for l in list(OUTER) + list(PLANE_LAYERS) if item.IsOnLayer(l)]
    return [item.GetLayer()]


def isolated_copper(board, nets, per_layer=False):
    """Union of isolated copper. per_layer=True returns {layer: polys}."""
    layers = {l: pcbnew.SHAPE_POLY_SET() for l in list(OUTER) + list(PLANE_LAYERS)}
    items = list(board.GetTracks())
    for fp in board.GetFootprints():
        items.extend(fp.Pads())
    for it in items:
        if it.GetNetname() not in nets:
            continue
        for l in copper_layers_of(it):
            if l in layers:
                add_shape(it, l, layers[l])
    for z in board.Zones():
        if z.GetIsRuleArea() or z.GetNetname() not in nets:
            continue
        for l in z.GetLayerSet().Seq():
            if l in layers:
                layers[l].BooleanAdd(z.GetFilledPolysList(l))
    outline = board_outline(board)
    for l in layers:
        layers[l].Simplify()
        layers[l].BooleanIntersection(outline)   # ignore parts parked off the board
    if per_layer:
        return layers
    union = pcbnew.SHAPE_POLY_SET()
    for l in layers:
        union.BooleanAdd(layers[l])
    union.Simplify()
    return union


def remove_old_fences(board):
    old = [z for z in board.Zones() if z.GetIsRuleArea() and z.GetZoneName() == FENCE_NAME]
    for z in old:
        # Delete() removes AND frees the zone inside KiCad. Remove() alone
        # leaves Python owning a zone KiCad still references, which corrupts
        # the board as soon as Python frees it.
        board.Delete(z)
    return len(old)


def make_fence(board, outline_chain_polys):
    z = pcbnew.ZONE(board)
    z.SetIsRuleArea(True)
    z.SetZoneName(FENCE_NAME)
    ls = pcbnew.LSET()
    for l in PLANE_LAYERS:
        ls.AddLayer(l)
    z.SetLayerSet(ls)
    z.SetDoNotAllowZoneFills(True)
    z.SetDoNotAllowTracks(False)
    z.SetDoNotAllowVias(False)
    z.SetDoNotAllowPads(False)
    z.SetDoNotAllowFootprints(False)
    z.Outline().RemoveAllContours()
    z.Outline().Append(outline_chain_polys)
    board.Add(z)
    return z


def run(board):
    nets = isolated_nets(board)
    removed = remove_old_fences(board)
    # Fill once without fences, so isolated pours (GND_SHIP) are current.
    filler = pcbnew.ZONE_FILLER(board)
    filler.Fill(board.Zones())
    iso = isolated_copper(board, nets)
    fence = pcbnew.SHAPE_POLY_SET(iso)
    fence.Inflate(FM(FENCE_MM + MARGIN_MM), pcbnew.CORNER_STRATEGY_CHAMFER_ALL_CORNERS, FM(0.02))
    fence.Simplify()
    fence.BooleanIntersection(board_outline(board))
    fence.Simplify()
    made = 0
    for i in range(fence.OutlineCount()):
        piece = pcbnew.SHAPE_POLY_SET()
        piece.AddOutline(fence.Outline(i))
        for h in range(fence.HoleCount(i)):
            piece.AddHole(fence.Hole(i, h))
        make_fence(board, piece)
        made += 1
    filler = pcbnew.ZONE_FILLER(board)
    filler.Fill(board.Zones())
    print(f"fence_ship: isolated nets {len(nets)}, old fences removed {removed}, "
          f"new fences {made}, isolated copper {iso.Area()/1e12:.0f} mm2, "
          f"fenced area {fence.Area()/1e12:.0f} mm2")
    report(board, nets)


def report(board, nets):
    """Checks DRC cannot do: plane distance and opposite-outer-layer distance."""
    per = isolated_copper(board, nets, per_layer=True)
    allc = pcbnew.SHAPE_POLY_SET()
    for l in per:
        allc.BooleanAdd(per[l])
    allc.Simplify()
    grown = pcbnew.SHAPE_POLY_SET(allc)
    grown.Inflate(FM(FENCE_MM), pcbnew.CORNER_STRATEGY_ROUND_ALL_CORNERS, FM(0.01))
    bad = 0
    for z in board.Zones():
        if z.GetIsRuleArea() or z.GetNetname() in nets:
            continue
        for l in z.GetLayerSet().Seq():
            if l not in PLANE_LAYERS:
                continue
            hit = pcbnew.SHAPE_POLY_SET(z.GetFilledPolysList(l))
            hit.BooleanIntersection(grown)
            for k in range(hit.OutlineCount()):
                if hit.Outline(k).Area() > 1e6:   # > 0.001 mm2
                    bb = hit.Outline(k).BBox()
                    print(f"  PLANE TOO CLOSE: {z.GetNetname()} on {board.GetLayerName(l)} near "
                          f"({TM(bb.GetX()):.1f},{TM(bb.GetY()):.1f})-({TM(bb.GetRight()):.1f},{TM(bb.GetBottom()):.1f})")
                    bad += 1
    near = {}
    for l, other in ((pcbnew.F_Cu, pcbnew.B_Cu), (pcbnew.B_Cu, pcbnew.F_Cu)):
        g = pcbnew.SHAPE_POLY_SET(per[other])
        g.Inflate(FM(FENCE_MM), pcbnew.CORNER_STRATEGY_ROUND_ALL_CORNERS, FM(0.01))
        items = [t for t in board.GetTracks()]
        for fp in board.GetFootprints():
            items.extend(fp.Pads())
        for it in items:
            n = it.GetNetname()
            if n in nets or n == "":
                continue
            if l not in copper_layers_of(it):
                continue
            p = pcbnew.SHAPE_POLY_SET()
            it.TransformShapeToPolygon(p, l, 0, ERR, pcbnew.ERROR_INSIDE)
            p.BooleanIntersection(g)
            if p.Area() > 1e6:
                bb = p.BBox()   # where the overlap is (an arc's position is its centre)
                pos = pcbnew.VECTOR2I(int(bb.GetCenter().x), int(bb.GetCenter().y))
                ref = it.GetParentFootprint().GetReference() + " " if it.GetClass() == "PAD" else ""
                key = (ref, n, board.GetLayerName(l), round(TM(pos.x), 1), round(TM(pos.y), 1))
                near[key] = board.GetLayerName(other)
    for (ref, n, lname, x, y), other in sorted(near.items()):
        print(f"  CROSS-LAYER < {FENCE_MM} mm: {ref}{n} on {lname} at ({x},{y}) vs isolated copper on {other}")
    # Logic vias and through-hole pads inside a fence have lost the plane they
    # were meant to reach; logic tracks over a fence have no reference plane.
    fences = pcbnew.SHAPE_POLY_SET()
    for z in board.Zones():
        if z.GetIsRuleArea() and z.GetZoneName() == FENCE_NAME:
            fences.BooleanAdd(z.Outline())
    over = []
    items = [t for t in board.GetTracks()]
    for fp in board.GetFootprints():
        items.extend(p for p in fp.Pads() if p.GetAttribute() == pcbnew.PAD_ATTRIB_PTH)
    for it in items:
        n = it.GetNetname()
        if n in nets or n == "":
            continue
        layer = pcbnew.F_Cu if it.GetClass() in ("PCB_VIA", "PAD") else it.GetLayer()
        p = pcbnew.SHAPE_POLY_SET()
        it.TransformShapeToPolygon(p, layer, 0, ERR, pcbnew.ERROR_INSIDE)
        p.BooleanIntersection(fences)
        if p.Area() > 1e6:
            bb = p.BBox()
            pos = pcbnew.VECTOR2I(int(bb.GetCenter().x), int(bb.GetCenter().y))
            if it.GetClass() == "PCB_VIA":
                kind = "via"
            elif it.GetClass() == "PAD":
                kind = "pad " + it.GetParentFootprint().GetReference() + "." + it.GetNumber()
            else:
                kind = "track on " + board.GetLayerName(it.GetLayer())
            over.append(f"  LOGIC OVER FENCE: {kind} {n} at ({TM(pos.x):.1f},{TM(pos.y):.1f}), "
                        f"{TM(max(bb.GetWidth(), bb.GetHeight())):.1f} mm")
    for line in sorted(set(over)):
        print(line)
    print(f"fence_ship: planes too close {bad}, cross-layer near items {len(near)}, logic over fence {len(set(over))}")


if __name__ == "__main__" and len(sys.argv) == 3:
    brd = pcbnew.LoadBoard(sys.argv[1])
    run(brd)
    brd.Save(sys.argv[2])
else:
    run(pcbnew.GetBoard())
    pcbnew.Refresh()
