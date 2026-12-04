#!/usr/bin/env python3
"""Compact 2-layer PCB for the HF1209-SA ESP board.

Run inside the KiCad 10 flatpak, after hardware/build_schematic.py:

  flatpak run --filesystem="$PWD/.." --filesystem=/tmp \\
    --env=KICAD10_SYMBOL_DIR=/app/extensions/Library/Symbols/symbols \\
    --env=KICAD10_FOOTPRINT_DIR=/app/extensions/Library/Footprints/footprints \\
    --command=python3 org.kicad.KiCad hardware/build_pcb.py

PCBWay standard process, chosen to stay in the cheap tier:
  2 layers, 1.6 mm FR-4, 1 oz, HASL, green mask, white silk.
  Tracks at least 0.25 mm, clearance at least 0.20 mm (their cheap suggestion is 0.15 mm).
  Vias 0.80 mm pad / 0.40 mm drill. No hole under 0.30 mm.
  Primary-to-secondary copper clearance 6 mm, with a milled slot under the HLK.

Mounting: the board slides into card-guide slots in the enclosure. No screw holes.
  The two long edges (top and bottom) are the rails, pulled in to
  RAIL_KEEP + RAIL_MARGIN beyond the outermost parts (ESP32 antenna end at the bottom). A RAIL_KEEP strip
  along each is free of courtyards, pads, tracks, vias and pour (rule areas
  RAIL_TOP / RAIL_BOTTOM), sized for a ~2.5 mm deep guide on a 1.6 mm board.
  All four corners get a 45 degree lead-in chamfer so either short end can lead.

Tracks: the grid router finds an orthogonal cell path; smooth_tracks() then pulls each path
  into straight and 45 degree runs and chamfers 90 degree corners, so there are no
  one-cell staircases ("wiggles") hugging round pads.
"""

import heapq
import math
import os
import re
import subprocess
import sys

import pcbnew

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PRJ = os.path.join(ROOT, "hardware", "humidifier-esp")
SCH = os.path.join(PRJ, "humidifier-esp.kicad_sch")
PCB = os.path.join(PRJ, "humidifier-esp.kicad_pcb")
NET = "/tmp/humidifier-pcb.net"
FP_ROOT = "/app/extensions/Library/Footprints/footprints"

STEP = 0.127  # 5 mil grid. Lands on the 2.54 mm DIP pitch.
HV_GAP = 6.0
PE_HV_GAP = 3.0
LV_GAP = 0.20
EDGE = 0.40
RAIL_KEEP = 3.0  # keep-out from each long (rail) edge: courtyards, pads, copper
RAIL_GRIP = 2.5  # assumed card-guide grip depth, drawn on F.Fab
RAIL_MARGIN = 0.5  # extra gap between the rail keep-out and the outermost courtyard
LEAD_CHAMFER = 1.0  # 45 degree lead-in on the four outline corners
# Courtyard-vs-courtyard placement for the 0805s. Clears the DIP/0805 courtyard
# overlaps but, at rev 0.4, costs GND stitches (C5) and grows the board. Off by default.
COURT_STRICT = "--court-strict" in sys.argv
CORNER_CHAMFER = 8
RELAXED_DIAG = os.environ.get("RELAXED_DIAG") == "1"  # max 90 degree corner chamfer on tracks, in grid cells (1.0 mm)

HV_NETS = {"Net-(H1-Pin_1)", "Net-(H2-Pin_1)", "Net-(PS1-AC/L)"}
# The mains lead is two-wire (live, neutral). No earth hole since 2026-11-10;
# the PE rules stay so an earth net would still be held 6 mm off the secondary.
PE_NETS = {"/PE"}
POWER_WIDE = {"+5V", "+3V3"}


def mm(v):
    return pcbnew.FromMM(float(v))


def to_mm(v):
    return pcbnew.ToMM(v)


def xy(x, y):
    return pcbnew.VECTOR2I(mm(x), mm(y))


def box_of_poly(poly):
    b = poly.BBox()
    xs = [to_mm(b.GetLeft()), to_mm(b.GetRight())]
    ys = [to_mm(b.GetBottom()), to_mm(b.GetTop())]
    return (min(xs), min(ys), max(xs), max(ys))


def boxes_overlap(a, b, gap=0.0):
    return not (a[2] + gap <= b[0] or b[2] + gap <= a[0] or a[3] + gap <= b[1] or b[3] + gap <= a[1])


def box_gap(a, b):
    dx = max(a[0] - b[2], b[0] - a[2], 0.0)
    dy = max(a[1] - b[3], b[1] - a[3], 0.0)
    if dx == 0.0 and dy == 0.0:
        return 0.0
    return math.hypot(dx, dy)


def parse_netlist(path):
    text = open(path, encoding="utf-8").read()
    comps = {}
    for block in text.split("(comp")[1:]:
        ref = re.search(r'\(ref "([^"]+)"\)', block)
        fp = re.search(r'\(footprint "([^"]*)"', block)
        if not ref:
            continue
        comps[ref.group(1)] = fp.group(1) if fp else ""
    nets = []
    for block in text.split("(net\n")[1:]:
        name = re.search(r'\(name "([^"]*)"', block).group(1).replace("{slash}", "/")
        nodes = re.findall(r'\(ref "([^"]+)"\)\s*\(pin "([^"]+)"\)', block)
        nets.append((name, nodes))
    return comps, nets


def tame_esp(fp):
    """Cheap-tier drills are 0.3 mm, and the module's 15 mm antenna keep-out
    would force a much larger board. The antenna still points off the edge."""
    for pad in fp.Pads():
        drill = pad.GetDrillSize()
        if drill.x > 0 and to_mm(drill.x) < 0.30 - 0.001:
            pad.SetDrillSize(pcbnew.VECTOR2I(mm(0.30), mm(0.30)))
    zones = list(fp.Zones()) if hasattr(fp, "Zones") else []
    for zone in zones:
        fp.Remove(zone)


def load_fp(lib_id):
    lib, name = lib_id.split(":")
    fp = pcbnew.FootprintLoad(os.path.join(FP_ROOT, lib + ".pretty"), name)
    if fp is None:
        raise SystemExit(f"missing footprint {lib_id}")
    return fp


class BoardBuilder:
    def __init__(self):
        self.board = pcbnew.CreateEmptyBoard()
        self.parts = {}
        self.pad_boxes = []  # (net, box, ref, num, tht)
        self.courts = []  # (ref, side, box, blocks_both)
        self.hv_boxes = []
        self.pe_boxes = []
        self.net_by_name = {}
        self.outline = (0.0, 0.0, 110.0, 50.0)

    def net(self, name):
        if name not in self.net_by_name:
            item = pcbnew.NETINFO_ITEM(self.board, name, len(self.net_by_name) + 1)
            self.board.Add(item)
            self.net_by_name[name] = item
        return self.net_by_name[name]

    def add(self, ref, lib_id, x, y, rot=0, bottom=False):
        fp = load_fp(lib_id)
        fp.SetReference(ref)
        fp.SetPosition(xy(x, y))
        fp.SetOrientationDegrees(rot)
        fp.Value().SetVisible(False)
        self.board.Add(fp)
        if bottom:
            fp.Flip(fp.GetPosition(), pcbnew.FLIP_DIRECTION_TOP_BOTTOM)
        ref_item = fp.Reference()
        ref_item.SetTextSize(xy(0.8, 0.8))
        ref_item.SetTextThickness(mm(0.12))
        ref_item.SetPosition(xy(x, y))
        self.parts[ref] = fp
        side = "B" if fp.IsFlipped() else "F"
        layer = pcbnew.B_CrtYd if fp.IsFlipped() else pcbnew.F_CrtYd
        court = box_of_poly(fp.GetCourtyard(layer))
        body = graphics_box(fp, pcbnew.F_Fab) or court
        tht = any(p.GetDrillSize().x > 0 for p in fp.Pads())
        blocks_both = tht or ref in ("PS1", "U4")
        self.courts.append((ref, side, court, blocks_both, body))
        return fp

    def assign(self, nets):
        for name, nodes in nets:
            item = self.net(name)
            for ref, num in nodes:
                fp = self.parts.get(ref)
                if fp is None:
                    continue
                hits = [p for p in fp.Pads() if p.GetNumber() == num]
                if not hits:
                    raise SystemExit(f"{ref} has no pad {num}")
                for pad in hits:
                    pad.SetNet(item)
        for ref, fp in self.parts.items():
            for pad in fp.Pads():
                box = pad_box(pad)
                name = pad.GetNetname()
                tht = pad.GetDrillSize().x > 0
                self.pad_boxes.append((name, box, ref, pad.GetNumber(), tht))
                if name in HV_NETS:
                    self.hv_boxes.append(box)
                if name in PE_NETS:
                    self.pe_boxes.append(box)

    def conflicts(self):
        problems = []
        for i, (ra, sa, _ca, both_a, ba) in enumerate(self.courts):
            for rb, sb, _cb, both_b, bb in self.courts[i + 1 :]:
                # The ESP courtyard includes the antenna keep-out, which is air
                # once the antenna sits on the board edge. Collide on the body.
                same = sa == sb or both_a or both_b
                if same and boxes_overlap(ba, bb, 0.20):
                    problems.append(f"body {ra}/{sa} overlaps {rb}/{sb} {fmt(ba)} {fmt(bb)}")
        pads = self.pad_boxes
        for i, (na, ba, ra, numa, tha) in enumerate(pads):
            sa = self.parts[ra].IsFlipped()
            for nb, bb, rb, numb, thb in pads[i + 1 :]:
                if ra == rb and numa == numb:
                    continue
                if na == nb:
                    continue
                sb = self.parts[rb].IsFlipped()
                if not (tha or thb or sa == sb):
                    continue
                gap = box_gap(ba, bb)
                if gap < LV_GAP - 0.01:
                    problems.append(f"pad {ra}.{numa} to {rb}.{numb} is {gap:.2f} mm")
                    if len(problems) > 40:
                        return problems
        for name, box, ref, num, _tht in self.pad_boxes:
            if name in HV_NETS or name in PE_NETS:
                continue
            for hb in self.hv_boxes:
                gap = box_gap(box, hb)
                if gap < HV_GAP - 0.05:
                    problems.append(f"HV clearance {ref}.{num} ({name}) to primary is {gap:.2f} mm")
                    break
            for pb in self.pe_boxes:
                gap = box_gap(box, pb)
                if gap < HV_GAP - 0.05:
                    problems.append(f"PE clearance {ref}.{num} to LV is {gap:.2f} mm")
                    break
        for hb in self.hv_boxes:
            for pb in self.pe_boxes:
                gap = box_gap(hb, pb)
                if gap < PE_HV_GAP - 0.05:
                    problems.append(f"PE to mains copper is {gap:.2f} mm")
                    break
        return problems


def graphics_box(fp, layer):
    xs, ys = [], []
    for item in fp.GraphicalItems():
        if item.GetLayer() != layer:
            continue
        box = item.GetBoundingBox()
        xs.extend((to_mm(box.GetLeft()), to_mm(box.GetRight())))
        ys.extend((to_mm(box.GetBottom()), to_mm(box.GetTop())))
    if not xs:
        return None
    return (min(xs), min(ys), max(xs), max(ys))


def pad_box(pad):
    b = pad.GetBoundingBox()
    xs = [to_mm(b.GetLeft()), to_mm(b.GetRight())]
    ys = [to_mm(b.GetBottom()), to_mm(b.GetTop())]
    return (min(xs), min(ys), max(xs), max(ys))


def fmt(b):
    return f"({b[0]:.1f},{b[1]:.1f})-({b[2]:.1f},{b[3]:.1f})"


def place_passives(b, comps, nets):
    """Put each 0805 near the two pads it joins, on the top if it fits."""
    # A passive's two pins are on two nets. Find the other pads already placed.
    placed_pads = {}
    for name, nodes in nets:
        for ref, num in nodes:
            if ref in b.parts:
                fp = b.parts[ref]
                for pad in fp.Pads():
                    if pad.GetNumber() == num:
                        pos = pad.GetPosition()
                        placed_pads.setdefault((name, ref), (to_mm(pos.x), to_mm(pos.y)))
                        break

    def targets_for(ref, pins):
        groups = []
        for name, _num in pins:
            found = [(r, p) for (n, r), p in placed_pads.items() if n == name and r != ref]
            if not found:
                return None
            groups.append((name, found))
        return groups

    two_pin = {}
    for name, nodes in nets:
        for ref, num in nodes:
            if ref in b.parts or not ref.startswith(("R", "C")):
                continue
            lib = comps.get(ref, "")
            if "0805" not in lib:
                continue
            two_pin.setdefault(ref, (lib, []))
            two_pin[ref][1].append((name, num))

    pending = []
    for ref, (lib, pins) in sorted(two_pin.items()):
        pts = targets_for(ref, pins)
        if not pts or len(pts) < 2:
            pending.append(ref)
            continue
        spot = search_spot(b, lib, pts)
        if spot is None:
            pending.append(ref)
            continue
        x, y, rot, bottom = spot
        b.add(ref, lib, x, y, rot, bottom)
        fp = b.parts[ref]
        # Later 0805s must see these pads, or they land on top of each other.
        for pad in fp.Pads():
            pos = pad.GetPosition()
            b.pad_boxes.append(("", pad_box(pad), ref, pad.GetNumber(), False))
            for name, num in pins:
                if pad.GetNumber() == num:
                    placed_pads[(name, ref)] = (to_mm(pos.x), to_mm(pos.y))
    return pending


def search_spot(b, lib, groups):
    """Park the 0805 on the IC end of its nets, not halfway across the board."""
    power = {"GND", "+5V", "+3V3"}
    origins = []
    others = []
    for name, found in groups:
        pts = [p for _r, p in found]
        if name in power:
            others.extend(pts)
            continue
        ics = [p for r, p in found if r.startswith("U") or r == "J2"]
        origins.extend(ics or pts)
    if not origins:
        origins = others[:1]
        others = others[1:]
    other = others[0] if others else origins[-1]
    fp = load_fp(lib)
    scratch = pcbnew.CreateEmptyBoard()
    scratch.Add(fp)
    best = None
    for origin in origins:
        for dist in [i * 0.5 for i in range(0, 28)]:
            angles = (0,) if dist == 0 else range(0, 360, 30)
            for ang in angles:
                rad = math.radians(ang)
                x = origin[0] + dist * math.cos(rad)
                y = origin[1] + dist * math.sin(rad)
                for rot in (0, 90):
                    for bottom in (False, True):
                        if fp.IsFlipped():
                            fp.Flip(fp.GetPosition(), pcbnew.FLIP_DIRECTION_TOP_BOTTOM)
                        fp.SetPosition(xy(x, y))
                        fp.SetOrientationDegrees(rot)
                        if bottom:
                            fp.Flip(fp.GetPosition(), pcbnew.FLIP_DIRECTION_TOP_BOTTOM)
                        if not fits(b, fp, bottom):
                            continue
                        p1 = fp.FindPadByNumber("1").GetPosition()
                        p2 = fp.FindPadByNumber("2").GetPosition()
                        p1 = (to_mm(p1.x), to_mm(p1.y))
                        p2 = (to_mm(p2.x), to_mm(p2.y))
                        near = min(math.dist(p1, origin), math.dist(p2, origin))
                        far = min(math.dist(p1, other), math.dist(p2, other))
                        score = near + 0.05 * far
                        if bottom:
                            score += 0.8
                        if best is None or score < best[0]:
                            best = (score, x, y, rot, bottom)
            if best and best[0] < 2.2 and dist > 1.5:
                break
    if best is None:
        return None
    return best[1:]


def fits(b, fp, bottom):
    layer = pcbnew.B_CrtYd if bottom else pcbnew.F_CrtYd
    try:
        court = box_of_poly(fp.GetCourtyard(layer))
    except Exception:
        return False
    if court[0] < 1 or court[1] < 1 or court[2] > 112 or court[3] > 52:
        return False
    side = "B" if bottom else "F"
    for ref, s, other_court, both, box in b.courts:
        # Courtyard against courtyard, so DRC sees no overlap. U4's courtyard
        # is mostly antenna keep-out, so the module still collides on its body.
        if COURT_STRICT and ref != "U4" and (s == side or both) and not bottom and boxes_overlap(court, other_court, 0.0):
            return False
        if (s == side or both or bottom) and boxes_overlap(court, box, 1.0):
            # Bottom may sit opposite a top SMD that is not a module.
            if bottom and s == "F" and not both:
                continue
            return False
    for pad in fp.Pads():
        box = pad_box(pad)
        for hb in b.hv_boxes:
            if box_gap(box, hb) < HV_GAP:
                return False
        for pb in b.pe_boxes:
            if box_gap(box, pb) < HV_GAP:
                return False
        # Keep the back of through-hole pads clear, and keep every pad
        # 0.25 mm off copper it does not share a footprint with.
        for name, ob, ref, num, tht in b.pad_boxes:
            if ref not in b.parts:
                continue
            other_bottom = b.parts[ref].IsFlipped()
            if not (tht or other_bottom == bottom):
                continue
            if box_gap(box, ob) < 0.25:
                return False
    return True


def silk(board, text, x, y, layer=pcbnew.F_SilkS, left=False):
    item = pcbnew.PCB_TEXT(board)
    item.SetText(text)
    item.SetPosition(xy(x, y))
    item.SetLayer(layer)
    item.SetTextSize(xy(1.0, 1.0))
    item.SetTextThickness(mm(0.15))
    if left:
        item.SetHorizJustify(pcbnew.GR_TEXT_H_ALIGN_LEFT)
    board.Add(item)


def edge(board, points):
    for (x1, y1), (x2, y2) in zip(points, points[1:] + points[:1]):
        seg = pcbnew.PCB_SHAPE(board)
        seg.SetShape(pcbnew.SHAPE_T_SEGMENT)
        seg.SetStart(xy(x1, y1))
        seg.SetEnd(xy(x2, y2))
        seg.SetLayer(pcbnew.Edge_Cuts)
        seg.SetWidth(mm(0.05))
        board.Add(seg)


def configure(board):
    ds = board.GetDesignSettings()
    ds.SetCopperLayerCount(2)
    ds.m_MinClearance = mm(0.20)
    ds.m_TrackMinWidth = mm(0.20)
    ds.m_ViasMinSize = mm(0.80)
    ds.m_ViasMinDrill = mm(0.40)
    ds.m_MinThroughDrill = mm(0.30)
    ds.m_CopperEdgeClearance = mm(0.50)
    if hasattr(ds, "m_ProhibitOverlappingCourtyards"):
        ds.m_ProhibitOverlappingCourtyards = False
    ds.m_HoleClearance = mm(0.25)
    ds.m_HoleToHoleMin = mm(0.25)
    ds.m_SilkClearance = mm(0.10)
    ds.m_SolderMaskToCopperClearance = mm(0.05)
    ds.m_ViasMinAnnularWidth = mm(0.15)
    ds.m_TentViasFront = True
    ds.m_TentViasBack = True
    nc = ds.m_NetSettings.GetDefaultNetclass()
    nc.SetClearance(mm(LV_GAP))
    nc.SetTrackWidth(mm(0.25))
    nc.SetViaDiameter(mm(0.80))
    nc.SetViaDrill(mm(0.40))


def add_classes(board, names):
    ns = board.GetDesignSettings().m_NetSettings
    classes = ns.GetNetclasses()

    def make(name, clearance, width):
        nc = pcbnew.NETCLASS(name)
        nc.SetClearance(mm(clearance))
        nc.SetTrackWidth(mm(width))
        nc.SetViaDiameter(mm(0.80))
        nc.SetViaDrill(mm(0.40))
        if hasattr(nc, "SetPriority"):
            nc.SetPriority(10 if name != "Default" else 0)
        try:
            ns.SetNetclass(name, nc)
        except TypeError:
            try:
                classes[name] = nc
            except Exception as exc:
                print("netclass insert failed", name, exc)

    make("HV", 0.80, 1.00)
    make("LV", 0.20, 0.25)
    make("PE", 0.80, 1.00)
    for name in names:
        if name in HV_NETS:
            cls = "HV"
        elif name in PE_NETS:
            cls = "PE"
        else:
            cls = "LV"
        try:
            ns.SetNetclassPatternAssignment(name, cls)
        except TypeError:
            try:
                ns.SetNetclassPatternAssignment(cls, name)
            except TypeError as exc:
                print("pattern assignment failed", exc)
                return


def write_dru(path):
    open(path, "w", encoding="utf-8").write(
        """(version 1)
(rule "Cheap PCBWay track and space"
  (constraint track_width (min 0.20mm))
  (constraint clearance (min 0.20mm))
  (condition "A.Type == 'track' || A.Type == 'via' || A.Type == 'pad'"))
(rule "Via drill stays in the standard tier"
  (constraint hole_size (min 0.30mm))
  (constraint via_diameter (min 0.80mm))
  (condition "A.Type == 'via'"))
(rule "Primary to secondary"
  (constraint clearance (min 6.0mm))
  (condition "A.NetClass == 'HV' && B.NetClass == 'LV'"))
(rule "Earth to secondary"
  (constraint clearance (min 6.0mm))
  (condition "A.NetClass == 'PE' && B.NetClass == 'LV'"))
(rule "Earth to mains"
  (constraint clearance (min 3.0mm))
  (condition "A.NetClass == 'PE' && B.NetClass == 'HV'"))
(rule "Slide rails: no parts"
  (constraint disallow footprint)
  (condition "A.Reference != 'U4' && (A.intersectsArea('RAIL_TOP') || A.intersectsArea('RAIL_BOTTOM'))"))
"""
    )


class Grid:
    def __init__(self, outline):
        self.x0, self.y0, self.x1, self.y1 = outline
        self.nx = int((self.x1 - self.x0) / STEP) + 4
        self.ny = int((self.y1 - self.y0) / STEP) + 4
        self.block = [bytearray(self.nx * self.ny), bytearray(self.nx * self.ny)]
        self.via = bytearray(self.nx * self.ny)

    def cell(self, x, y):
        return int(round((x - self.x0) / STEP)), int(round((y - self.y0) / STEP))

    def inside(self, i, j):
        return 0 <= i < self.nx and 0 <= j < self.ny

    def mm(self, i, j):
        return self.x0 + i * STEP, self.y0 + j * STEP

    def mark(self, arr, x, y, radius):
        i, j = self.cell(x, y)
        r = int(math.ceil(radius / STEP))
        for dj in range(-r, r + 1):
            for di in range(-r, r + 1):
                if di * di + dj * dj > r * r:
                    continue
                ii, jj = i + di, j + dj
                if self.inside(ii, jj):
                    arr[jj * self.nx + ii] = 1

    def mark_box(self, arr, box, extra):
        x0 = max(self.x0, box[0] - extra)
        y0 = max(self.y0, box[1] - extra)
        x1 = min(self.x1, box[2] + extra)
        y1 = min(self.y1, box[3] + extra)
        i0, j0 = self.cell(x0, y0)
        i1, j1 = self.cell(x1, y1)
        for j in range(max(0, j0), min(self.ny, j1 + 1)):
            row = j * self.nx
            for i in range(max(0, i0), min(self.nx, i1 + 1)):
                arr[row + i] = 1


def route(b):
    """Orthogonal grid router. GND stitches SMD pads to a through-hole pad;
    the pour joins the through-hole pads."""
    outline = b.outline
    vias_obs.clear()
    laid_paths.clear()
    pads = []
    for name, box, ref, num, tht in b.pad_boxes:
        cx = (box[0] + box[2]) / 2
        cy = (box[1] + box[3]) / 2
        fp = b.parts[ref]
        side = "B" if fp.IsFlipped() else "F"
        pads.append({"net": name, "box": box, "ref": ref, "num": num, "tht": tht, "c": (cx, cy), "side": side})

    segs = []  # (net, layer, x1, y1, x2, y2, width)

    def width_of(net):
        if net in HV_NETS:
            return 1.0
        if net in POWER_WIDE:
            return 0.6
        return 0.25

    def clearance(net, other):
        if net == other:
            return 0.0
        a_hv, b_hv = net in HV_NETS, other in HV_NETS
        a_pe, b_pe = net in PE_NETS, other in PE_NETS
        if a_hv and b_hv:
            return 0.80
        if (a_hv and b_pe) or (b_hv and a_pe):
            return PE_HV_GAP
        if a_hv or b_hv or a_pe or b_pe:
            return HV_GAP
        return LV_GAP

    order = []
    for name in b.net_by_name:
        count = sum(1 for p in pads if p["net"] == name)
        if count < 2 or name == "GND" or name in PE_NETS:
            continue
        if name in HV_NETS:
            rank = 0
        elif name == "Net-(J2-Pin_2)":
            # Take the empty bottom channel before the power nets wander into it.
            rank = 1
        elif name in POWER_WIDE:
            rank = 2
        else:
            rank = 3
        order.append((rank, count, name))
    order.sort()
    failed = []
    for _rank, _count, name in order:
        ok = route_net(name, pads, segs, outline, width_of(name), clearance)
        if not ok:
            failed.append(name)
    gnd_smd = [p for p in pads if p["net"] == "GND" and not p["tht"]]
    gnd_pth = [p for p in pads if p["net"] == "GND" and p["tht"]]
    for src in gnd_smd:
        opts = sorted(gnd_pth, key=lambda q: math.dist(src["c"], q["c"]))[:5]
        hit = False
        for dst in opts:
            if route_net("GND", pads, segs, outline, 0.35, clearance, only=[src, dst], limit=150000):
                hit = True
                break
        if not hit:
            failed.append(f"GND {src['ref']}.{src['num']}")
    smooth_tracks(pads, segs, outline, clearance)
    for net, layer, x1, y1, x2, y2, width in segs:
        if (x1, y1) == (x2, y2):
            continue
        tr = pcbnew.PCB_TRACK(b.board)
        tr.SetStart(xy(x1, y1))
        tr.SetEnd(xy(x2, y2))
        tr.SetWidth(mm(width))
        tr.SetLayer(layer)
        tr.SetNet(b.net(net))
        b.board.Add(tr)
    return failed


def route_net(name, pads, segs, outline, width, clearance_fn, only=None, limit=900000):
    mine = list(only) if only is not None else [p for p in pads if p["net"] == name]
    if len(mine) < 2:
        return True
    g = build_grid(name, pads, segs, outline, width, clearance_fn)

    connected = [mine[0]]
    own_segs = []
    pending = list(mine[1:])
    while pending:
        pending.sort(key=lambda p: min(math.dist(p["c"], c["c"]) for c in connected))
        target = pending.pop(0)
        goals = set()
        for src in connected:
            goals |= pad_cells(g, src)
        for net, layer, x1, y1, x2, y2, _w in own_segs:
            goals |= seg_cells(g, layer, x1, y1, x2, y2)
        start_cells = pad_cells(g, target)
        path = astar(g, start_cells, goals, name in HV_NETS, limit)
        if path is None:
            print(f"  no route for {name}: {target['ref']}.{target['num']}")
            return False
        lay_path(name, path, g, width, own_segs, segs)
        connected.append(target)
    nail_pads(name, mine, segs, pads)
    return True


def build_grid(name, pads, segs, outline, width, clearance_fn):
    """Blocked-cell grid for one net's track centreline: foreign copper, edges,
    rails, the isolation slot and the antenna keep-out."""
    g = Grid(outline)
    # Block foreign copper.
    extra_track = width / 2
    for p in pads:
        if p["net"] == name:
            continue
        gap = clearance_fn(name, p["net"]) + extra_track
        for layer_i, arr in enumerate(g.block):
            if p["tht"] or (p["side"] == "F" and layer_i == 0) or (p["side"] == "B" and layer_i == 1):
                g.mark_box(arr, p["box"], gap)
        g.mark_box(g.via, p["box"], clearance_fn(name, p["net"]) + 0.40)
    for net, layer, x1, y1, x2, y2, w in segs:
        if net == name:
            continue
        gap = clearance_fn(name, net) + extra_track + w / 2
        stamp_seg(g, g.block[0 if layer == pcbnew.F_Cu else 1], x1, y1, x2, y2, gap)
        stamp_seg(g, g.via, x1, y1, x2, y2, clearance_fn(name, net) + 0.40 + w / 2)
    for vnet, vx, vy in vias_obs:
        if vnet == name:
            continue
        gap = clearance_fn(name, vnet) + extra_track + 0.40
        g.mark(g.block[0], vx, vy, gap)
        g.mark(g.block[1], vx, vy, gap)
        g.mark(g.via, vx, vy, clearance_fn(name, vnet) + 0.80)
    # Antenna keepout, board edge, and the isolation slot are absolute.
    x0, y0, x1, y1 = outline
    # Long edges are slide rails: copper stays RAIL_KEEP in from them.
    rail_track = RAIL_KEEP + extra_track + 0.05
    rail_via = RAIL_KEEP + 0.40 + 0.05
    for arr, rail in ((g.block[0], rail_track), (g.block[1], rail_track), (g.via, rail_via)):
        g.mark_box(arr, (x0, y0, x1, y0 + rail), 0)
        g.mark_box(arr, (x0, y1 - rail, x1, y1), 0)
    # Short edges, plus the 45 degree lead-in corners.
    for arr in (g.block[0], g.block[1], g.via):
        g.mark_box(arr, (x0, y0, x0 + 0.55 + LEAD_CHAMFER, y1), 0)
        g.mark_box(arr, (x1 - 0.55 - LEAD_CHAMFER, y0, x1, y1), 0)
        g.mark_box(arr, SLOT, 0.80)
        g.mark_box(arr, ANTENNA, 0.30)
    if name in HV_NETS:
        # Primary copper stays on the top and on the mains side of the slot.
        g.block[1][:] = b"\x01" * len(g.block[1])
        g.mark_box(g.block[0], (SLOT[0] - 1, outline[1], outline[2], outline[3]), 0)

    return g


def stamp_seg(g, arr, x1, y1, x2, y2, radius):
    length = math.hypot(x2 - x1, y2 - y1)
    steps = max(1, int(length / STEP))
    for s in range(steps + 1):
        t = s / steps
        g.mark(arr, x1 + (x2 - x1) * t, y1 + (y2 - y1) * t, radius)


def copper_box(x1, y1, x2, y2, width):
    half = width / 2
    return (min(x1, x2) - half, min(y1, y2) - half, max(x1, x2) + half, max(y1, y2) + half)


def nail_clear(name, layer, x1, y1, x2, y2, width, segs, pads):
    """A nail is a free segment. Keep it off foreign copper."""
    if abs(x1 - x2) < 0.01 and abs(y1 - y2) < 0.01:
        return True
    mine = copper_box(x1, y1, x2, y2, width)
    for net, ly, a, b, c, d, w in segs:
        if net == name or ly != layer:
            continue
        if box_gap(mine, copper_box(a, b, c, d, w)) < LV_GAP - 0.005:
            return False
    for pad in pads:
        if pad["net"] == name:
            continue
        if not pad["tht"]:
            side_layer = pcbnew.F_Cu if pad["side"] == "F" else pcbnew.B_Cu
            if side_layer != layer:
                continue
        if box_gap(mine, pad["box"]) < LV_GAP - 0.005:
            return False
    for vnet, vx, vy in vias_obs:
        if vnet == name:
            continue
        via = (vx - 0.40, vy - 0.40, vx + 0.40, vy + 0.40)
        if box_gap(mine, via) < LV_GAP - 0.005:
            return False
    return True


def nail_pads(name, mine, segs, pads):
    """Land each track on the pad center. A bbox corner is not copper on a round pad."""
    ends = []
    for net, layer, x1, y1, x2, y2, width in segs:
        if net != name:
            continue
        ends.append((layer, x1, y1, width))
        ends.append((layer, x2, y2, width))
    for vnet, vx, vy in vias_obs:
        if vnet == name:
            ends.append((pcbnew.F_Cu, vx, vy, 0.25))
    for pad in mine:
        cx, cy = pad["c"]
        bw = pad["box"][2] - pad["box"][0]
        bh = pad["box"][3] - pad["box"][1]
        need = 0.35 * min(bw, bh)
        if any(math.hypot(x - cx, y - cy) <= need for _layer, x, y, _w in ends):
            continue
        near = None
        for layer, x, y, width in ends:
            dist = math.hypot(x - cx, y - cy)
            if dist < 1.4 and (near is None or dist < near[0]):
                near = (dist, layer, x, y, width)
        if near is None:
            print(f"  nail miss {name} {pad['ref']}.{pad['num']}")
            continue
        _dist, layer, x, y, width = near
        runs = []
        aligned = abs(x - cx) < 0.05 or abs(y - cy) < 0.05
        if aligned and nail_clear(name, layer, x, y, cx, cy, width, segs, pads):
            runs = [(x, y, cx, cy)]
        else:
            for mx, my in ((cx, y), (x, cy)):
                if nail_clear(name, layer, x, y, mx, my, width, segs, pads) and nail_clear(
                    name, layer, mx, my, cx, cy, width, segs, pads
                ):
                    runs = [(x, y, mx, my), (mx, my, cx, cy)]
                    break
        if not runs:
            print(f"  nail miss {name} {pad['ref']}.{pad['num']}")
            continue
        for x1, y1, x2, y2 in runs:
            segs.append((name, layer, x1, y1, x2, y2, width))
            ends.append((layer, x2, y2, width))


def pad_cells(g, pad):
    cells = set()
    x0, y0, x1, y1 = pad["box"]
    # Stay off the bbox corners. Round pads do not fill them.
    ix = (x1 - x0) * 0.22
    iy = (y1 - y0) * 0.22
    x0, y0, x1, y1 = x0 + ix, y0 + iy, x1 - ix, y1 - iy
    # Shrink a touch so the centerline starts on the pad copper.
    i0, j0 = g.cell(x0 + 0.05, y0 + 0.05)
    i1, j1 = g.cell(x1 - 0.05, y1 - 0.05)
    if i1 < i0:
        i0 = i1 = g.cell((x0 + x1) / 2, y0)[0]
    if j1 < j0:
        j0 = j1 = g.cell(x0, (y0 + y1) / 2)[1]
    layers = (0, 1) if pad["tht"] else ((0,) if pad["side"] == "F" else (1,))
    for layer in layers:
        for j in range(j0, j1 + 1):
            for i in range(i0, i1 + 1):
                if g.inside(i, j):
                    cells.add((layer, i, j))
    if not cells:
        i, j = g.cell(*pad["c"])
        layer = 0 if pad["side"] == "F" or pad["tht"] else 1
        if g.inside(i, j):
            cells.add((layer, i, j))
    return cells


def seg_cells(g, layer, x1, y1, x2, y2):
    cells = set()
    li = 0 if layer == pcbnew.F_Cu else 1
    length = math.hypot(x2 - x1, y2 - y1)
    steps = max(1, int(length / STEP))
    for s in range(steps + 1):
        t = s / steps
        i, j = g.cell(x1 + (x2 - x1) * t, y1 + (y2 - y1) * t)
        if g.inside(i, j):
            cells.add((li, i, j))
    return cells


def astar(g, starts, goals, hv, limit=900000):
    if not starts or not goals:
        return None
    if starts & goals:
        layer, i, j = next(iter(starts & goals))
        return [(layer, i, j)]
    goal_list = list(goals)
    open_h = []
    dist = {}
    prev = {}
    for s in starts:
        dist[s] = 0
        heapq.heappush(open_h, (0, 0, s))
    seen = 0
    while open_h:
        _score, gcost, cur = heapq.heappop(open_h)
        if gcost > dist.get(cur, 1e18):
            continue
        if cur in goals:
            path = [cur]
            while cur in prev:
                cur = prev[cur]
                path.append(cur)
            path.reverse()
            return path
        layer, i, j = cur
        seen += 1
        if seen > limit:
            return None
        for di, dj, step_cost in ((1, 0, 1), (-1, 0, 1), (0, 1, 1), (0, -1, 1)):
            ni, nj = i + di, j + dj
            if not g.inside(ni, nj):
                continue
            nxt = (layer, ni, nj)
            if g.block[layer][nj * g.nx + ni] and nxt not in goals:
                continue
            nd = gcost + step_cost + (0.15 if layer == 1 else 0)
            if nd < dist.get(nxt, 1e18):
                dist[nxt] = nd
                prev[nxt] = cur
                gx, gy = goal_list[0][1], goal_list[0][2]
                heapq.heappush(open_h, (nd + abs(ni - gx) + abs(nj - gy), nd, nxt))
        if not hv and not g.via[j * g.nx + i] and not g.block[1 - layer][j * g.nx + i]:
            nxt = (1 - layer, i, j)
            nd = gcost + 8
            if nd < dist.get(nxt, 1e18):
                dist[nxt] = nd
                prev[nxt] = cur
                heapq.heappush(open_h, (nd + 8, nd, nxt))
    return None


def emit_seg(name, layer, x1, y1, x2, y2, width, own_segs, segs):
    if abs(x1 - x2) < 0.01 and abs(y1 - y2) < 0.01:
        return
    pcb_layer = pcbnew.F_Cu if layer == 0 else pcbnew.B_Cu
    own_segs.append((name, pcb_layer, x1, y1, x2, y2, width))
    segs.append(own_segs[-1])


def lay_path(name, path, g, width, own_segs, segs):
    """Lay the router's orthogonal cell path. smooth_tracks() straightens it later."""
    if len(path) < 2:
        return
    made = []
    start = len(segs)
    layer, i, j = path[0]
    sx, sy = g.mm(i, j)
    px, py = sx, sy
    direction = None
    for k in range(1, len(path)):
        layer2, i2, j2 = path[k]
        x, y = g.mm(i2, j2)
        if layer2 != layer:
            emit_seg(name, layer, sx, sy, px, py, width, own_segs, segs)
            via = pcbnew.PCB_VIA(g_board)
            via.SetPosition(xy(px, py))
            via.SetWidth(mm(0.80))
            via.SetDrill(mm(0.40))
            via.SetViaType(pcbnew.VIATYPE_THROUGH)
            via.SetNet(g_builder.net(name))
            g_board.Add(via)
            vias_obs.append((name, px, py))
            layer = layer2
            sx, sy = px, py
            direction = None
            i, j = i2, j2
        else:
            step = (i2 - i, j2 - j)
            if direction is not None and step != direction:
                emit_seg(name, layer, sx, sy, px, py, width, own_segs, segs)
                sx, sy = px, py
            direction = step
            i, j = i2, j2
        px, py = x, y
    emit_seg(name, layer, sx, sy, px, py, width, own_segs, segs)
    made = segs[start:]
    laid_paths.append([name, list(path), width, made])


def smooth_tracks(pads, segs, outline, clearance_fn):
    """Second pass, after every net is routed.

    The router moves in four directions on a 0.127 mm grid, so a track that
    bends round a round pad comes back as a one-cell staircase: that is the
    wiggle on the "curved" tracks. Each laid path is redrawn as straight and
    45 degree legs with chamfered corners, checked against a grid of the final
    foreign copper, so it cannot close a channel another net needed. Cells
    where other copper of the same net lands (path ends, vias, pad nails) are
    pinned, so every junction stays connected.
    """
    by_net = {}
    for item in laid_paths:
        by_net.setdefault(item[0], []).append(item)
    start = sum(len(item[3]) for item in laid_paths)
    # A track hemmed in by a neighbour that is still a staircase can only
    # straighten once the neighbour has, so repeat until nothing changes.
    for sweep in range(6):
        before = [list(item[1]) for item in laid_paths]
        smooth_sweep(by_net, pads, segs, outline, clearance_fn)
        if [item[1] for item in laid_paths] == before:
            break
    end = sum(len(item[3]) for item in laid_paths)
    print(f"smoothed {len(laid_paths)} paths in {sweep + 1} sweeps, {start} -> {end} segments")


def densify(pts, layer):
    cells = [(layer, pts[0][0], pts[0][1])]
    for (i1, j1), (i2, j2) in zip(pts, pts[1:]):
        si, sj = _sign(i2 - i1), _sign(j2 - j1)
        i, j = i1, j1
        while (i, j) != (i2, j2):
            i, j = i + si, j + sj
            cells.append((layer, i, j))
    return cells


def smooth_sweep(by_net, pads, segs, outline, clearance_fn):
    for name, items in by_net.items():
        width = max(item[2] for item in items)
        g = build_grid(name, pads, segs, outline, width, clearance_fn)
        laid = {id(t) for item in items for t in item[3]}
        ends = []  # (cell, id of the seg it belongs to) for this net's copper
        for t in segs:
            if t[0] == name:
                for x, y in ((t[2], t[3]), (t[4], t[5])):
                    ends.append((g.cell(x, y), id(t)))
        new_items = []
        new_paths = []
        for _n, path, w, made in items:
            mine = {id(t) for t in made}
            # Pin where other copper of this net lands, the path ends and its vias.
            pinned = {cell for cell, owner in ends if owner not in mine}
            pinned |= {(path[0][1], path[0][2]), (path[-1][1], path[-1][2])}
            pinned |= {(a[1], a[2]) for a, c in zip(path, path[1:]) if a[0] != c[0]}
            pieces = []
            cur = [path[0]]
            for cell in path[1:]:
                if cell[0] != cur[-1][0]:
                    pieces.append(cur)
                    cur = [cell]
                    continue
                cur.append(cell)
                if (cell[1], cell[2]) in pinned and cell is not path[-1]:
                    pieces.append(cur)
                    cur = [cell]
            pieces.append(cur)
            fresh = []
            new_path = []
            for piece in pieces:
                layer = piece[0][0]
                pts = smooth_run(g, layer, [(i, j) for _l, i, j in piece])
                cells = densify(pts, layer)
                if new_path and new_path[-1] == cells[0]:
                    cells = cells[1:]
                new_path.extend(cells)
                pcb_layer = pcbnew.F_Cu if layer == 0 else pcbnew.B_Cu
                for (i1, j1), (i2, j2) in zip(pts, pts[1:]):
                    x1, y1 = g.mm(i1, j1)
                    x2, y2 = g.mm(i2, j2)
                    if abs(x1 - x2) < 0.01 and abs(y1 - y2) < 0.01:
                        continue
                    fresh.append((name, pcb_layer, x1, y1, x2, y2, w))
            new_items.append(fresh)
            new_paths.append(new_path)
        segs[:] = [t for t in segs if id(t) not in laid]
        for rec, fresh, cells in zip(items, new_items, new_paths):
            segs.extend(fresh)
            rec[3] = fresh
            rec[1] = cells


def _sign(v):
    return (v > 0) - (v < 0)


def leg_free(g, layer, a, b, ok):
    """True if the straight or 45 degree centreline a->b stays on free cells.
    A diagonal step also needs both side cells free, so it never cuts a corner."""
    di, dj = b[0] - a[0], b[1] - a[1]
    if di and dj and abs(di) != abs(dj):
        return False
    sx, sy = _sign(di), _sign(dj)
    arr = g.block[layer]

    def free(i, j):
        return (i, j) in ok or (g.inside(i, j) and not arr[j * g.nx + i])

    i, j = a
    for _ in range(max(abs(di), abs(dj))):
        if sx and sy and not (free(i + sx, j) and free(i, j + sy)) and not (
            RELAXED_DIAG and (free(i + sx, j) or free(i, j + sy))
        ):
            return False
        i, j = i + sx, j + sy
        if not free(i, j):
            return False
    return True


def _dir(a, b):
    return (_sign(b[0] - a[0]), _sign(b[1] - a[1]))


def smooth_run(g, layer, cells, lookahead=120):
    """Octilinear string pulling over one single-layer cell path."""
    if len(cells) < 2:
        return cells
    ok = set(cells)
    n = len(cells)
    pts = [cells[0]]
    a = 0
    heading = None
    while a < n - 1:
        best = None
        misses = 0
        for bi in range(a + 1, n):
            A, B = cells[a], cells[bi]
            dx, dy = B[0] - A[0], B[1] - A[1]
            m = min(abs(dx), abs(dy))
            diag = (_sign(dx) * m, _sign(dy) * m)
            options = []
            for mid in ((A[0] + diag[0], A[1] + diag[1]), (B[0] - diag[0], B[1] - diag[1])):
                if mid in options:
                    continue
                options.append(mid)
            hit = None
            for mid in options:
                if leg_free(g, layer, A, mid, ok) and leg_free(g, layer, mid, B, ok):
                    first = _dir(A, mid) if mid != A else _dir(mid, B)
                    turn = 0 if heading is None else abs(first[0] - heading[0]) + abs(first[1] - heading[1])
                    if hit is None or turn < hit[0]:
                        hit = (turn, mid)
            if hit:
                best = (bi, hit[1])
                misses = 0
            else:
                misses += 1
                if misses > lookahead:
                    break
        if best is None:
            best = (a + 1, cells[a])
        bi, mid = best
        if mid != cells[a] and mid != cells[bi]:
            pts.append(mid)
        pts.append(cells[bi])
        heading = _dir(pts[-2], pts[-1])
        a = bi
    # Drop collinear points.
    out = [pts[0]]
    for p in pts[1:]:
        if len(out) >= 2 and _dir(out[-2], out[-1]) == _dir(out[-1], p):
            out[-1] = p
        else:
            out.append(p)
    # Chamfer 90 degree (and sharper) corners with a 45 degree leg.
    changed = True
    while changed:
        changed = False
        for k in range(1, len(out) - 1):
            p0, p, p1 = out[k - 1], out[k], out[k + 1]
            u, v = _dir(p0, p), _dir(p, p1)
            if u[0] * v[0] + u[1] * v[1] > 0:
                continue  # already a 45 degree bend
            len_in = max(abs(p[0] - p0[0]), abs(p[1] - p0[1]))
            len_out = max(abs(p1[0] - p[0]), abs(p1[1] - p[1]))
            lim_in = len_in if k == 1 else len_in // 2
            lim_out = len_out if k == len(out) - 2 else len_out // 2
            top = min(CORNER_CHAMFER, lim_in, lim_out)
            if k == 1:
                top = min(top, len_in - 1)
            if k == len(out) - 2:
                top = min(top, len_out - 1)
            for d in range(top, 0, -1):
                q0 = (p[0] - u[0] * d, p[1] - u[1] * d)
                q1 = (p[0] + v[0] * d, p[1] + v[1] * d)
                if leg_free(g, layer, q0, q1, ok):
                    out[k : k + 1] = [q0, q1]
                    changed = True
                    break
            if changed:
                break
    return out


def stamp_own(g, layer, x1, y1, x2, y2, width):
    # Own copper is not an obstacle for this net.
    return


# Filled in by main so the router can add vias without a global hunt.
g_board = None
g_builder = None
vias_obs = []  # (net, x, y) so the next net treats vias as copper
laid_paths = []  # (net, cell path, width, [seg tuples]) for smooth_tracks()
SLOT = (47.6, 18.0, 49.0, 36.0)  # updated once PS1 is placed
ANTENNA = (0, 0, 0, 0)


def _pt_seg(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    ll = dx * dx + dy * dy
    t = 0.0 if ll == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / ll))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def _seg_seg(a, b):
    (ax, ay, bx, by), (cx, cy, dx, dy) = a, b

    def orient(px, py, qx, qy, rx, ry):
        return (qx - px) * (ry - py) - (qy - py) * (rx - px)

    o1 = orient(ax, ay, bx, by, cx, cy)
    o2 = orient(ax, ay, bx, by, dx, dy)
    o3 = orient(cx, cy, dx, dy, ax, ay)
    o4 = orient(cx, cy, dx, dy, bx, by)
    if o1 * o2 < 0 and o3 * o4 < 0:
        return 0.0
    return min(
        _pt_seg(ax, ay, cx, cy, dx, dy),
        _pt_seg(bx, by, cx, cy, dx, dy),
        _pt_seg(cx, cy, ax, ay, bx, by),
        _pt_seg(dx, dy, ax, ay, bx, by),
    )


def _box_edges(b):
    x0, y0, x1, y1 = b
    return [(x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)]


def _item_gap(a, b):
    """Items are ("box", box, 0) or ("seg", (x1, y1, x2, y2), half_width)."""
    ka, ga, ra = a
    kb, gb, rb = b
    if ka == "box" and kb == "box":
        return box_gap(ga, gb)
    if ka == "box":
        a, b = b, a
        ka, ga, ra, kb, gb, rb = kb, gb, rb, ka, ga, ra
    if kb == "box":
        x0, y0, x1, y1 = gb
        if any(x0 <= x <= x1 and y0 <= y <= y1 for x, y in ((ga[0], ga[1]), (ga[2], ga[3]))):
            return 0.0
        d = min(_seg_seg(ga, e) for e in _box_edges(gb))
        return max(0.0, d - ra)
    return max(0.0, _seg_seg(ga, gb) - ra - rb)


def isolation_gap(board):
    """Minimum copper gap. Pads are boxes, tracks are true capsules (45 degree legs too)."""
    items = []
    for fp in board.GetFootprints():
        for pad in fp.Pads():
            items.append((pad.GetNetname(), ("box", pad_box(pad), 0.0)))
    for track in board.GetTracks():
        net = track.GetNetname()
        if track.GetClass() == "PCB_VIA":
            x = to_mm(track.GetPosition().x)
            y = to_mm(track.GetPosition().y)
            radius = to_mm(track.GetWidth(pcbnew.F_Cu)) / 2
            items.append((net, ("seg", (x, y, x, y), radius)))
            continue
        x1, y1 = to_mm(track.GetStart().x), to_mm(track.GetStart().y)
        x2, y2 = to_mm(track.GetEnd().x), to_mm(track.GetEnd().y)
        half = to_mm(track.GetWidth()) / 2
        items.append((net, ("seg", (x1, y1, x2, y2), half)))
    best = {"hv_lv": 99.0, "pe_lv": 99.0, "pe_hv": 99.0}
    for i, (na, ba) in enumerate(items):
        a_hv = na in HV_NETS
        a_pe = na in PE_NETS
        if not a_hv and not a_pe:
            continue
        for nb, bb in items:
            if na == nb:
                continue
            b_hv = nb in HV_NETS
            b_pe = nb in PE_NETS
            if a_hv and b_hv:
                continue
            gap = _item_gap(ba, bb)
            if (a_hv and b_pe) or (a_pe and b_hv):
                best["pe_hv"] = min(best["pe_hv"], gap)
            elif a_hv and not b_pe:
                best["hv_lv"] = min(best["hv_lv"], gap)
            elif a_pe and not b_hv:
                best["pe_lv"] = min(best["pe_lv"], gap)
    return best


def add_zone(board, net, points, holes=None):
    zone = pcbnew.ZONE(board)
    zone.SetLayer(pcbnew.B_Cu)
    zone.SetNet(net)
    # Full contact. Thermal spokes were starving the opto ground pins.
    if hasattr(zone, "SetPadConnection"):
        zone.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL)
    if hasattr(zone, "SetLocalClearance"):
        zone.SetLocalClearance(mm(0.25))
    outline = zone.Outline()
    outline.NewOutline()
    for x, y in points:
        outline.Append(int(mm(x)), int(mm(y)))
    for hole in holes or []:
        outline.NewHole()
        for x, y in hole:
            outline.Append(int(mm(x)), int(mm(y)))
    board.Add(zone)
    filler = pcbnew.ZONE_FILLER(board)
    filler.Fill(board.Zones())


def pose_of(fp):
    pos = fp.GetPosition()
    return (to_mm(pos.x), to_mm(pos.y), fp.GetOrientationDegrees(), fp.IsFlipped())


def place_rot(fp, x, y, rot, bottom):
    if fp.IsFlipped():
        fp.Flip(fp.GetPosition(), pcbnew.FLIP_DIRECTION_TOP_BOTTOM)
    fp.SetPosition(xy(x, y))
    fp.SetOrientationDegrees(rot)
    if bottom and not fp.IsFlipped():
        fp.Flip(fp.GetPosition(), pcbnew.FLIP_DIRECTION_TOP_BOTTOM)


def center_of(fp, num):
    pad = fp.FindPadByNumber(str(num))
    pos = pad.GetPosition()
    return (to_mm(pos.x), to_mm(pos.y))


def refresh_court(b, ref):
    fp = b.parts[ref]
    side = "B" if fp.IsFlipped() else "F"
    layer = pcbnew.B_CrtYd if fp.IsFlipped() else pcbnew.F_CrtYd
    court = box_of_poly(fp.GetCourtyard(layer))
    body = graphics_box(fp, pcbnew.F_Fab) or court
    tht = any(p.GetDrillSize().x > 0 for p in fp.Pads())
    blocks_both = tht or ref in ("PS1", "U4")
    b.courts = [item for item in b.courts if item[0] != ref]
    b.courts.append((ref, side, court, blocks_both, body))


def live_clear(b, fp, ref):
    """Body and pad clearance for a part that was just moved."""
    body = graphics_box(fp, pcbnew.F_Fab)
    if body is None:
        return False
    for other_ref, other in b.parts.items():
        if other_ref == ref or other.IsFlipped():
            continue
        other_body = graphics_box(other, pcbnew.F_Fab)
        if other_body and boxes_overlap(body, other_body, 0.30):
            return False
        for pad in fp.Pads():
            box = pad_box(pad)
            for other_pad in other.Pads():
                if box_gap(box, pad_box(other_pad)) < 0.25:
                    return False
    return True


def pins_of(nets, ref):
    found = {}
    for name, nodes in nets:
        for node_ref, num in nodes:
            if node_ref == ref:
                found[num] = name
    return found


def seat_bridge(b, ref, ic, nets):
    """Lay a resistor parallel to two adjacent IC pads, just off that row."""
    if ref not in b.parts or ic not in b.parts:
        return
    pins = pins_of(nets, ref)
    if len(pins) != 2:
        return
    targets = {}
    for num, name in pins.items():
        pts = []
        for net_name, nodes in nets:
            if net_name != name:
                continue
            for node_ref, node_num in nodes:
                if node_ref == ic:
                    pts.append(center_of(b.parts[ic], node_num))
        if not pts:
            return
        targets[num] = pts
    num1, num2 = list(pins)
    best_pair = None
    for a in targets[num1]:
        for c in targets[num2]:
            dist = math.dist(a, c)
            if best_pair is None or dist < best_pair[0]:
                best_pair = (dist, a, c)
    if best_pair is None or best_pair[0] > 3.6:
        print(f"could not seat {ref}: pins are {best_pair[0] if best_pair else 0:.2f} mm apart")
        return
    t1, t2 = best_pair[1], best_pair[2]
    body = graphics_box(b.parts[ic], pcbnew.F_Fab)
    if body is None:
        return
    mid = ((t1[0] + t2[0]) / 2, (t1[1] + t2[1]) / 2)
    away = (mid[0] - (body[0] + body[2]) / 2, mid[1] - (body[1] + body[3]) / 2)
    axis = (t2[0] - t1[0], t2[1] - t1[1])
    length = math.hypot(axis[0], axis[1]) or 1.0
    perp = (-axis[1] / length, axis[0] / length)
    if perp[0] * away[0] + perp[1] * away[1] < 0:
        perp = (-perp[0], -perp[1])
    fp = b.parts[ref]
    saved = pose_of(fp)
    chosen = None
    for rot in (0, 90, 180, 270):
        place_rot(fp, 0, 0, rot, False)
        p1 = center_of(fp, num1)
        p2 = center_of(fp, num2)
        local = (p2[0] - p1[0], p2[1] - p1[1])
        if abs(local[0] * axis[1] - local[1] * axis[0]) > 0.5:
            continue
        if local[0] * axis[0] + local[1] * axis[1] <= 0:
            continue
        for lift in (2.15, 2.60, 3.10):
            ox = mid[0] - local[0] / 2 + perp[0] * lift - p1[0]
            oy = mid[1] - local[1] / 2 + perp[1] * lift - p1[1]
            place_rot(fp, ox, oy, rot, False)
            if not live_clear(b, fp, ref):
                continue
            chosen = (ox, oy, rot, lift)
            break
        if chosen:
            break
    if chosen is None:
        place_rot(fp, saved[0], saved[1], saved[2], saved[3])
        print(f"could not seat {ref}")
        return
    refresh_court(b, ref)
    print(f"seated {ref} at ({chosen[0]:.2f},{chosen[1]:.2f}) rot {chosen[2]} lift {chosen[3]:.2f}")


def seat_outward(b, ref, ic, nets):
    """Put the signal pad just outside an IC pad, with the other pad further out."""
    if ref not in b.parts or ic not in b.parts:
        return
    pins = pins_of(nets, ref)
    power = {"GND", "+5V", "+3V3"}
    signal = [(num, name) for num, name in pins.items() if name not in power]
    if len(signal) != 1:
        return
    num, name = signal[0]
    ic_num = None
    for net_name, nodes in nets:
        if net_name != name:
            continue
        for node_ref, node_num in nodes:
            if node_ref == ic:
                ic_num = node_num
    if ic_num is None:
        return
    target = center_of(b.parts[ic], ic_num)
    body = graphics_box(b.parts[ic], pcbnew.F_Fab)
    if body is None:
        return
    vx = target[0] - (body[0] + body[2]) / 2
    vy = target[1] - (body[1] + body[3]) / 2
    norm = math.hypot(vx, vy) or 1.0
    vx, vy = vx / norm, vy / norm
    fp = b.parts[ref]
    saved = pose_of(fp)
    chosen = None
    other_num = next(pin for pin in pins if pin != num)
    for rot in (0, 90, 180, 270):
        place_rot(fp, 0, 0, rot, False)
        p_sig = center_of(fp, num)
        p_other = center_of(fp, other_num)
        along = (p_other[0] - p_sig[0], p_other[1] - p_sig[1])
        if along[0] * vx + along[1] * vy <= 0.4:
            continue
        for lift in (2.30, 2.80, 3.40):
            ox = target[0] + vx * lift - p_sig[0]
            oy = target[1] + vy * lift - p_sig[1]
            place_rot(fp, ox, oy, rot, False)
            if not live_clear(b, fp, ref):
                continue
            chosen = (ox, oy, rot, lift)
            break
        if chosen:
            break
    if chosen is None:
        place_rot(fp, saved[0], saved[1], saved[2], saved[3])
        print(f"could not seat {ref}")
        return
    refresh_court(b, ref)
    print(f"seated {ref} at ({chosen[0]:.2f},{chosen[1]:.2f}) rot {chosen[2]} lift {chosen[3]:.2f}")


def add_keepout(board, box, name=None, pads=False, footprints=False):
    zone = pcbnew.ZONE(board)
    zone.SetIsRuleArea(True)
    if name:
        zone.SetZoneName(name)
    if pads and hasattr(zone, "SetDoNotAllowPads"):
        zone.SetDoNotAllowPads(True)
    if hasattr(zone, "SetDoNotAllowFootprints"):
        zone.SetDoNotAllowFootprints(footprints)
    if hasattr(zone, "SetDoNotAllowZoneFills"):
        zone.SetDoNotAllowZoneFills(True)
    if hasattr(zone, "SetDoNotAllowTracks"):
        zone.SetDoNotAllowTracks(True)
    if hasattr(zone, "SetDoNotAllowVias"):
        zone.SetDoNotAllowVias(True)
    layers = pcbnew.LSET()
    layers.AddLayer(pcbnew.F_Cu)
    layers.AddLayer(pcbnew.B_Cu)
    zone.SetLayerSet(layers)
    outline = zone.Outline()
    outline.NewOutline()
    x0, y0, x1, y1 = box
    for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)):
        outline.Append(int(mm(x)), int(mm(y)))
    board.Add(zone)
    return zone


def fab_line(board, x1, y1, x2, y2, layer, width=0.10):
    seg = pcbnew.PCB_SHAPE(board)
    seg.SetShape(pcbnew.SHAPE_T_SEGMENT)
    seg.SetStart(xy(x1, y1))
    seg.SetEnd(xy(x2, y2))
    seg.SetLayer(layer)
    seg.SetWidth(mm(width))
    board.Add(seg)


def mark_rails(b):
    """Rule areas, Fab and silk marks for the two slide-rail strips."""
    ox0, oy0, ox1, oy1 = b.outline
    for name, y0, y1 in (("RAIL_TOP", oy0 - 0.5, oy0 + RAIL_KEEP), ("RAIL_BOTTOM", oy1 - RAIL_KEEP, oy1 + 0.5)):
        add_keepout(b.board, (ox0 - 0.5, y0, ox1 + 0.5, y1), name=name, pads=True)
    for y_edge, sign in ((oy0, 1), (oy1, -1)):
        keep = y_edge + sign * RAIL_KEEP
        grip = y_edge + sign * RAIL_GRIP
        fab_line(b.board, ox0 + LEAD_CHAMFER, keep, ox1 - LEAD_CHAMFER, keep, pcbnew.F_Fab)
        fab_line(b.board, ox0 + LEAD_CHAMFER, grip, ox1 - LEAD_CHAMFER, grip, pcbnew.F_Fab, 0.05)
        label = pcbnew.PCB_TEXT(b.board)
        label.SetText(f"SLIDE RAIL: card guide ~{RAIL_GRIP:g} mm grip, {RAIL_KEEP:g} mm keep-out, no parts or copper")
        label.SetPosition(xy((ox0 + ox1) / 2, y_edge + sign * RAIL_KEEP / 2))
        label.SetLayer(pcbnew.F_Fab)
        label.SetTextSize(xy(0.8, 0.8))
        label.SetTextThickness(mm(0.10))
        b.board.Add(label)
        # Silk: a short tick at each end of the keep-out line, plus a word.
        for x in (ox0 + LEAD_CHAMFER + 0.5, ox1 - LEAD_CHAMFER - 6.5):
            fab_line(b.board, x, keep, x + 6.0, keep, pcbnew.F_SilkS, 0.15)
        word = pcbnew.PCB_TEXT(b.board)
        word.SetText("RAIL")
        word.SetPosition(xy(ox0 + LEAD_CHAMFER + 3.5, y_edge + sign * RAIL_KEEP / 2))
        word.SetLayer(pcbnew.F_SilkS)
        word.SetTextSize(xy(0.8, 0.8))
        word.SetTextThickness(mm(0.12))
        b.board.Add(word)


def check_rails(b):
    """Every courtyard (U4 on its body; its courtyard past that is antenna air)
    and every pad stays RAIL_KEEP clear of both long edges."""
    ox0, oy0, ox1, oy1 = b.outline
    bad = []
    for ref, fp in b.parts.items():
        layer = pcbnew.B_CrtYd if fp.IsFlipped() else pcbnew.F_CrtYd
        box = box_of_poly(fp.GetCourtyard(layer))
        if ref == "U4":
            box = graphics_box(fp, pcbnew.F_Fab)
        if box[1] < oy0 + RAIL_KEEP - 0.01 or box[3] > oy1 - RAIL_KEEP + 0.01:
            bad.append(f"{ref} {fmt(box)}")
        if box[0] < ox0 - 0.01 or box[2] > ox1 + 0.01:
            bad.append(f"{ref} overhangs a short edge {fmt(box)}")
    return bad


def main():
    global g_board, g_builder, SLOT, ANTENNA
    subprocess.check_call(
        [
            "kicad-cli",
            "sch",
            "export",
            "netlist",
            "-o",
            NET,
            SCH,
        ]
    )
    comps, nets = parse_netlist(NET)
    missing = [ref for ref, fp in comps.items() if ref[0] not in "#P" and not fp]
    if missing:
        raise SystemExit("no footprint: " + ", ".join(missing))

    b = BoardBuilder()
    g_board = b.board
    g_builder = b
    configure(b.board)

    # Mains on the left. HLK AC pins face those holes. Secondary is to the right
    # and along the bottom. The ESP antenna points off the top edge.
    # Positive KiCad rotation is clockwise with Y up. Rot 90 lays a DIP
    # out to +X and hangs the body below the anchor.
    b.add("H1", comps["H1"], 8, 28)
    b.add("H2", comps["H2"], 8, 37)
    b.add("F1", comps["F1"], 20, 26)
    b.add("RV1", comps["RV1"], 20, 40)
    b.add("PS1", comps["PS1"], 40, 30)
    # ESP32 antenna toward +Y. The body, not the keep-out courtyard, sets the fit.
    b.add("U4", comps["U4"], 90, 32, 180)
    b.add("J2", comps["J2"], 76, 24)
    b.add("U3", comps["U3"], 96, 16)
    b.add("C1", comps["C1"], 38, 10)
    b.add("C3", comps["C3"], 96, 8)
    b.add("C4", comps["C4"], 104, 10)
    b.add("U1", comps["U1"], 46, 16, 90)
    b.add("U2", comps["U2"], 70, 16, 90)
    b.add("U5", comps["U5"], 84, 16, 90)
    b.add("J3", comps["J3"], 112, 40, 90)

    # HV pad boxes exist only after assign, but passive placement needs them.
    # Assign the nets we can, then place passives, then assign again so the
    # new pads receive nets. assign() appends, so keep one pass after passives.
    b.assign(nets)
    pending = place_passives(b, comps, nets)
    if pending:
        print("unplaced passives:", ", ".join(pending))
    # R10 has to face U1 pins 7 and 8. A via through the stacked R9 shorts the tank node.
    seat_bridge(b, "R10", "U1", nets)
    # R1's enable pad has to sit outside U4 pin 3, or the track climbs through the 3.3 V pad.
    seat_outward(b, "R1", "U4", nets)
    # Pads added after the first assign still need nets.
    b.pad_boxes.clear()
    b.hv_boxes.clear()
    b.pe_boxes.clear()
    b.assign(nets)

    problems = b.conflicts()
    for ref, fp in b.parts.items():
        layer = pcbnew.B_CrtYd if fp.IsFlipped() else pcbnew.F_CrtYd
        print(f"{ref:4} {'B' if fp.IsFlipped() else 'F'} {fmt(box_of_poly(fp.GetCourtyard(layer)))}")
    if problems:
        print("PLACEMENT PROBLEMS")
        for item in problems:
            print(" ", item)
        if "--route-anyway" not in sys.argv:
            raise SystemExit(1)

    # Outline hugs the parts. The ESP courtyard includes the antenna keep-out;
    # the board edge is the module's antenna end so that keep-out is air.
    boxes = []
    for ref, fp in b.parts.items():
        layer = pcbnew.B_CrtYd if fp.IsFlipped() else pcbnew.F_CrtYd
        box = box_of_poly(fp.GetCourtyard(layer))
        if ref == "U4":
            box = next(item[4] for item in b.courts if item[0] == "U4")
        boxes.append(box)
    minx = min(box[0] for box in boxes) - 1.2
    # The long edges are slide rails pulled in close to the parts: each sits
    # RAIL_KEEP + RAIL_MARGIN beyond the outermost courtyard. At the bottom
    # that is the ESP32 module's antenna end (its body, not the keep-out
    # courtyard), so the antenna sits RAIL_KEEP + RAIL_MARGIN from the edge
    # over copper-free board (ANTENNA rule area + rail strip).
    # check_rails() enforces RAIL_KEEP.
    miny = min(box[1] for box in boxes) - RAIL_KEEP - RAIL_MARGIN
    maxx = max(box[2] for box in boxes) + 1.2
    maxy = max(box[3] for box in boxes) + RAIL_KEEP + RAIL_MARGIN
    # Shift so the outline starts at the origin.
    dx, dy = -minx, -miny
    if abs(dx) > 0.01 or abs(dy) > 0.01:
        for fp in b.parts.values():
            pos = fp.GetPosition()
            fp.SetPosition(pcbnew.VECTOR2I(pos.x + mm(dx), pos.y + mm(dy)))
            fp.Reference().SetPosition(fp.GetPosition())
        for item in list(b.board.GetDrawings()):
            pass
        b.pad_boxes.clear()
        b.hv_boxes.clear()
        b.pe_boxes.clear()
        b.assign(nets)
    b.outline = (0.0, 0.0, maxx + dx, maxy + dy)
    print(f"outline {b.outline[2]:.1f} x {b.outline[3]:.1f} mm")

    # Slot under the module, midway between the AC and DC pin columns.
    ps1 = b.parts["PS1"]
    p1 = ps1.FindPadByNumber("1").GetPosition()
    p4 = ps1.FindPadByNumber("4").GetPosition()
    slot_x = (to_mm(p1.x) + to_mm(p4.x)) / 2
    SLOT = (slot_x - 0.7, to_mm(p1.y) - 4, slot_x + 0.7, to_mm(p4.y) + 2)
    u4 = b.parts["U4"].GetPosition()
    # Antenna end is +Y of the rotated module. Keep copper off that end.
    ANTENNA = (to_mm(u4.x) - 10, to_mm(u4.y) + 10.5, to_mm(u4.x) + 10, b.outline[3])
    print(f"slot x {SLOT[0]:.1f}-{SLOT[2]:.1f} y {SLOT[1]:.1f}-{SLOT[3]:.1f}")

    ox0, oy0, ox1, oy1 = b.outline
    c = LEAD_CHAMFER
    edge(
        b.board,
        [
            (ox0 + c, oy0),
            (ox1 - c, oy0),
            (ox1, oy0 + c),
            (ox1, oy1 - c),
            (ox1 - c, oy1),
            (ox0 + c, oy1),
            (ox0, oy1 - c),
            (ox0, oy0 + c),
        ],
    )
    edge(b.board, [(SLOT[0], SLOT[1]), (SLOT[2], SLOT[1]), (SLOT[2], SLOT[3]), (SLOT[0], SLOT[3])])
    add_keepout(b.board, ANTENNA, name="ANTENNA")
    mark_rails(b)
    rail_bad = check_rails(b)
    if rail_bad:
        print("RAIL KEEP-OUT VIOLATIONS")
        for item in rail_bad:
            print(" ", item)
        if "--route-anyway" not in sys.argv:
            raise SystemExit(1)

    # Each label sits just above the hole it names (they used to sit one hole high,
    # so NEUTRAL was printed beside the live hole H1).
    # Two-wire mains lead: H1 live, H2 neutral. No earth.
    for ref, text in (("H1", "LIVE"), ("H2", "NEUTRAL")):
        hx, hy = center_of(b.parts[ref], 1)
        silk(b.board, text, hx - 1.7, hy - 2.6, left=True)
    hx, hy = center_of(b.parts["H2"], 1)
    silk(b.board, "MAINS", hx - 1.7, hy + 3.4, left=True)
    silk(b.board, "ANT", to_mm(u4.x), ANTENNA[1] + 1.2)

    tame_esp(b.parts["U4"])
    add_classes(b.board, list(b.net_by_name))
    print("routing")
    failed = route(b)
    if failed:
        print("unrouted:", ", ".join(failed))

    # Secondary ground pour. One orthogonal L, no slot hole. The old hole
    # crossed the inner corner and the filler collapsed into a triangle.
    # The bottom band stops 6 mm under the mains pads and short of the slot.
    # The right stem starts to the right of the slot, so the slot stays in the cut-out.
    hv_right = max(box[2] for box in b.hv_boxes)
    hv_bottom = min(box[1] for box in b.hv_boxes)
    # "bottom" is the low-Y (top, rail) edge: the pour stays out of the rail strip.
    left, bottom = 0.8 + LEAD_CHAMFER, RAIL_KEEP
    right = b.outline[2] - 0.6 - LEAD_CHAMFER
    bite_x = min(hv_right + HV_GAP, right - 8)
    bite_y = max(bottom + 2, hv_bottom - HV_GAP)
    band_top = min(bite_y, SLOT[1] - 1.0)
    right_x = min(max(bite_x, SLOT[2] + 1.0), right - 8)
    right_top = max(band_top + 2, ANTENNA[1] - 0.4)
    add_zone(
        b.board,
        b.net("GND"),
        [
            (left, bottom),
            (right, bottom),
            (right, right_top),
            (right_x, right_top),
            (right_x, band_top),
            (left, band_top),
        ],
    )
    gap = isolation_gap(b.board)
    print(
        f"isolation HV-LV {gap['hv_lv']:.2f} mm, PE-LV {gap['pe_lv']:.2f} mm, PE-HV {gap['pe_hv']:.2f} mm"
    )
    if gap["hv_lv"] < HV_GAP - 0.05 or gap["pe_lv"] < HV_GAP - 0.05 or gap["pe_hv"] < PE_HV_GAP - 0.05:
        failed = (failed if failed else []) + ["isolation"]
    tb = b.board.GetTitleBlock()
    tb.SetTitle("HF1209-SA ESP control board")
    tb.SetRevision("0.4")
    tb.SetDate("2026-11-10")
    tb.SetCompany("Humidifier")
    tb.SetComment(0, "PCBWay 2-layer 1.6 mm 1 oz. Primary to secondary 6 mm.")
    tb.SetComment(1, f"Slot mount: long edges are card-guide rails, {RAIL_KEEP:g} mm keep-out each side. No screw holes.")
    pcbnew.SaveBoard(PCB, b.board)
    write_dru(os.path.join(PRJ, "humidifier-esp.kicad_dru"))
    print("wrote", PCB)
    if failed or pending:
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
