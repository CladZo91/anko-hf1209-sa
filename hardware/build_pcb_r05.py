#!/usr/bin/env python3
"""Rev 0.5 2-layer PCB for the HF1209-SA ESP board (12 V input, no mains).

The 2026-11-11 power-integrity update uses a ceramic-stable TLV1117LV LDO,
adds 22 uF + 100 nF directly beside the ESP32 supply pin, and adds 5 V / 3.3 V
test access. TP2 also accepts an optional radial bulk capacitor at 2.54 mm pitch.

Run inside KiCad 10 (on the box: /workspace/kc chroot), after build_schematic_r05.py:

  cd hardware && python3 -u build_pcb_r05.py               # place, route, pour, save
  cd hardware && python3 -u build_pcb_r05.py --place-only  # quick placement check

Rev 0.4 (mains, HLK-PM01) is untouched in build_pcb.py / humidifier-esp/.

Fab target, cheap tier at JLCPCB or PCBWay:
  2 layers, 1.6 mm FR-4, 1 oz, HASL lead-free, green mask, white silk.
  Tracks at least 0.25 mm (power 0.6 mm), clearance at least 0.20 mm.
  Vias 0.80 mm pad / 0.40 mm drill. No hole under 0.30 mm.

Mounting: the board slides into card-guide slots in the enclosure. No screw holes.
  The two long edges are the rails. A RAIL_KEEP strip along each is free of
  courtyards, pads, tracks, vias and pour (rule areas RAIL_TOP / RAIL_BOTTOM).
  The outermost parts sit RAIL_KEEP + RAIL_MARGIN from each long edge. All four
  corners get a 1 mm 45 degree lead-in chamfer. J3 (harness) is at the left
  short edge and J1 (12 V in) at the right short edge.

Parts on both sides. THT parts (J1, J2, J3) and the ESP32 module (its GND pad
  has vias) keep the opposite side clear. Ground pours on both layers, stitched.
  The module antenna points at the top rail edge over a copper-free ANTENNA
  rule area (both layers) that reaches 3 mm past each side of the module.

Tracks: the grid router finds an orthogonal cell path; smooth_tracks() pulls each
  path into straight and 45 degree runs and chamfers 90 degree corners.
"""

import heapq
import math
import os
import re
import subprocess
import sys

import pcbnew

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PRJ = os.path.join(ROOT, "hardware", "humidifier-esp-r05")
SCH = os.path.join(PRJ, "humidifier-esp-r05.kicad_sch")
PCB = os.path.join(PRJ, "humidifier-esp-r05.kicad_pcb")
NET = "/tmp/humidifier-pcb-r05.net"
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

# Rev 0.5 has no mains. The HV/PE machinery from rev 0.4 stays in the code with empty sets.
HV_NETS = set()
PE_NETS = set()
POWER_WIDE = {"+5V", "+3V3", "/VIN", "/+12V_IN", "/+12V_F", "/SW"}
# Courtyard limits for the passive search, set in main() once the board height is known.
LIMITS = [0.0, 0.0, 200.0, 100.0]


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


META = {}  # ref -> value, LCSC number and symbol UUID from the netlist


def parse_netlist(path):
    text = open(path, encoding="utf-8").read()
    comps = {}
    for block in text.split("(comp")[1:]:
        ref = re.search(r'\(ref "([^"]+)"\)', block)
        fp = re.search(r'\(footprint "([^"]*)"', block)
        if not ref:
            continue
        comps[ref.group(1)] = fp.group(1) if fp else ""
        value = re.search(r'\(value "([^"]*)"\)', block)
        lcsc = re.search(r'\(name "LCSC"\) "([^"]*)"', block)
        stamp = re.search(r'\(tstamps "([0-9a-f-]{36})"\)', block)
        META[ref.group(1)] = {
            "value": value.group(1) if value else "",
            "lcsc": lcsc.group(1) if lcsc else "",
            "uuid": stamp.group(1) if stamp else "",
        }
    nets = []
    for block in text.split("(net\n")[1:]:
        name = re.search(r'\(name "([^"]*)"', block).group(1)  # KiCad keeps "{slash}" escapes in net names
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


# ESP32-WROOM-32 body (fab -9.05..9.05, -15.79..9.81) and pads (x +-9.5, y to 10.26), plus 0.25 mm.
U4_COURT_LOCAL = (-9.75, -16.04, 9.75, 10.51)


def fix_u4_courtyard(path):
    """Replace the module's library courtyard (antenna keep-out, 48 x 41 mm)
    with the body + pads + 0.25 mm in the saved board. The keep-out itself is
    the board-level ANTENNA rule area, on both layers."""
    text = open(path, encoding="utf-8").read()
    start = text.find('(footprint "RF_Module:ESP32-WROOM-32"')
    depth = 0
    for end in range(start, len(text)):
        if text[end] == "(":
            depth += 1
        elif text[end] == ")":
            depth -= 1
            if depth == 0:
                break
    block = text[start:end + 1]
    out = []
    i = 0
    removed = 0
    while True:
        j = min([k for k in (block.find("(fp_line", i), block.find("(fp_rect", i), block.find("(fp_poly", i)) if k >= 0] or [-1])
        if j < 0:
            out.append(block[i:])
            break
        d = 0
        for k in range(j, len(block)):
            if block[k] == "(":
                d += 1
            elif block[k] == ")":
                d -= 1
                if d == 0:
                    break
        item = block[j:k + 1]
        out.append(block[i:j])
        if '(layer "F.CrtYd")' in item:
            removed += 1
        else:
            out.append(item)
        i = k + 1
    x0, y0, x1, y1 = U4_COURT_LOCAL
    rect = (f'(fp_rect (start {x0} {y0}) (end {x1} {y1}) (stroke (width 0.05) (type solid)) '
            f'(fill no) (layer "F.CrtYd"))')
    new_block = "".join(out)
    new_block = new_block[:-1].rstrip() + "\n\t\t" + rect + "\n\t)"
    text = text[:start] + new_block + text[end + 1:]
    open(path, "w", encoding="utf-8").write(text)
    return removed


def trim_esp_courtyard(fp):
    """Rev 0.5: the library courtyard includes the antenna keep-out (48 x 41 mm).
    Replace it with the module body + pads + 0.25 mm. The keep-out itself is
    the board-level ANTENNA rule area, which also covers the bottom layer."""
    body = graphics_box(fp, pcbnew.F_Fab)
    pads = [pad_box(p) for p in fp.Pads()]
    x0 = min([body[0]] + [p[0] for p in pads]) - 0.25
    y0 = min([body[1]] + [p[1] for p in pads]) - 0.25
    x1 = max([body[2]] + [p[2] for p in pads]) + 0.25
    y1 = max([body[3]] + [p[3] for p in pads]) + 0.25
    for item in list(fp.GraphicalItems()):
        if item.GetLayer() == pcbnew.F_CrtYd:
            fp.Remove(item)
    rect = pcbnew.PCB_SHAPE(fp)
    rect.SetShape(pcbnew.SHAPE_T_RECT)
    rect.SetStart(xy(x0, y0))
    rect.SetEnd(xy(x1, y1))
    rect.SetLayer(pcbnew.F_CrtYd)
    rect.SetWidth(mm(0.05))
    fp.Add(rect)
    return (x0, y0, x1, y1)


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
        # Keep the board in step with the schematic (DRC parity check).
        lib, name = lib_id.split(":")
        fp.SetFPID(pcbnew.LIB_ID(lib, name))
        meta = META.get(ref, {})
        if meta.get("value"):
            fp.SetValue(meta["value"])
        if meta.get("lcsc"):
            fp.SetField("LCSC", meta["lcsc"])
            lcsc_field = fp.GetField("LCSC")
            if lcsc_field is not None:
                lcsc_field.SetVisible(False)
        if meta.get("uuid"):
            fp.SetPath(pcbnew.KIID_PATH("/" + meta["uuid"]))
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
    if court[0] < LIMITS[0] or court[1] < LIMITS[1] or court[2] > LIMITS[2] or court[3] > LIMITS[3]:
        return False
    if boxes_overlap(court, ANTENNA, 0.0):
        return False
    side = "B" if bottom else "F"
    for ref, s, other_court, both, box in b.courts:
        # Rev 0.5: courtyard against courtyard on the same side (or against a
        # THT part / the module on either side), so DRC sees no overlap.
        if (s == side or both) and boxes_overlap(court, other_court, 0.25):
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
(rule "Cheap tier track and space"
  (constraint track_width (min 0.20mm))
  (constraint clearance (min 0.20mm))
  (condition "A.Type == 'track' || A.Type == 'via' || A.Type == 'pad'"))
(rule "Via drill stays in the standard tier"
  (constraint hole_size (min 0.30mm))
  (constraint via_diameter (min 0.80mm))
  (condition "A.Type == 'via'"))
(rule "Slide rails: no parts"
  (constraint disallow footprint)
  (condition "A.intersectsArea('RAIL_TOP') || A.intersectsArea('RAIL_BOTTOM')"))
(rule "Antenna: no parts"
  (constraint disallow footprint)
  (condition "A.Reference != 'U4' && A.intersectsArea('ANTENNA')"))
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

    # Reserve a deliberate bridge from U16's fan-out via into the main B.Cu
    # plane before any signal/power nets are routed.  Seeding it here makes
    # the router keep +3V3 and +5V clear of the bridge instead of adding it
    # after the fact and risking a crossing.
    segs = [("GND", pcbnew.B_Cu, 18.93, 4.40, 18.93, 8.00, 0.35)]
    # Tuple layout: (net, layer, x1, y1, x2, y2, width).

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
    # Rip-up and retry: nets that failed go first on the next pass.
    # GND first: every SMD GND pad gets a short stub to its own via before any
    # signal is routed, so the two pours always reach it. The signals then
    # route around these reserved spots.
    pre_segs = list(segs)
    for pad in pads:
        if pad["net"] != "GND" or pad["tht"]:
            continue
        if not fanout_via(b, pad, pads, pre_segs, outline, clearance):
            print(f"  no GND fan-out room at {pad['ref']}.{pad['num']}")
    pre_vias = list(vias_obs)
    first = []
    best = None  # (failures, ordering) of the best pass so far
    for attempt in range(9):
        if attempt == 8:
            if best is None or not best[0]:
                break
            first = best[1]  # last go: replay the best ordering
        segs[:] = list(pre_segs)
        vias_obs[:] = list(pre_vias)
        laid_paths.clear()
        for via in LAID_VIAS:
            g_board.Remove(via)
        LAID_VIAS.clear()
        names = first + [n for _r, _c, n in order if n not in first]
        failed = []
        for name in names:
            if os.environ.get("R05_SKIP_SIGNALS"):
                break
            if not route_net(name, pads, segs, outline, width_of(name), clearance):
                failed.append(name)
        if not failed:
            break
        if best is None or len(failed) < len(best[0]):
            best = (list(failed), list(first))
        print(f"  pass {attempt + 1}: {len(failed)} nets failed, rerouting with them first")
        first = failed + [n for n in first if n not in failed]
    # The two pours, the U16 bridge and the stitching vias carry GND. Routing a
    # track to every ground pad produced the stair-step runs. Each SMD pad
    # already has a short straight fan-out via from the loop above.
    smooth_tracks(pads, segs, outline, clearance)
    print(f"  {stitch(b, pads, segs)} GND stitching vias")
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


def route_net(name, pads, segs, outline, width, clearance_fn, only=None, limit=900000, use_existing=True):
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
        # Copper this net already has from an earlier attempt usually counts as
        # connected. Ground is the exception: its independently-created fanout
        # stubs are not one tree until route_gnd explicitly joins their pads.
        if use_existing:
            for net, layer, x1, y1, x2, y2, _w in segs:
                if net == name:
                    goals |= seg_cells(g, layer, x1, y1, x2, y2)
        start_cells = pad_cells(g, target)
        path = astar(g, start_cells, goals, name in HV_NETS, limit)
        if path is None:
            print(f"  no route for {name}: {target['ref']}.{target['num']}")
            return False
        if os.environ.get("R05_DEBUG_GND") and name == "GND":
            print("   path", len(path), path[0], path[-1], g.mm(path[0][1], path[0][2]), g.mm(path[-1][1], path[-1][2]))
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
            if p["tht"]:
                # No new via crowding a plated hole of our own net (hole-to-hole rule).
                g.mark_box(g.via, p["box"], 0.75)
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
            # Our own vias: keep new ones a drill-spacing away.
            g.mark(g.via, vx, vy, 0.75)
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
        if SLOT:
            g.mark_box(arr, SLOT, 0.80)
        # Tracks keep their own half-width plus margin off the antenna area; vias their radius.
        g.mark_box(arr, ANTENNA, 0.45 if arr is g.via else extra_track + 0.10)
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
    gi0 = min(c[1] for c in goal_list)
    gi1 = max(c[1] for c in goal_list)
    gj0 = min(c[2] for c in goal_list)
    gj1 = max(c[2] for c in goal_list)

    def h(i, j):
        # Distance to the goals' bounding box: never more than the true distance.
        return max(gi0 - i, 0, i - gi1) + max(gj0 - j, 0, j - gj1)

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
                heapq.heappush(open_h, (nd + h(ni, nj), nd, nxt))
        if not hv and not g.via[j * g.nx + i] and not g.block[1 - layer][j * g.nx + i]:
            nxt = (1 - layer, i, j)
            nd = gcost + 8
            if nd < dist.get(nxt, 1e18):
                dist[nxt] = nd
                prev[nxt] = cur
                heapq.heappush(open_h, (nd + h(i, j), nd, nxt))
    return None


def emit_seg(name, layer, x1, y1, x2, y2, width, own_segs, segs):
    if abs(x1 - x2) < 0.01 and abs(y1 - y2) < 0.01:
        return
    pcb_layer = pcbnew.F_Cu if layer == 0 else pcbnew.B_Cu
    own_segs.append((name, pcb_layer, x1, y1, x2, y2, width))
    segs.append(own_segs[-1])


LAID_VIAS = []  # router vias on the board, so a rip-up pass can take them out again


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
        on_pth = any(n == name and tht and bx[0] <= px <= bx[2] and bx[1] <= py <= bx[3]
                     for n, bx, _r, _n, tht in g_builder.pad_boxes)
        if layer2 != layer and on_pth:
            # Changing layer inside a plated hole of the same net: the hole is the via.
            emit_seg(name, layer, sx, sy, px, py, width, own_segs, segs)
            layer = layer2
            sx, sy = px, py
            direction = None
            i, j = i2, j2
            px, py = x, y
            continue
        if layer2 != layer:
            emit_seg(name, layer, sx, sy, px, py, width, own_segs, segs)
            via = pcbnew.PCB_VIA(g_board)
            via.SetPosition(xy(px, py))
            via.SetWidth(mm(0.80))
            via.SetDrill(mm(0.40))
            via.SetViaType(pcbnew.VIATYPE_THROUGH)
            via.SetNet(g_builder.net(name))
            g_board.Add(via)
            LAID_VIAS.append(via)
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
SLOT = None  # rev 0.5: no isolation slot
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


def add_zone(board, net, points, holes=None, layer=None, fill=True):
    zone = pcbnew.ZONE(board)
    zone.SetLayer(pcbnew.B_Cu if layer is None else layer)
    zone.SetNet(net)
    # Solid GND contact keeps both copper layers and every stitching via in one
    # unambiguous connectivity graph. The earlier THT-only thermal setting left
    # a starved J2 spoke and could make the two pours appear disconnected.
    if hasattr(zone, "SetPadConnection"):
        zone.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL)
    if hasattr(zone, "SetMinThickness"):
        zone.SetMinThickness(mm(0.25))
    if hasattr(zone, "SetIslandRemovalMode"):
        zone.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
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
    if fill:
        filler = pcbnew.ZONE_FILLER(board)
        filler.Fill(board.Zones())
    return zone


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


def crt_box(fp):
    layer = pcbnew.B_CrtYd if fp.IsFlipped() else pcbnew.F_CrtYd
    return box_of_poly(fp.GetCourtyard(layer))


def put(b, comps, ref, rot=0, bottom=False, **anchor):
    """Add a part, then move it so its courtyard box lands on the anchor.

    anchor keys: x0/x1/xc and y0/y1/yc (courtyard left/right/centre, top/bottom/centre).
    """
    fp = b.add(ref, comps[ref], 0, 0, rot, bottom)
    box = crt_box(fp)
    dx = dy = 0.0
    if "x0" in anchor:
        dx = anchor["x0"] - box[0]
    elif "x1" in anchor:
        dx = anchor["x1"] - box[2]
    elif "xc" in anchor:
        dx = anchor["xc"] - (box[0] + box[2]) / 2
    if "y0" in anchor:
        dy = anchor["y0"] - box[1]
    elif "y1" in anchor:
        dy = anchor["y1"] - box[3]
    elif "yc" in anchor:
        dy = anchor["yc"] - (box[1] + box[3]) / 2
    pos = fp.GetPosition()
    fp.SetPosition(pcbnew.VECTOR2I(pos.x + mm(dx), pos.y + mm(dy)))
    fp.Reference().SetPosition(fp.GetPosition())
    refresh_court(b, ref)
    return fp


def route_gnd(b, pads, segs, outline, clearance):
    """GND as one tree on both layers. Pads it cannot reach get a fan-out via
    and rely on the two pours, which the stitching vias then tie together."""
    gnd = [p for p in pads if p["net"] == "GND"]
    # Start from the through-hole pads and the module's big pad: they reach both layers.
    gnd.sort(key=lambda p: (not p["tht"], p["ref"] != "U4"))
    connected = [gnd[0]]
    misses = []
    for target in gnd[1:]:
        if target["ref"] == "U4" and target["num"] == "39":
            # The thermal vias of pad 39 already join both pours.
            continue
        ok = False
        if os.environ.get("R05_DEBUG_GND"):
            print("  GND target", target["ref"], target["num"], target["box"], "from", gnd[0]["ref"], gnd[0]["num"], gnd[0]["box"])
        near = sorted(connected, key=lambda q: math.dist(q["c"], target["c"]))[:4]
        for dst in near:
            if route_net(
                "GND", pads, segs, outline, 0.35, clearance,
                only=[dst, target], limit=300000, use_existing=False,
            ):
                ok = True
                break
        if ok:
            connected.append(target)
        else:
            misses.append(target)
    return misses


def fanout_via(b, pad, pads, segs, outline, clearance):
    """Short stub from an SMD GND pad to a new via, so both pours see it.

    Only the eight compass directions. A 15 degree stub is a squiggle, and the
    pour does not need it.
    """
    g = build_grid("GND", pads, segs, outline, 0.35, clearance)
    layer = 0 if pad["side"] == "F" else 1
    cx, cy = pad["c"]
    dirs = ((1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1))
    best = None
    for steps in range(3, 32):
        for dxs, dys in dirs:
            x = cx + dxs * steps * STEP
            y = cy + dys * steps * STEP
            i, j = g.cell(x, y)
            if not g.inside(i, j) or g.via[j * g.nx + i] or g.block[0][j * g.nx + i] or g.block[1][j * g.nx + i]:
                continue
            # The stub must stay on free cells of the pad's layer.
            clear = True
            for s_ in range(steps + 1):
                t = s_ / steps
                px, py = cx + (x - cx) * t, cy + (y - cy) * t
                ii, jj = g.cell(px, py)
                inside_pad = pad["box"][0] <= px <= pad["box"][2] and pad["box"][1] <= py <= pad["box"][3]
                if not inside_pad and (not g.inside(ii, jj) or g.block[layer][jj * g.nx + ii]):
                    clear = False
                    break
            if clear:
                best = (x, y)
                break
        if best:
            break
    if best is None:
        return False
    x, y = best
    pcb_layer = pcbnew.F_Cu if layer == 0 else pcbnew.B_Cu
    segs.append(("GND", pcb_layer, cx, cy, x, y, 0.35))
    via = pcbnew.PCB_VIA(g_board)
    via.SetPosition(xy(x, y))
    via.SetWidth(mm(0.80))
    via.SetDrill(mm(0.40))
    via.SetViaType(pcbnew.VIATYPE_THROUGH)
    via.SetNet(g_builder.net("GND"))
    g_board.Add(via)
    vias_obs.append(("GND", x, y))
    return True


def stitch(b, pads, segs, pitch=3.0):
    """GND vias on a grid wherever both layers are free of foreign copper.
    They tie the top and bottom pours together."""
    outline = b.outline
    g = build_grid("GND", pads, segs, outline, 0.35, lambda a, c: 0.0 if a == c else LV_GAP + 0.15)
    count = 0
    x0, y0, x1, y1 = outline
    y = y0 + RAIL_KEEP + 1.0
    while y < y1 - RAIL_KEEP - 0.9:
        x = x0 + LEAD_CHAMFER + 1.2
        while x < x1 - LEAD_CHAMFER - 1.1:
            i, j = g.cell(x, y)
            r = int(math.ceil(0.6 / STEP))
            free = True
            for dj in range(-r, r + 1):
                for di in range(-r, r + 1):
                    ii, jj = i + di, j + dj
                    if not g.inside(ii, jj):
                        free = False
                        break
                    k = jj * g.nx + ii
                    if g.via[k] or g.block[0][k] or g.block[1][k]:
                        free = False
                        break
                if not free:
                    break
            inside_court = any(
                boxes_overlap((x - 0.4, y - 0.4, x + 0.4, y + 0.4), item[2], 0.0) for item in b.courts
            )
            if free and not inside_court:
                via = pcbnew.PCB_VIA(g_board)
                via.SetPosition(xy(x, y))
                via.SetWidth(mm(0.80))
                via.SetDrill(mm(0.40))
                via.SetViaType(pcbnew.VIATYPE_THROUGH)
                via.SetNet(g_builder.net("GND"))
                g_board.Add(via)
                vias_obs.append(("GND", x, y))
                g.mark(g.via, x, y, 1.2)
                count += 1
            x += pitch
        y += pitch
    return count


def main():
    global g_board, g_builder, SLOT, ANTENNA
    if "--silk-only" in sys.argv:
        board = pcbnew.LoadBoard(PCB)
        if strip_generated_silk(board):
            # Remove() corrupts the in-process drawing list, so save and
            # continue in a fresh interpreter before adding the new silk.
            pcbnew.SaveBoard(PCB, board)
            os.execv(sys.executable, [sys.executable, os.path.abspath(__file__), "--silk-only"])
        place_designators(board)
        pcbnew.SaveBoard(PCB, board)
        print("silkscreen updated")
        return 0
    place_only = "--place-only" in sys.argv
    subprocess.check_call(["kicad-cli", "sch", "export", "netlist", "-o", NET, SCH])
    comps, nets = parse_netlist(NET)
    missing = [ref for ref, fp in comps.items() if ref[0] not in "#P" and not fp]
    if missing:
        raise SystemExit("no footprint: " + ", ".join(missing))

    b = BoardBuilder()
    g_board = b.board
    g_builder = b
    configure(b.board)

    top_edge = RAIL_KEEP + RAIL_MARGIN  # the antenna end of the module
    # --- ESP32 module, antenna at the top rail edge (rot 0: antenna is -Y). ---
    UX = 44.6
    u4 = b.add("U4", comps["U4"], UX, 0, 0)
    fab = graphics_box(u4, pcbnew.F_Fab)
    u4.SetPosition(xy(UX, top_edge - fab[1]))
    u4.Reference().SetPosition(u4.GetPosition())
    # Removing footprint graphics through SWIG corrupts the bindings, so the
    # trimmed courtyard is written into the saved file (fix_u4_courtyard) and
    # used here for placement.
    upos0 = u4.GetPosition()
    ub = tuple(v + d for v, d in zip(U4_COURT_LOCAL, (to_mm(upos0.x), to_mm(upos0.y)) * 2))
    b.courts = [c for c in b.courts if c[0] != "U4"]
    b.courts.append(("U4", "F", ub, True, ub))
    H = ub[3] + RAIL_KEEP + RAIL_MARGIN
    LIMITS[:] = [0.6, RAIL_KEEP + 0.05, 200.0, H - RAIL_KEEP - 0.05]
    lo, hi = LIMITS[1], LIMITS[3]
    mid = (lo + hi) / 2
    upos = u4.GetPosition()
    ux, uy = to_mm(upos.x), to_mm(upos.y)
    # Copper-free antenna area: from the top edge down to just above pad 1,
    # 3 mm wider than the module on each side.
    ANTENNA = (ux - 9.05 - 3.0, -0.5, ux + 9.05 + 3.0, uy - 9.0)

    # --- J3 harness at the left short edge, pins along Y, pin 1 at the bottom. ---
    j3 = put(b, comps, "J3", rot=90, x0=0.8, yc=mid)
    if center_of(j3, 1)[1] < center_of(j3, 8)[1]:
        b.board.Remove(j3)
        b.courts = [c for c in b.courts if c[0] != "J3"]
        del b.parts["J3"]
        j3 = put(b, comps, "J3", rot=270, x0=0.8, yc=mid)
    jb = crt_box(j3)

    # --- Seven SMD optos in two rows, pads rows along Y. ---
    col0 = jb[2] + 0.35
    # Up to 6.9 mm (two tracks between neighbours), but the top row must stay
    # clear of the antenna area.
    opto_w = 5.66
    pitch = min(6.9, (ANTENNA[0] - 0.3 - col0 - opto_w) / 3)
    print(f"opto pitch {pitch:.2f} mm")
    top_row = ["U17", "U16", "U11", "U12"]
    bot_row = ["U15", "U13", "U14"]
    for k, ref in enumerate(top_row):
        put(b, comps, ref, rot=90, x0=col0 + k * pitch, y0=lo + 0.05)
    for k, ref in enumerate(bot_row):
        put(b, comps, ref, rot=270, x0=col0 + k * pitch, y1=hi - 0.05)

    # 3.3 V/GND through-hole pair in the clear channel between the two opto
    # rows and the module. Besides probing, this accepts a radial 47-220 uF
    # capacitor during prototype tuning (pin 1 is +3.3 V, pin 2 is GND).
    opto_right = max(crt_box(b.parts[r])[2] for r in top_row + bot_row)
    top_row_bottom = max(crt_box(b.parts[r])[3] for r in top_row)
    bot_row_top = min(crt_box(b.parts[r])[1] for r in bot_row)
    tp2 = put(
        b, comps, "TP2", rot=90,
        xc=(opto_right + ub[0]) / 2,
        yc=(top_row_bottom + bot_row_top) / 2,
    )
    tp2b = crt_box(tp2)

    # Local ESP reservoir and HF bypass. They are on the back, immediately to
    # the left of U4 pin 2; the top-side opto body does not lengthen this loop.
    c14 = put(b, comps, "C14", rot=180, bottom=True, x1=ub[0] - 0.25, y1=tp2b[1] - 0.30)
    c14b = crt_box(c14)
    put(b, comps, "C13", rot=180, bottom=True, x1=c14b[0] - 0.25, yc=(c14b[1] + c14b[3]) / 2)

    # --- Programming header right of the module, under the antenna band. ---
    put(b, comps, "J2", rot=0, x0=ub[2] + 0.4, y1=hi - 0.05)
    j2b = crt_box(b.parts["J2"])

    # --- Power: 12 V in at the right edge, buck, LDO. ---
    p0 = max(j2b[2], ANTENNA[2]) + 0.4
    put(b, comps, "U3", rot=0, x0=p0, y0=lo + 0.05)                       # TLV1117LV, top left of the power block
    u3b = crt_box(b.parts["U3"])
    # Keep both sides of the LDO locally decoupled. The output pair is directly
    # under U3; the input pair runs down from pin 3. All four are on the back,
    # so the regulator's top-side thermal copper remains available.
    u3_out = center_of(b.parts["U3"], 2)
    c4 = put(b, comps, "C4", rot=0, bottom=True, xc=u3_out[0] - 0.95, yc=u3_out[1])
    c4b = crt_box(c4)
    put(b, comps, "C5", rot=0, bottom=True, x0=c4b[2] + 0.25, yc=u3_out[1])
    u3_in = center_of(b.parts["U3"], 3)
    c2 = put(b, comps, "C2", rot=0, bottom=True, xc=u3_in[0] - 0.95, y0=u3b[3] + 0.30)
    c2b = crt_box(c2)
    put(b, comps, "C3", rot=0, bottom=True, xc=u3_in[0] - 0.95, y0=c2b[3] + 0.25)
    # Small accessible 5 V probe pad between the LDO and buck rows.
    put(b, comps, "TP1", rot=0, x0=u3b[0] - 0.70, y0=u3b[3] + 0.35)
    put(b, comps, "C1", rot=0, x0=p0, y1=hi - 0.05)                       # 47 uF bulk on VIN
    c1b = crt_box(b.parts["C1"])
    put(b, comps, "U6", rot=0, x0=p0 + 0.2, yc=(u3b[3] + c1b[1]) / 2)
    u6b = crt_box(b.parts["U6"])
    put(b, comps, "L1", rot=0, x0=u6b[2] + 0.3, yc=(u6b[1] + u6b[3]) / 2)
    l1b = crt_box(b.parts["L1"])
    put(b, comps, "C8", rot=90, x0=l1b[2] + 0.2, yc=(l1b[1] + l1b[3]) / 2)
    c8b = crt_box(b.parts["C8"])
    put(b, comps, "C9", rot=90, x0=c8b[2] + 0.1, yc=(l1b[1] + l1b[3]) / 2)
    put(b, comps, "C6", rot=90, x0=c1b[2] + 0.3, y1=hi - 0.05)            # 10 uF ceramic on VIN
    c6b = crt_box(b.parts["C6"])
    right_power = max(crt_box(b.parts[r])[2] for r in ("C9", "C6", "U3"))
    j1 = put(b, comps, "J1", rot=90, x0=right_power + 0.4, yc=mid)
    if center_of(j1, 1)[1] > center_of(j1, 2)[1]:
        b.board.Remove(j1)
        b.courts = [c for c in b.courts if c[0] != "J1"]
        del b.parts["J1"]
        j1 = put(b, comps, "J1", rot=270, x0=right_power + 0.4, yc=mid)
    j1b = crt_box(j1)
    # Input protection on the back, between J1 and the buck: F1, D1 (reverse
    # polarity) and D2 (TVS).
    put(b, comps, "D1", rot=90, bottom=True, x1=j1b[0] - 0.3, y1=hi - 0.05)
    d1b = crt_box(b.parts["D1"])
    put(b, comps, "F1", rot=90, bottom=True, x1=j1b[0] - 0.3, y1=d1b[1] - 0.3)
    put(b, comps, "D2", rot=0, bottom=True, x1=d1b[0] - 0.3, y1=hi - 0.05)

    b.assign(nets)
    pending = place_passives(b, comps, nets)
    if pending:
        print("unplaced passives:", ", ".join(pending))
    b.pad_boxes.clear()
    b.hv_boxes.clear()
    b.pe_boxes.clear()
    b.assign(nets)

    problems = b.conflicts()
    for ref, fp in sorted(b.parts.items()):
        print(f"{ref:4} {'B' if fp.IsFlipped() else 'F'} {fmt(crt_box(fp))}")
    if problems:
        print("PLACEMENT PROBLEMS")
        for item in problems:
            print(" ", item)
        if "--route-anyway" not in sys.argv and not place_only:
            raise SystemExit(1)

    boxes = [crt_box(fp) for fp in b.parts.values()]
    W = max(box[2] for box in boxes) + 0.8
    b.outline = (0.0, 0.0, W, H)
    print(f"outline {W:.1f} x {H:.1f} mm")
    ox0, oy0, ox1, oy1 = b.outline
    c = LEAD_CHAMFER
    edge(b.board, [(ox0 + c, oy0), (ox1 - c, oy0), (ox1, oy0 + c), (ox1, oy1 - c),
                   (ox1 - c, oy1), (ox0 + c, oy1), (ox0, oy1 - c), (ox0, oy0 + c)])
    add_keepout(b.board, ANTENNA, name="ANTENNA")
    mark_rails(b)
    rail_bad = check_rails(b)
    if rail_bad:
        print("RAIL KEEP-OUT VIOLATIONS")
        for item in rail_bad:
            print(" ", item)
        if "--route-anyway" not in sys.argv and not place_only:
            raise SystemExit(1)

    # Silk: polarity at J1, harness legend, antenna, revision.
    jx = crt_box(b.parts["J1"])
    jcx = (jx[0] + jx[2]) / 2
    pin1_top = center_of(b.parts["J1"], 1)[1] < center_of(b.parts["J1"], 2)[1]
    upper, lower = (("+12V", "PIN 1"), ("0V", "PIN 2")) if pin1_top else (("0V", "PIN 2"), ("+12V", "PIN 1"))
    silk_small(b.board, "12V IN", jcx, lo + 1.0)
    silk_small(b.board, upper[0], jcx, jx[1] - 2.3, size=1.0)
    silk_small(b.board, upper[1], jcx, jx[1] - 1.0, size=1.0)
    silk_small(b.board, lower[0], jcx, jx[3] + 1.0, size=1.0)
    silk_small(b.board, lower[1], jcx, jx[3] + 2.3, size=1.0)
    silk_small(b.board, "HARNESS", (jb[0] + jb[2]) / 2, jb[1] - 0.8)
    silk_small(b.board, "ANT", ux, (ANTENNA[1] + ANTENNA[3]) / 2 + 1.5)
    # Harness legend and J1 polarity on the back, under the module where there are no parts.
    # Four short lines stay on the module's back, clear of the pads beside it.
    # The previous two long lines ran onto C14, C3 and TP2 and were clipped.
    for i, line in enumerate(("1 GND    2 TANK", "3 EN IN  4 EN OUT", "5 PWM IN 6 PWM OUT", "7 LT IN  8 LT OUT")):
        silk_small(b.board, line, ux, uy - 7.3 + i * 1.15, layer=pcbnew.B_SilkS)
    silk_small(b.board, "J1: PIN 1 +12V / PIN 2 0V", ux, uy + 4.0, layer=pcbnew.B_SilkS)
    silk_small(b.board, "VERIFY POLARITY WITH METER", ux, uy + 5.2, layer=pcbnew.B_SilkS)
    silk_small(b.board, "HF1209 ESP rev 0.5  2026-11", ux, uy + 7.6, layer=pcbnew.B_SilkS)
    silk_small(b.board, "TP2: +3V3  GND / BULK", ux - 10.8, uy + 1.5, layer=pcbnew.B_SilkS, right=True, size=0.8)
    place_designators(b.board)

    tb = b.board.GetTitleBlock()
    tb.SetTitle("HF1209-SA ESP control board")
    tb.SetRevision("0.5")
    tb.SetDate("2026-11-11")
    tb.SetCompany("Humidifier")
    tb.SetComment(0, "2-layer 1.6 mm 1 oz HASL. 12 V input from the humidifier PSU, no mains.")
    tb.SetComment(1, f"Slot mount: long edges are card-guide rails, {RAIL_KEEP:g} mm keep-out each side. No screw holes.")
    tb.SetComment(3, "TLV1117LV 3.3 V LDO; local 22 uF + 100 nF at ESP32; TP2 accepts optional radial bulk capacitor.")
    add_classes(b.board, list(b.net_by_name))
    write_dru(os.path.join(PRJ, "humidifier-esp-r05.kicad_dru"))
    if place_only:
        place_pcb = PCB.replace(".kicad_pcb", "-place.kicad_pcb")
        pcbnew.SaveBoard(place_pcb, b.board)
        fix_u4_courtyard(place_pcb)
        print("placement only, saved")
        return 0

    tame_esp(b.parts["U4"])
    print("routing")
    failed = route(b)
    if failed:
        print("unrouted:", ", ".join(failed))

    # Pours on both layers, inside the rails and short-edge margins.
    left, right = 0.6 + LEAD_CHAMFER, W - 0.6 - LEAD_CHAMFER
    top, bottom = RAIL_KEEP, H - RAIL_KEEP
    poly = [(left, top), (right, top), (right, bottom), (left, bottom)]
    add_zone(b.board, b.net("GND"), poly, layer=pcbnew.F_Cu, fill=False)
    add_zone(b.board, b.net("GND"), poly, layer=pcbnew.B_Cu, fill=True)
    tb.SetComment(2, "GND pours on both layers, stitched with vias.")
    pcbnew.SaveBoard(PCB, b.board)
    print("U4 courtyard lines replaced:", fix_u4_courtyard(PCB))
    print("wrote", PCB)
    if failed or pending:
        return 2
    return 0


# Opto jobs. Not printed: at 0.8 mm only some of the seven fit, and a partial
# set is worse than the reference alone. Kept so a re-run can strip old tags.
OPTO_ROLE = {
    "U11": "PWM-O",
    "U12": "PWM-I",
    "U13": "EN-I",
    "U14": "TANK",
    "U15": "EN-O",
    "U16": "LT-I",
    "U17": "LT-O",
}
# Values worth reading while soldering the power parts. The small passives
# stay reference-only: there is no room for a second token on an 0805.
VALUE_TAG = {
    "C1": "47u",
    # L1 "4u7" and F1 "0.5A" have no spot that stays off the mask openings.
    "D1": "SS34",
    "D2": "18V",
}
# Old per-pin J2 words. They do not fit beside the header; strip deletes any
# copy a previous run left behind. The live note is one back-side line.
J2_NAMES = ("J2", "GND", "EN", "TX", "RX", "IO0")


def _item_box(item):
    bb = item.GetBoundingBox()
    return (to_mm(bb.GetLeft()), to_mm(bb.GetTop()), to_mm(bb.GetRight()), to_mm(bb.GetBottom()))


def _union(boxes):
    return (
        min(b[0] for b in boxes), min(b[1] for b in boxes),
        max(b[2] for b in boxes), max(b[3] for b in boxes),
    )


def _expand(box, gap):
    return (box[0] - gap, box[1] - gap, box[2] + gap, box[3] + gap)


def _drawing_text(item):
    if item.GetClass() != "PCB_TEXT":
        return None
    return item.GetText()


def strip_generated_silk(board):
    """Drop silk this placer owns, so a second run does not stack copies.

    Returns how many items were removed. The caller reloads the board after a
    non-zero result; Remove() leaves the drawing container unusable here.
    """
    owned = set(OPTO_ROLE.values()) | set(VALUE_TAG.values()) | set(J2_NAMES) | {
        "TP1 5V", "5V", "3V3", "0.5A", "4u7",
        "J2 top to bottom: GND EN TX RX IO0",
        "J2 top: GND EN TX RX IO0",
    }
    owned.update((
        "J3: 1 GND 2 TANK 3 EN IN 4 EN OUT",
        "5 PWM IN 6 PWM OUT 7 LT IN 8 LT OUT",
        "1 GND    2 TANK",
        "3 EN IN  4 EN OUT",
        "5 PWM IN 6 PWM OUT",
        "7 LT IN  8 LT OUT",
    ))
    removed = 0
    for item in list(board.GetDrawings()):
        if _drawing_text(item) in owned:
            board.Remove(item)
            removed += 1
    return removed


def place_designators(board):
    """Move every reference off the pads and onto printable silkscreen.

    The references used to sit on the footprint origin, which is on a pad, so
    the fab clipped them. Each one is now the closest horizontal or vertical
    spot that clears pads, the rails, the antenna and the other silk.
    """
    new_legend = ("1 GND    2 TANK", "3 EN IN  4 EN OUT", "5 PWM IN 6 PWM OUT", "7 LT IN  8 LT OUT")
    have = {_drawing_text(item) for item in board.GetDrawings()}
    if new_legend[0] not in have:
        u4 = next(fp for fp in board.GetFootprints() if fp.GetReference() == "U4")
        ux, uy = to_mm(u4.GetPosition().x), to_mm(u4.GetPosition().y)
        for i, line in enumerate(new_legend):
            silk_small(board, line, ux, uy - 7.3 + i * 1.15, layer=pcbnew.B_SilkS)

    edge = board.GetBoardEdgesBoundingBox()
    outline = (to_mm(edge.GetLeft()), to_mm(edge.GetTop()), to_mm(edge.GetRight()), to_mm(edge.GetBottom()))
    height = outline[3] - outline[1]
    antenna = None
    for zone in board.Zones():
        if zone.GetZoneName() == "ANTENNA":
            antenna = _item_box(zone)
            break

    def pad_blocks(pad, on_back):
        if pad.GetDrillSize().x > 0:
            return True
        return pad.IsOnLayer(pcbnew.B_Cu if on_back else pcbnew.F_Cu)

    pads = []
    for fp in board.GetFootprints():
        for pad in fp.Pads():
            pads.append((pad, _expand(_item_box(pad), 0.16)))

    # (on_back, box). Opposite sides may share the same spot: the fab prints
    # each side on its own film, and KiCad only flags silk overlap per layer.
    texts = []
    silk_shapes = []
    for item in board.GetDrawings():
        if item.GetClass() == "PCB_TEXT" and "Silk" in board.GetLayerName(item.GetLayer()):
            texts.append((item.GetLayer() == pcbnew.B_SilkS, _expand(_item_box(item), 0.10)))
    for fp in board.GetFootprints():
        for graphic in fp.GraphicalItems():
            if graphic.GetClass() != "PCB_SHAPE":
                continue
            if graphic.GetLayer() not in (pcbnew.F_SilkS, pcbnew.B_SilkS):
                continue
            silk_shapes.append((graphic.GetLayer() == pcbnew.B_SilkS, _expand(_item_box(graphic), 0.08)))

    def blocked(box, on_back, extra=(), margin=0.0):
        if margin:
            box = _expand(box, margin)
        if box[0] < outline[0] + 0.35 or box[2] > outline[2] - 0.35:
            return True
        if box[1] < outline[1] + RAIL_KEEP + 0.12 or box[3] > outline[1] + height - RAIL_KEEP - 0.12:
            return True
        if antenna is not None and boxes_overlap(box, antenna, 0.15):
            return True
        for pad, pbox in pads:
            if pad_blocks(pad, on_back) and boxes_overlap(box, pbox, 0.0):
                return True
        for back, tbox in texts:
            if back == on_back and boxes_overlap(box, tbox, 0.0):
                return True
        for back, sbox in silk_shapes:
            if back == on_back and boxes_overlap(box, sbox, 0.0):
                return True
        for ob in extra:
            if boxes_overlap(box, ob, 0.10):
                return True
        return False

    def body_of(fp):
        layer = pcbnew.B_Fab if fp.IsFlipped() else pcbnew.F_Fab
        boxes = [
            _item_box(g) for g in fp.GraphicalItems()
            if g.GetLayer() == layer and g.GetClass() == "PCB_SHAPE"
        ]
        return _union(boxes) if boxes else None

    def try_text(item, x, y, angle, size, thick, on_back, extra=(), margin=0.0):
        item.SetTextSize(xy(size, size))
        item.SetTextThickness(mm(thick))
        item.SetTextAngleDegrees(angle)
        item.SetHorizJustify(pcbnew.GR_TEXT_H_ALIGN_CENTER)
        item.SetVertJustify(pcbnew.GR_TEXT_V_ALIGN_CENTER)
        item.SetPosition(xy(x, y))
        box = _item_box(item)
        if blocked(box, on_back, extra, margin):
            return None
        return box

    skipped = []
    placed = []
    parts = sorted(board.GetFootprints(), key=lambda fp: fp.GetReference())
    # Small parts have the least room, so they choose first.
    parts.sort(key=lambda fp: (fp.GetBoundingBox().GetWidth() * fp.GetBoundingBox().GetHeight(), fp.GetReference()))
    for fp in parts:
        ref = fp.Reference()
        on_back = fp.IsFlipped()
        base = 180.0 if on_back else 0.0
        anchor = fp.GetPosition()
        ax, ay = to_mm(anchor.x), to_mm(anchor.y)
        body = body_of(fp)
        best = None
        # The module can has no free silk beside it inside the normal search.
        manual = ((34.2, 12.0), (34.2, 14.8)) if fp.GetReference() == "U4" else ()
        for mx, my in manual:
            box = try_text(ref, mx, my, base, 0.80, 0.15, on_back)
            if box is not None:
                best = (0, mx, my, base, 0.80, 0.15, box)
                break
        for size, thick in ((0.80, 0.15),):
            if best is not None:
                break
            for radius in (1.2, 1.8, 2.5, 3.4, 4.6, 6.0, 8.0):
                for step in range(12):
                    ang = math.radians(step * 30 + (0 if size == 0.80 else 15))
                    for extra_rot in (0, 90):
                        box = try_text(
                            ref, ax + radius * math.cos(ang), ay + radius * math.sin(ang),
                            base + extra_rot, size, thick, on_back,
                        )
                        if box is None:
                            continue
                        cx = (box[0] + box[2]) / 2
                        cy = (box[1] + box[3]) / 2
                        score = math.hypot(cx - ax, cy - ay)
                        score += 0.0 if size >= 0.80 else 0.9
                        score += 0.3 if extra_rot else 0.0
                        if body and body[0] <= cx <= body[2] and body[1] <= cy <= body[3]:
                            score += 8.0  # hidden once the part is soldered
                        if best is None or score < best[0]:
                            best = (score, cx, cy, base + extra_rot, size, thick, box)
            if best is not None:
                break
        if best is None:
            skipped.append(fp.GetReference())
            continue
        _score, cx, cy, angle, size, thick, box = best
        try_text(ref, cx, cy, angle, size, thick, on_back)
        texts.append((on_back, _expand(box, 0.12)))
        ref.SetVisible(True)
        placed.append((fp.GetReference(), f"{size:.2f}"))

    def add_tag(fp, word, size=0.80):
        on_back = fp.IsFlipped()
        ref = fp.Reference()
        rbox = _item_box(ref)
        rcx, rcy = (rbox[0] + rbox[2]) / 2, (rbox[1] + rbox[3]) / 2
        base = 180.0 if on_back else 0.0
        label = pcbnew.PCB_TEXT(board)
        label.SetText(word)
        label.SetLayer(pcbnew.B_SilkS if on_back else pcbnew.F_SilkS)
        if on_back:
            label.SetMirrored(True)
        best = None
        for radius in (1.1, 1.6, 2.2, 3.0):
            for step in range(8):
                ang = math.radians(step * 45)
                box = try_text(
                    label, rcx + radius * math.cos(ang), rcy + radius * math.sin(ang),
                    base, size, 0.15, on_back, margin=0.20,
                )
                if box is None:
                    continue
                dist = math.hypot((box[0] + box[2]) / 2 - rcx, (box[1] + box[3]) / 2 - rcy)
                if best is None or dist < best[0]:
                    best = (dist, box)
        if best is None:
            return False
        board.Add(label)
        texts.append((on_back, _expand(best[1], 0.12)))
        return True

    # The seven optos are the same part. A role tag is only useful if every
    # channel can be labelled, and the gaps are too small for all seven.
    values = []
    for fp in board.GetFootprints():
        name = fp.GetReference()
        if name in VALUE_TAG and add_tag(fp, VALUE_TAG[name]):
            values.append(f"{name} {VALUE_TAG[name]}")
    # Pin 1 of J2 is the top pin. The names do not fit beside the header,
    # so they sit on the back between the module's ground pad and the J1 note.
    j2_note = "J2 top: GND EN TX RX IO0"
    j2_label = pcbnew.PCB_TEXT(board)
    j2_label.SetText(j2_note)
    j2_label.SetLayer(pcbnew.B_SilkS)
    j2_label.SetMirrored(True)
    j2_box = try_text(j2_label, 44.6, 21.5, 180, 0.80, 0.15, True)
    if j2_box is not None:
        board.Add(j2_label)
        print(f"  J2 pin order at ({(j2_box[0] + j2_box[2]) / 2:.1f}, {(j2_box[1] + j2_box[3]) / 2:.1f})")
    else:
        print("  J2 pin order did not fit")

    print(f"  references placed: {len(placed)}")
    if skipped:
        print("  no clear silk for:", ", ".join(skipped))
    print("  value tags:", ", ".join(values) if values else "none")


def silk_small(board, text, x, y, layer=pcbnew.F_SilkS, left=False, right=False, size=0.8):
    item = pcbnew.PCB_TEXT(board)
    item.SetText(text)
    item.SetPosition(xy(x, y))
    item.SetLayer(layer)
    item.SetTextSize(xy(size, size))
    item.SetTextThickness(mm(0.12))
    if left:
        item.SetHorizJustify(pcbnew.GR_TEXT_H_ALIGN_LEFT)
    if right:
        item.SetHorizJustify(pcbnew.GR_TEXT_H_ALIGN_RIGHT)
    if layer == pcbnew.B_SilkS:
        item.SetMirrored(True)
        # Mirrored text reads correctly from the back, so the justification flips too.
        if left:
            item.SetHorizJustify(pcbnew.GR_TEXT_H_ALIGN_RIGHT)
        elif right:
            item.SetHorizJustify(pcbnew.GR_TEXT_H_ALIGN_LEFT)
    board.Add(item)


if __name__ == "__main__":
    sys.exit(main())
