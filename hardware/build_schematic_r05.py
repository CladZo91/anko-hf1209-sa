#!/usr/bin/env python3
"""Generate the rev 0.5 humidifier ESP control-board schematic for KiCad 10.

Rev 0.5 runs from the humidifier's own 12 V rail (on-board AP63205 buck) instead of
the rev 0.4 HLK-PM01 mains tap. The 2026-11-11 power-integrity update replaces the
AMS1117 with a ceramic-stable TLV1117LV, adds local ESP32 decoupling and provides
5 V / 3.3 V test and bulk-capacitor points. Rev 0.4 stays in
build_schematic.py / humidifier-esp/.
"""

import os
import uuid
from pathlib import Path

# The flatpak runtime hash moves. KICAD10_SYMBOL_DIR is set by the launch command.
SYM = Path(os.environ.get("KICAD10_SYMBOL_DIR", "/app/extensions/Library/Symbols/symbols"))
OUT = Path(__file__).resolve().parent / "humidifier-esp-r05"
PROJECT = "humidifier-esp-r05"


def uid():
    return str(uuid.uuid4())


def grid(value):
    """Snap a schematic coordinate onto KiCad's 1.27 mm connection grid."""
    return round(round(value / 1.27) * 1.27, 2)


def extract_symbol(filename, name, root=None):
    path = Path(filename) if root is None and Path(filename).is_file() else (root or SYM) / filename
    text = path.read_text(errors="replace")
    token = f'(symbol "{name}"'
    i = text.find(token)
    if i < 0:
        raise SystemExit(f"missing symbol {name} in {path}")
    # Do not match a longer name such as NAME_0_1.
    if text[i + len(token) : i + len(token) + 1] not in ("", "\n", "\r", " ", "\t", ")"):
        i = text.find(token, i + 1)
        if i < 0:
            raise SystemExit(f"missing symbol {name} in {path}")
    start = i
    depth = 0
    for n, ch in enumerate(text[start:], start):
        if ch == "(":
            depth += 1
        elif ch == ")":
            depth -= 1
            if depth == 0:
                return text[start : n + 1]
    raise SystemExit(f"unbalanced {name}")


def rename_symbol(body, old_name, new_name):
    """Rename a library symbol for embedding in a schematic.

    KiCad 10 schematic units keep the local name: parent ``Device:R`` has
    children ``R_0_1`` / ``R_1_1``, not ``Device:R_1_1``. A renamed part such
    as TLP291-4 drawn as PS2501-4 must retitle those children to the new
    local name.
    """
    body = body.replace(f'(symbol "{old_name}"', f'(symbol "{new_name}"', 1)
    local = new_name.split(":")[-1]
    if local != old_name:
        body = body.replace(f'(symbol "{old_name}_', f'(symbol "{local}_')
    return body


def sanitize_symbol(body):
    """Drop symbol-library fields the schematic parser at format 20250610 rejects."""
    drop = ("(in_pos_files ", "(show_name ", "(do_not_autoplace ", "(id ")
    return "".join(
        line for line in body.splitlines(True) if not line.strip().startswith(drop)
    )


def parse_sexp(text):
    i = 0
    n = len(text)

    def skip():
        nonlocal i
        while i < n and text[i] in " \t\r\n":
            i += 1

    def rec():
        nonlocal i
        skip()
        if text[i] != "(":
            if text[i] == '"':
                i += 1
                buf = []
                while text[i] != '"':
                    if text[i] == "\\":
                        buf.append(text[i + 1])
                        i += 2
                    else:
                        buf.append(text[i])
                        i += 1
                i += 1
                return "".join(buf)
            j = i
            while text[j] not in " \t\r\n()":
                j += 1
            atom = text[i:j]
            i = j
            return atom
        i += 1
        items = []
        while True:
            skip()
            if text[i] == ")":
                i += 1
                return items
            items.append(rec())

    tree = rec()
    return tree


def walk_pins(node, unit_name, found):
    if not isinstance(node, list) or not node:
        return
    if node[0] == "symbol" and len(node) > 1 and isinstance(node[1], str):
        unit_name = node[1]
    if node[0] == "pin":
        at = next(x for x in node if isinstance(x, list) and x[0] == "at")
        number = next(x for x in node if isinstance(x, list) and x[0] == "number")
        found.setdefault(unit_name, []).append(
            {
                "number": str(number[1]),
                "x": float(at[1]),
                "y": float(at[2]),
                "angle": float(at[3]),
            }
        )
    for child in node:
        if isinstance(child, list):
            walk_pins(child, unit_name, found)


def pins_by_unit(body):
    found = {}
    walk_pins(parse_sexp(body), "", found)
    return found


# Symbol rotation in the schematic file. Applied to library coordinates (Y up)
# and already includes KiCad's Y flip into schematic coordinates (Y down).
ORIENT = {
    0: (1, 0, 0, -1),
    90: (0, -1, -1, 0),
    180: (-1, 0, 0, 1),
    270: (0, 1, 1, 0),
}
LIB_DIR = {0: (1.0, 0.0), 90: (0.0, 1.0), 180: (-1.0, 0.0), 270: (0.0, -1.0)}


def xform(rot, x, y):
    a, b, c, d = ORIENT[rot]
    return (a * x + b * y, c * x + d * y)


def vec_angle(dx, dy):
    """Schematic angle: 0 right, 90 up, 180 left, 270 down."""
    if abs(dx) >= abs(dy):
        return 0 if dx >= 0 else 180
    return 270 if dy > 0 else 90


class Sch:
    def __init__(self):
        self.libs = []
        self.items = []
        self.bodies = {}
        self.pwr_n = 0

    def add_lib(self, body):
        self.libs.append(body)

    def load(self, filename, name, lib_id):
        body = sanitize_symbol(rename_symbol(extract_symbol(filename, name), name, lib_id))
        self.bodies[lib_id] = pins_by_unit(body)
        self.add_lib(body)
        return lib_id

    def place(
        self,
        lib_id,
        ref,
        value,
        x,
        y,
        unit=1,
        rot=0,
        footprint="",
        extra_props=None,
        dnp=False,
        hide_ref=False,
        hide_value=False,
        in_bom=True,
        on_board=True,
        ref_dx=0,
        val_dx=0,
        ref_dy=-5.08,
        val_dy=5.08,
    ):
        units = self.bodies[lib_id]
        keyed = [k for k, pins in units.items() if pins and k.endswith(f"_{unit}_1")]
        if not keyed:
            keyed = [k for k, pins in units.items() if pins]
        if not keyed:
            raise SystemExit(f"no pins for {lib_id} unit {unit}: {list(units)}")
        x, y = grid(x), grid(y)
        rot = int(rot) % 360
        unit_key = keyed[0]
        pins = units[unit_key]
        inst_pins = []
        abs_pins = []
        for pin in pins:
            inst_pins.append(f'\t\t(pin "{pin["number"]}"\n\t\t\t(uuid "{uid()}")\n\t\t)')
            px, py = xform(rot, pin["x"], pin["y"])
            lx, ly = LIB_DIR[int(pin["angle"]) % 360]
            dx, dy = xform(rot, lx, ly)
            # Library angle points into the body. Wires leave the opposite way.
            abs_pins.append(
                {
                    "number": pin["number"],
                    "x": round(x + px, 4),
                    "y": round(y + py, 4),
                    "angle": vec_angle(-dx, -dy),
                }
            )
        props = [
            ("Reference", ref, hide_ref, ref_dx, ref_dy),
            ("Value", value, hide_value, val_dx, val_dy),
            ("Footprint", footprint, True, 0, 0),
            ("Datasheet", "~", True, 0, 0),
        ]
        if extra_props:
            props.extend((n, v, True, 0, 0) for n, v in extra_props)
        prop_txt = []
        for pname, pval, hide, pdx, pdy in props:
            hide_txt = "\n\t\t\t(hide yes)" if hide else ""
            # Text grows away from the symbol: up from a reference, down from a value.
            justify = "left top" if pdy > 0 else "left bottom"
            prop_txt.append(
                f'\t\t(property "{pname}" "{pval}"\n'
                f'\t\t\t(at {grid(x + pdx)} {grid(y + pdy)} 0){hide_txt}\n'
                f"\t\t\t(effects\n\t\t\t\t(font\n\t\t\t\t\t(size 1.27 1.27)\n\t\t\t\t)\n"
                f"\t\t\t\t(justify {justify})\n\t\t\t)\n"
                f"\t\t)"
            )
        block = "\n".join(
            [
                "\t(symbol",
                f'\t\t(lib_id "{lib_id}")',
                f"\t\t(at {x} {y} {rot})",
                f"\t\t(unit {unit})",
                "\t\t(exclude_from_sim no)",
                "\t\t(in_bom yes)" if in_bom else "\t\t(in_bom no)",
                "\t\t(on_board yes)" if on_board else "\t\t(on_board no)",
                "\t\t(dnp yes)" if dnp else "\t\t(dnp no)",
                f'\t\t(uuid "{uid()}")',
                *prop_txt,
                *inst_pins,
                "\t\t(instances",
                f'\t\t\t(project "{PROJECT}"',
                '\t\t\t\t(path "/"',
                f'\t\t\t\t\t(reference "{ref}")',
                f"\t\t\t\t\t(unit {unit})",
                "\t\t\t\t)",
                "\t\t\t)",
                "\t\t)",
                "\t)",
            ]
        )
        self.items.append(block)
        return abs_pins

    def power(self, kind, x, y, value=None, hide_value=False):
        # Power-symbol pin is the origin. kind is the library name.
        self.pwr_n += 1
        ref = f"#PWR{self.pwr_n:02d}"
        self.place(
            f"power:{kind}",
            ref,
            value or kind,
            x,
            y,
            unit=1,
            hide_ref=True,
            hide_value=hide_value,
            ref_dy=-2.54,
            val_dy=-3.81,
        )

    def label(self, name, x, y, angle):
        """Local net label. The connection point is (x, y); text hangs outward."""
        angle = int(angle) % 360
        justify = "left bottom" if angle in (0, 90) else "right bottom"
        self.items.append(
            "\n".join(
                [
                    f'\t(label "{name}"',
                    f"\t\t(at {grid(x)} {grid(y)} {angle})",
                    "\t\t(effects",
                    "\t\t\t(font",
                    "\t\t\t\t(size 1.27 1.27)",
                    "\t\t\t)",
                    f"\t\t\t(justify {justify})",
                    "\t\t)",
                    f'\t\t(uuid "{uid()}")',
                    "\t)",
                ]
            )
        )

    def wire(self, x1, y1, x2, y2):
        x1, y1, x2, y2 = grid(x1), grid(y1), grid(x2), grid(y2)
        if (x1, y1) == (x2, y2):
            return
        if x1 != x2 and y1 != y2:
            raise SystemExit(f"diagonal wire {(x1, y1)} {(x2, y2)}")
        self.items.append(
            "\n".join(
                [
                    "\t(wire",
                    "\t\t(pts",
                    f"\t\t\t(xy {x1} {y1}) (xy {x2} {y2})",
                    "\t\t)",
                    "\t\t(stroke",
                    "\t\t\t(width 0)",
                    "\t\t\t(type default)",
                    "\t\t)",
                    f'\t\t(uuid "{uid()}")',
                    "\t)",
                ]
            )
        )

    def junction(self, x, y):
        self.items.append(
            "\n".join(
                [
                    "\t(junction",
                    f"\t\t(at {grid(x)} {grid(y)})",
                    "\t\t(diameter 1.016)",
                    "\t\t(color 0 0 0 0)",
                    f'\t\t(uuid "{uid()}")',
                    "\t)",
                ]
            )
        )

    def hwire(self, a, b):
        if abs(a["y"] - b["y"]) > 0.02:
            raise SystemExit(f"not horizontal {a} -> {b}")
        self.wire(a["x"], a["y"], b["x"], b["y"])

    def vwire(self, a, b):
        if abs(a["x"] - b["x"]) > 0.02:
            raise SystemExit(f"not vertical {a} -> {b}")
        self.wire(a["x"], a["y"], b["x"], b["y"])

    def stub(self, pin, dist=5.08):
        """Wire straight out from a pin. Returns the free end."""
        angle = int(pin["angle"]) % 360
        step = {0: (dist, 0), 90: (0, -dist), 180: (-dist, 0), 270: (0, dist)}[angle]
        end = {"x": grid(pin["x"] + step[0]), "y": grid(pin["y"] + step[1]), "angle": angle, "number": pin["number"]}
        self.wire(pin["x"], pin["y"], end["x"], end["y"])
        return end

    def net(self, pin, name, dist=7.62):
        end = self.stub(pin, dist)
        self.label(name, end["x"], end["y"], end["angle"])
        return end

    def pwr(self, pin, kind, dist=5.08):
        end = self.stub(pin, dist)
        self.power(kind, end["x"], end["y"])
        return end

    def box(self, x1, y1, x2, y2):
        self.items.append(
            "\n".join(
                [
                    "\t(rectangle",
                    f"\t\t(start {grid(x1)} {grid(y1)})",
                    f"\t\t(end {grid(x2)} {grid(y2)})",
                    "\t\t(stroke",
                    "\t\t\t(width 0.254)",
                    "\t\t\t(type dash)",
                    "\t\t)",
                    "\t\t(fill",
                    "\t\t\t(type none)",
                    "\t\t)",
                    f'\t\t(uuid "{uid()}")',
                    "\t)",
                ]
            )
        )

    def noconnect(self, x, y):
        self.items.append(
            "\n".join(
                [
                    "\t(no_connect",
                    f"\t\t(at {x} {y})",
                    f'\t\t(uuid "{uid()}")',
                    "\t)",
                ]
            )
        )

    def text(self, body, x, y, size=1.27):
        escaped = body.replace("\\", "\\\\").replace('"', '\\"').replace("\n", "\\n")
        self.items.append(
            "\n".join(
                [
                    f'\t(text "{escaped}"',
                    f"\t\t(at {x} {y} 0)",
                    "\t\t(effects",
                    "\t\t\t(font",
                    f"\t\t\t\t(size {size} {size})",
                    "\t\t\t)",
                    "\t\t\t(justify left)",
                    "\t\t)",
                    f'\t\t(uuid "{uid()}")',
                    "\t)",
                ]
            )
        )

    def dump(self):
        sheet = uid()
        return "\n".join(
            [
                "(kicad_sch",
                "\t(version 20250610)",
                '\t(generator "eeschema")',
                '\t(generator_version "10.0")',
                f'\t(uuid "{sheet}")',
                '\t(paper "A2" portrait)',
                "\t(title_block",
                '\t\t(title "HF1209-SA ESP control board")',
                '\t\t(date "2026-11-10")',
                '\t\t(rev "0.5")',
                '\t\t(company "Humidifier")',
                '\t\t(comment 1 "Rev 0.5: 12 V from humidifier PSU, AP63205 to 5 V, ceramic-stable TLV1117LV to 3.3 V. No mains.")',
                '\t\t(comment 2 "8-pin JST XH harness J3 unchanged. Seven single LTV-817S SMD optos replace PS2501-4/-2/-1.")',
                "\t)",
                "\t(lib_symbols",
                *self.libs,
                "\t)",
                *self.items,
                "\t(sheet_instances",
                '\t\t(path "/"',
                '\t\t\t(page "1")',
                "\t\t)",
                "\t)",
                ")",
                "",
            ]
        )


def _prop(name, value, x, y, hide=False):
    hide_txt = "\n\t\t(hide yes)" if hide else ""
    return (
        f'\t(property "{name}" "{value}"\n'
        f"\t\t(at {x} {y} 0){hide_txt}\n"
        "\t\t(effects\n"
        "\t\t\t(font\n"
        "\t\t\t\t(size 1.27 1.27)\n"
        "\t\t\t)\n"
        "\t\t)\n"
        "\t)"
    )


def _pin(number, name, x, y, angle):
    return (
        "\t\t(pin passive line\n"
        f"\t\t\t(at {x} {y} {angle})\n"
        "\t\t\t(length 7.62)\n"
        f'\t\t\t(name "{name}"\n'
        "\t\t\t\t(effects\n"
        "\t\t\t\t\t(font\n"
        "\t\t\t\t\t\t(size 1.27 1.27)\n"
        "\t\t\t\t\t)\n"
        "\t\t\t\t)\n"
        "\t\t\t)\n"
        f'\t\t\t(number "{number}"\n'
        "\t\t\t\t(effects\n"
        "\t\t\t\t\t(font\n"
        "\t\t\t\t\t\t(size 1.27 1.27)\n"
        "\t\t\t\t\t)\n"
        "\t\t\t\t)\n"
        "\t\t\t)\n"
        "\t\t)"
    )


def _hline(y):
    return (
        "\t\t(polyline\n"
        "\t\t\t(pts\n"
        f"\t\t\t\t(xy -5.08 {y}) (xy 5.08 {y})\n"
        "\t\t\t)\n"
        "\t\t\t(stroke\n"
        "\t\t\t\t(width 0.254)\n"
        "\t\t\t\t(type default)\n"
        "\t\t\t)\n"
        "\t\t\t(fill\n"
        "\t\t\t\t(type none)\n"
        "\t\t\t)\n"
        "\t\t)"
    )


def ps2501_symbol(name, channels, footprint, description):
    """One optocoupler package. Library Y is up, so pin 1 is the top pin.

    LED pins are on the left. Transistor pins are on the right, collector
    above emitter. PS2501-1 emitter is pin 3. PS2501-4 emitter of channel 1
    is pin 15. The sheet must not ground a high-side emitter.
    """
    left = []
    right = []
    for index in range(channels):
        y_a = -index * 7.62
        y_k = y_a - 2.54
        if channels == 1:
            left.append(("1", "A", y_a))
            left.append(("2", "K", y_k))
            right.append(("4", "C", y_a))
            right.append(("3", "E", y_k))
        elif channels == 2:
            left.append((str(1 + index * 2), f"A{index + 1}", y_a))
            left.append((str(2 + index * 2), f"K{index + 1}", y_k))
            right.append((str(8 - index * 2), f"C{index + 1}", y_a))
            right.append((str(7 - index * 2), f"E{index + 1}", y_k))
        else:
            left.append((str(1 + index * 2), f"A{index + 1}", y_a))
            left.append((str(2 + index * 2), f"K{index + 1}", y_k))
            right.append((str(16 - index * 2), f"C{index + 1}", y_a))
            right.append((str(15 - index * 2), f"E{index + 1}", y_k))
    pins = [_pin(num, pin_name, -12.70, y, 0) for num, pin_name, y in left]
    pins += [_pin(num, pin_name, 12.70, y, 180) for num, pin_name, y in right]
    bottom = left[-1][2] - 2.54
    seps = "\n".join(_hline(-5.08 - index * 7.62) for index in range(channels - 1))
    return "\n".join(
        [
            f'(symbol "{name}"',
            "\t(pin_names",
            "\t\t(offset 1.016)",
            "\t)",
            "\t(exclude_from_sim no)",
            "\t(in_bom yes)",
            "\t(on_board yes)",
            "\t(duplicate_pin_numbers_are_jumpers no)",
            _prop("Reference", "U", -5.08, 5.08),
            _prop("Value", name, 5.08, 5.08),
            _prop("Footprint", footprint, 0, bottom - 2.54, hide=True),
            _prop("Datasheet", "4375719.pdf", 0, 0, hide=True),
            _prop("Description", description, 0, 0, hide=True),
            f'\t(symbol "{name}_0_1"',
            "\t\t(rectangle",
            "\t\t\t(start -5.08 2.54)",
            f"\t\t\t(end 5.08 {bottom})",
            "\t\t\t(stroke",
            "\t\t\t\t(width 0.254)",
            "\t\t\t\t(type default)",
            "\t\t\t)",
            "\t\t\t(fill",
            "\t\t\t\t(type background)",
            "\t\t\t)",
            "\t\t)",
            "\t\t(polyline",
            "\t\t\t(pts",
            f"\t\t\t\t(xy 0 2.54) (xy 0 {bottom})",
            "\t\t\t)",
            "\t\t\t(stroke",
            "\t\t\t\t(width 0.254)",
            "\t\t\t\t(type default)",
            "\t\t\t)",
            "\t\t\t(fill",
            "\t\t\t\t(type none)",
            "\t\t\t)",
            "\t\t)",
            seps,
            "\t)",
            f'\t(symbol "{name}_1_1"',
            *pins,
            "\t)",
            ")",
        ]
    )


def P(pins):
    return {p["number"]: p for p in pins}


def pt(x, y):
    return {"x": grid(x), "y": grid(y), "angle": 0, "number": ""}

def _blocks(text, token):
    """Yield (start, end) of each balanced block that starts with token."""
    i = text.find(token)
    while i >= 0:
        depth = 0
        for n, ch in enumerate(text[i:], i):
            if ch == "(":
                depth += 1
            elif ch == ")":
                depth -= 1
                if depth == 0:
                    yield i, n + 1
                    break
        i = text.find(token, n + 1)


def flatten_derived(filename, name, lib_id, sch):
    """Embed a derived ("extends") library symbol as one flat symbol.

    The parent supplies the graphics and pins, the child its own properties,
    so ERC sees the same symbol as the library copy.
    """
    child = extract_symbol(filename, name)
    import re as _re
    parent_name = _re.search(r'\(extends "([^"]+)"\)', child).group(1)
    parent = extract_symbol(filename, parent_name)
    child_props = {}
    for a, b in _blocks(child, "(property "):
        block = child[a:b]
        child_props[_re.match(r'\(property "([^"]+)"', block).group(1)] = block
    out = parent
    for a, b in reversed(list(_blocks(parent, "(property "))):
        block = parent[a:b]
        key = _re.match(r'\(property "([^"]+)"', block).group(1)
        if key in child_props:
            out = out[:a] + child_props[key] + out[b:]
    body = sanitize_symbol(rename_symbol(out, parent_name, lib_id))
    sch.bodies[lib_id] = pins_by_unit(body)
    return body


# LCSC part numbers, checked on jlcpcb.com parts search / lcsc.com product pages
# 2026-11-10. U3 was rechecked on LCSC 2026-11-11.
LCSC = {
    "R330": "C17630", "R10k": "C17414", "R1k": "C17513", "R20k": "C4328", "R220k": "C17556",
    "C100n": "C49678", "C1u": "C28323", "C10u25": "C15850", "C22u25_0805": "C602037",
    "C10u50_1206": "C89632", "C22u25_1206": "C12891", "C47u35": "C178565",
    "J1": "C158012", "J3": "C157972", "J2": "C27985190",
    "F1": "C720075", "D1": "C8678", "D2": "C173513", "L1": "C167874",
    "U6": "C2071056", "U3": "C15578", "U4": "C701341", "OPTO": "C114603",
}


def main():
    sch = Sch()
    sch.load("Device.kicad_sym", "R", "Device:R")
    sch.load("Device.kicad_sym", "C", "Device:C")
    sch.load("Device.kicad_sym", "C_Polarized", "Device:C_Polarized")
    sch.load("Device.kicad_sym", "Polyfuse", "Device:Polyfuse")
    sch.load("Device.kicad_sym", "D_Schottky", "Device:D_Schottky")
    sch.load("Device.kicad_sym", "D_Zener", "Device:D_Zener")
    sch.load("Device.kicad_sym", "L", "Device:L")
    sch.load("Connector_Generic.kicad_sym", "Conn_01x02", "Connector_Generic:Conn_01x02")
    sch.load("Connector_Generic.kicad_sym", "Conn_01x05", "Connector_Generic:Conn_01x05")
    sch.load("Connector_Generic.kicad_sym", "Conn_01x08", "Connector_Generic:Conn_01x08")
    sch.load("Regulator_Linear.kicad_sym", "AP1117-15", "Regulator_Linear:AP1117-15")
    sch.load("Connector.kicad_sym", "TestPoint", "Connector:TestPoint")
    sch.load("Connector.kicad_sym", "TestPoint_2Pole", "Connector:TestPoint_2Pole")
    # AP63205WU extends AP63200WU in the KiCad library. Same pins; embed the parent body.
    sch.add_lib(flatten_derived("Regulator_Switching.kicad_sym", "AP63205WU", "Regulator_Switching:AP63205WU", sch))
    sch.load("RF_Module.kicad_sym", "ESP32-WROOM-32", "RF_Module:ESP32-WROOM-32")
    for name in ("GND", "+5V", "+3V3", "PWR_FLAG"):
        sch.load("power.kicad_sym", name, f"power:{name}")

    fp_opto = "Package_DIP:SMDIP-4_W9.53mm"
    body = ps2501_symbol(
        "LTV-817S", 1, fp_opto,
        "Lite-On LTV-817S-TA1-D single optocoupler, SMD-4 (DIP-4 gull wing). 1 A, 2 K, 3 E, 4 C. CTR 300-600% at IF 5 mA.",
    )
    body = body.replace("4375719.pdf", "https://www.lcsc.com/datasheet/lcsc_datasheet_2304140030_Lite-On-LTV-817S-TA1-D_C114603.pdf")
    embedded = body.replace('(symbol "LTV-817S"', '(symbol "humidifier:LTV-817S"', 1)
    pins = pins_by_unit(embedded)
    if len(pins.get("LTV-817S_1_1", [])) != 4:
        raise SystemExit(f"LTV-817S pins {pins}")
    sch.bodies["humidifier:LTV-817S"] = pins
    sch.add_lib(embedded)
    lib_path = OUT / "libs" / "humidifier.kicad_sym"
    lib_path.parent.mkdir(parents=True, exist_ok=True)
    lib_path.write_text(
        "(kicad_symbol_lib\n\t(version 20211014)\n\t(generator \"build_schematic_r05\")\n\t"
        + body.replace("\n", "\n\t") + "\n)\n"
    )

    fp_r = "Resistor_SMD:R_0805_2012Metric"
    fp_c = "Capacitor_SMD:C_0805_2012Metric"
    fp_c1206 = "Capacitor_SMD:C_1206_3216Metric"
    fp_bulk = "Capacitor_SMD:CP_Elec_6.3x5.8"
    fp_sot = "Package_TO_SOT_SMD:SOT-223-3_TabPin2"
    fp_tsot = "Package_TO_SOT_SMD:TSOT-23-6"
    fp_tp = "TestPoint:TestPoint_Pad_D1.5mm"
    fp_tp2 = "TestPoint:TestPoint_2Pads_Pitch2.54mm_Drill0.8mm"
    fp_hdr5 = "Connector_PinHeader_2.54mm:PinHeader_1x05_P2.54mm_Vertical"
    fp_jst2 = "Connector_JST:JST_XH_B2B-XH-A_1x02_P2.50mm_Vertical"
    fp_jst8 = "Connector_JST:JST_XH_B8B-XH-A_1x08_P2.50mm_Vertical"
    fp_sma = "Diode_SMD:D_SMA"
    fp_ptc = "Fuse:Fuse_1206_3216Metric"
    fp_l = "Inductor_SMD:L_Changjiang_FNR4030S"

    R_LCSC = {"330": LCSC["R330"], "10k": LCSC["R10k"], "1k": LCSC["R1k"], "20k": LCSC["R20k"], "220k": LCSC["R220k"]}

    def lc(code):
        return [("LCSC", code)]

    def landed(pin, x, y, what):
        if abs(pin["x"] - x) > 0.02 or abs(pin["y"] - y) > 0.02:
            raise SystemExit(f"{what} at {(pin['x'], pin['y'])} wanted {(x, y)}")

    def r_horiz(ref, value, left_x, y, dnp=False, ref_dy=-3.81, val_dy=3.81):
        pins = P(sch.place(
            "Device:R", ref, value, left_x + 3.81, y, rot=90,
            footprint=fp_r, dnp=dnp, ref_dy=ref_dy, val_dy=val_dy, extra_props=lc(R_LCSC[value]),
        ))
        landed(pins["1"], left_x, y, ref + " pin1")
        landed(pins["2"], left_x + 7.62, y, ref + " pin2")
        return pins

    def r_vert(ref, value, x, bottom_y, dnp=False, ref_dx=0, ref_dy=-6.35):
        pins = P(sch.place(
            "Device:R", ref, value, x, bottom_y - 3.81,
            footprint=fp_r, dnp=dnp, ref_dx=ref_dx, ref_dy=ref_dy, val_dy=6.35, extra_props=lc(R_LCSC[value]),
        ))
        landed(pins["2"], x, bottom_y, ref + " pin2")
        return pins

    def cap_from_rail(ref, value, x, rail_y, footprint, code, polarized=False):
        lib = "Device:C_Polarized" if polarized else "Device:C"
        pins = P(sch.place(
            lib, ref, value, grid(x), rail_y + 3.81,
            footprint=footprint, ref_dy=-6.35, val_dy=6.35, extra_props=lc(code),
        ))
        landed(pins["1"], grid(x), rail_y, ref + " pin1")
        return pins

    def power_flag(x, y, rot=0):
        sch.pwr_n += 1
        ref_dy = 5.08 if rot == 180 else -2.54
        sch.place(
            "power:PWR_FLAG", f"#FLG{sch.pwr_n:02d}", "PWR_FLAG",
            x, y, unit=0, rot=rot, hide_ref=True, hide_value=True,
            in_bom=False, on_board=False, ref_dy=ref_dy, val_dy=-3.81,
        )

    def shunt_cap(ref, value, x, rail_y, footprint, code, rail_label=None, polarized=False):
        """Capacitor from a labelled node (top) to GND (bottom)."""
        c = cap_from_rail(ref, value, x, rail_y, footprint, code, polarized)
        if rail_label:
            top = sch.stub(c["1"], 2.54)
            sch.label(rail_label, top["x"], top["y"], 90)
        sch.pwr(c["2"], "GND", 2.54)
        return c

    # --- 1. 12 V input, buck to 5 V, LDO to 3.3 V ------------------------
    sch.text("1   12 V input from the humidifier PSU, 5 V buck, 3.3 V LDO", 12.70, 27.94, size=2.54)
    sch.text(
        "J1 is a JST XH 2-pin. Pin 1 is +12 V, the BLUE wire of the humidifier 12 V lead. Pin 2 is 0 V, the RED wire.\n"
        "The humidifier colours are reversed from convention. The silk prints +12V BLUE and 0V RED.\n"
        "F1 polyfuse 0.5 A hold. D1 SS34 blocks reverse polarity (about 0.4 V drop). D2 SMAJ18A clamps surges after D1.\n"
        "U6 AP63205WU-7 is a fixed 5 V, 2 A synchronous buck (3.8 V to 32 V in). Parts per datasheet table 3: 10 uF in, 4.7 uH, 2 x 22 uF out, 100 nF boot.\n"
        "0 V of J1 is the same node as harness pin 1 (control ground) and the ESP ground, as on the bench.",
        12.70, 33.02,
    )
    row = 66.04
    j1 = P(sch.place(
        "Connector_Generic:Conn_01x02", "J1", "12V_IN", 25.40, row, rot=180,
        footprint=fp_jst2, ref_dy=-7.62, val_dy=7.62, extra_props=lc(LCSC["J1"]),
    ))
    sch.net(j1["1"], "+12V_IN", 7.62)
    # Pin 2 (0 V) sits above pin 1 on this symbol, so its ground goes up.
    gnd_end = sch.stub(j1["2"], 2.54)
    sch.wire(gnd_end["x"], gnd_end["y"], gnd_end["x"], gnd_end["y"] - 7.62)
    sch.place(
        "power:GND", "#PWR91", "GND", gnd_end["x"], gnd_end["y"] - 7.62, rot=180,
        hide_ref=True, hide_value=True, ref_dy=2.54, val_dy=3.81,
    )
    # A PWR_FLAG on GND: nothing on this sheet is a power output for ground.
    sch.junction(gnd_end["x"], gnd_end["y"] - 2.54)
    sch.wire(gnd_end["x"], gnd_end["y"] - 2.54, gnd_end["x"] + 7.62, gnd_end["y"] - 2.54)
    power_flag(gnd_end["x"] + 7.62, gnd_end["y"] - 2.54)

    f1 = P(sch.place(
        "Device:Polyfuse", "F1", "0.5A hold", 63.50, row, rot=90,
        footprint=fp_ptc, ref_dy=-3.81, val_dy=3.81, extra_props=lc(LCSC["F1"]),
    ))
    sch.net(f1["1"] if f1["1"]["x"] < f1["2"]["x"] else f1["2"], "+12V_IN", 5.08)
    sch.net(f1["2"] if f1["1"]["x"] < f1["2"]["x"] else f1["1"], "+12V_F", 5.08)

    d1 = P(sch.place(
        "Device:D_Schottky", "D1", "SS34", 88.90, row,
        footprint=fp_sma, ref_dy=-3.81, val_dy=3.81, extra_props=lc(LCSC["D1"]),
    ))
    sch.net(d1["2"], "+12V_F", 5.08)   # anode
    sch.net(d1["1"], "VIN", 5.08)      # cathode

    # TVS, cathode to VIN, anode to GND.
    d2 = P(sch.place(
        "Device:D_Zener", "D2", "SMAJ18A", 111.76, row + 7.62, rot=270,
        footprint=fp_sma, ref_dx=3.81, ref_dy=-1.27, val_dx=3.81, val_dy=1.27, extra_props=lc(LCSC["D2"]),
    ))
    top, bot = (d2["1"], d2["2"]) if d2["1"]["y"] < d2["2"]["y"] else (d2["2"], d2["1"])
    if top["number"] != "1":
        raise SystemExit("D2 cathode must face VIN")
    t = sch.stub(top, 2.54)
    sch.label("VIN", t["x"], t["y"], 90)
    sch.pwr(bot, "GND", 2.54)

    shunt_cap("C1", "47uF 35V", 124.46, row + 3.81, fp_bulk, LCSC["C47u35"], "VIN", polarized=True)
    shunt_cap("C6", "10uF 50V", 137.16, row + 3.81, fp_c1206, LCSC["C10u50_1206"], "VIN")
    # VIN needs a driver for ERC: the buck input pin is power_in.
    sch.label("VIN", 147.32, row - 5.08, 0)
    sch.wire(147.32, row - 5.08, 147.32, row - 10.16)
    power_flag(147.32, row - 10.16)

    u6 = P(sch.place(
        "Regulator_Switching:AP63205WU", "U6", "AP63205WU-7", 177.80, row,
        footprint=fp_tsot, ref_dy=-7.62, val_dy=12.70, extra_props=lc(LCSC["U6"]),
    ))
    sch.net(u6["3"], "VIN", 5.08)
    sch.net(u6["2"], "VIN", 5.08)
    sch.pwr(u6["4"], "GND", 2.54)
    sch.net(u6["5"], "SW", 5.08)
    sch.net(u6["6"], "BST", 10.16)
    sch.pwr(u6["1"], "+5V", 5.08)

    c7 = P(sch.place(
        "Device:C", "C7", "100nF", 208.28, row, rot=90,
        footprint=fp_c, ref_dy=-3.81, val_dy=3.81, extra_props=lc(LCSC["C100n"]),
    ))
    left, right = (c7["1"], c7["2"]) if c7["1"]["x"] < c7["2"]["x"] else (c7["2"], c7["1"])
    sch.net(left, "BST", 5.08)
    sch.net(right, "SW", 5.08)

    l1 = P(sch.place(
        "Device:L", "L1", "4.7uH", 236.22, row, rot=90,
        footprint=fp_l, ref_dy=-3.81, val_dy=3.81, extra_props=lc(LCSC["L1"]),
    ))
    left, right = (l1["1"], l1["2"]) if l1["1"]["x"] < l1["2"]["x"] else (l1["2"], l1["1"])
    sch.net(left, "SW", 5.08)
    end = sch.stub(right, 5.08)
    sch.power("+5V", end["x"], end["y"])

    c8 = shunt_cap("C8", "22uF 25V", 254.00, row + 3.81, fp_c1206, LCSC["C22u25_1206"])
    c9 = shunt_cap("C9", "22uF 25V", 264.16, row + 3.81, fp_c1206, LCSC["C22u25_1206"])
    for c in (c8, c9):
        t = sch.stub(c["1"], 2.54)
        sch.power("+5V", t["x"], t["y"])
    # +5V is made by an inductor (passive). Flag it so ERC sees a driver.
    sch.power("+5V", 274.32, row - 5.08)
    sch.wire(274.32, row - 5.08, 274.32, row)
    power_flag(274.32, row, rot=180)

    # 5 V -> 3.3 V. TLV1117LV is pin-compatible with the old AMS1117 but is
    # explicitly stable with ceramic output capacitors and has much better
    # specified transient behaviour.
    ry = 96.52
    sch.power("+5V", 190.50, ry - 5.08)
    sch.wire(190.50, ry - 5.08, 190.50, ry)
    c2 = cap_from_rail("C2", "100nF", 196.85, ry, fp_c, LCSC["C100n"])
    c3 = cap_from_rail("C3", "10uF 25V", 207.01, ry, fp_c, LCSC["C10u25"])
    reg = P(sch.place(
        "Regulator_Linear:AP1117-15", "U3", "TLV1117LV33DCYR",
        228.60, ry, footprint=fp_sot, ref_dy=-5.08, val_dy=12.70, extra_props=lc(LCSC["U3"]),
    ))
    sch.wire(190.50, ry, reg["3"]["x"], ry)
    sch.junction(c2["1"]["x"], ry)
    sch.junction(c3["1"]["x"], ry)
    gnd_y = c2["2"]["y"]
    sch.vwire(reg["1"], pt(reg["1"]["x"], gnd_y))
    c4 = cap_from_rail("C4", "22uF 25V", 246.38, ry, fp_c, LCSC["C22u25_0805"])
    c5 = cap_from_rail("C5", "100nF", 256.54, ry, fp_c, LCSC["C100n"])
    sch.wire(reg["2"]["x"], ry, 266.70, ry)
    sch.junction(c4["1"]["x"], ry)
    sch.junction(c5["1"]["x"], ry)
    sch.wire(266.70, ry, 266.70, ry - 5.08)
    sch.power("+3V3", 266.70, ry - 5.08)
    sch.wire(c2["2"]["x"], gnd_y, c5["2"]["x"], gnd_y)
    for x in (c3["2"]["x"], reg["1"]["x"], c4["2"]["x"]):
        sch.junction(x, gnd_y)
    sch.wire(c5["2"]["x"], gnd_y, c5["2"]["x"], gnd_y + 2.54)
    sch.power("GND", c5["2"]["x"], gnd_y + 2.54)

    # A probe pad on the regulated 5 V rail. It is deliberately excluded from
    # the BOM and position files.
    tp1 = P(sch.place(
        "Connector:TestPoint", "TP1", "5V_TEST", 279.40, ry,
        footprint=fp_tp, in_bom=False, ref_dy=-3.81, val_dy=3.81,
    ))
    sch.pwr(tp1["1"], "+5V", 5.08)

    # --- 2. ESP32 -------------------------------------------------------
    sch.text("2   ESP32-WROOM-32E module", 12.70, 114.30, size=2.54)
    sch.text(
        "R1 and R2 strap EN and IO0 to 3.3 V. C12 1 uF on EN gives the power-on reset delay Espressif recommends.\n"
        "C13 22 uF and C14 100 nF sit beside U4 pin 2. TP2 exposes 3.3 V/GND at 2.54 mm pitch for probing or an optional 47-220 uF radial bulk capacitor.\n"
        "J2 pin 1 GND, pin 2 EN, pin 3 TXD0, pin 4 RXD0, pin 5 IO0 (hold low at reset to flash).\n"
        "GPIO25 drives the fan. GPIO4 drives the light. GPIO32 senses the light button. Unused pins are not connected.",
        12.70, 119.38,
    )
    esp_x, esp_y = 127.00, 165.10
    esp = P(sch.place(
        "RF_Module:ESP32-WROOM-32", "U4", "ESP32-WROOM-32E-N4",
        esp_x, esp_y, footprint="RF_Module:ESP32-WROOM-32", ref_dy=-40.64, val_dy=43.18,
        extra_props=lc(LCSC["U4"]),
    ))
    sch.pwr(esp["2"], "+3V3", 7.62)
    sch.pwr(esp["1"], "GND", 7.62)

    # Dedicated local reservoir and high-frequency bypass at the module. These
    # are separate from C4/C5 at the regulator so the ESP current loop is short.
    c13 = cap_from_rail("C13", "22uF 25V", 25.40, 137.16, fp_c, LCSC["C22u25_0805"])
    sch.pwr(c13["1"], "+3V3", 2.54)
    sch.pwr(c13["2"], "GND", 2.54)
    c14 = cap_from_rail("C14", "100nF", 38.10, 137.16, fp_c, LCSC["C100n"])
    sch.pwr(c14["1"], "+3V3", 2.54)
    sch.pwr(c14["2"], "GND", 2.54)

    tp2 = P(sch.place(
        "Connector:TestPoint_2Pole", "TP2", "3V3_BULK_TEST", 58.42, 140.97,
        footprint=fp_tp2, in_bom=False, ref_dy=-5.08, val_dy=5.08,
    ))
    sch.pwr(tp2["1"], "+3V3", 5.08)
    sch.pwr(tp2["2"], "GND", 5.08)
    for num, name in (
        ("6", "GPIO34"), ("8", "GPIO32"), ("9", "GPIO33"), ("10", "GPIO25"),
        ("11", "GPIO26"), ("12", "GPIO27"), ("26", "GPIO4"),
        ("34", "RXD0"), ("35", "TXD0"),
    ):
        sch.net(esp[num], name, 15.24)

    en = esp["3"]
    j2 = P(sch.place(
        "Connector_Generic:Conn_01x05", "J2", "PROG",
        en["x"] - 30.48, en["y"] - 2.54, rot=180, footprint=fp_hdr5, ref_dy=-12.70, val_dy=12.70,
        extra_props=lc(LCSC["J2"]),
    ))
    landed(j2["2"], en["x"] - 25.40, en["y"], "J2 pin2")
    sch.hwire(j2["2"], en)
    pull_x = grid((j2["2"]["x"] + en["x"]) / 2)
    sch.junction(pull_x, en["y"])
    r1 = r_vert("R1", "10k", pull_x, en["y"] - 5.08)
    sch.wire(pull_x, en["y"], r1["2"]["x"], r1["2"]["y"])
    sch.pwr(r1["1"], "+3V3", 5.08)
    # EN delay capacitor below the EN line.
    cen_x = pull_x + 5.08
    sch.junction(cen_x, en["y"])
    c12 = cap_from_rail("C12", "1uF", cen_x, en["y"], fp_c, LCSC["C1u"])
    sch.pwr(c12["2"], "GND", 2.54)
    sch.pwr(j2["1"], "GND", 5.08)
    for num, name in (("3", "TXD0"), ("4", "RXD0"), ("5", "IO0")):
        end = sch.stub(j2[num], 10.16)
        sch.label(name, end["x"], end["y"], end["angle"])

    io0 = esp["25"]
    sch.stub(io0, 6.35)
    sch.junction(io0["x"] + 6.35, io0["y"])
    r2 = r_vert("R2", "10k", io0["x"] + 6.35, io0["y"] - 5.08)
    sch.wire(io0["x"] + 6.35, io0["y"], r2["2"]["x"], r2["2"]["y"])
    sch.pwr(r2["1"], "+3V3", 5.08)
    sch.wire(io0["x"] + 6.35, io0["y"], io0["x"] + 12.70, io0["y"])
    sch.label("IO0", io0["x"] + 12.70, io0["y"], 0)

    used = {"1", "2", "3", "6", "8", "9", "10", "11", "12", "15", "25", "26", "34", "35", "38", "39"}
    for num, pin in esp.items():
        if num not in used:
            sch.noconnect(pin["x"], pin["y"])

    # --- 3. Optocouplers and the 8-pin harness ------------------------
    sch.text("3   Seven LTV-817S single optocouplers and the harness", 12.70, 218.44, size=2.54)
    sch.text(
        "J3 is one JST XH 8-pin header, pinout unchanged from rev 0.4. On this symbol pin 1 is the bottom pin.\n"
        "1 Black, control ground. 2 Yellow, tank. 3 White, enable input. 4 Orange, enable output.\n"
        "5 Green, PWM input. 6 Blue, PWM output (U11 emitter only). 7 Brown, light input. 8 Black-brown, light output.\n"
        "Rev 0.4 channel map: U1 ch1-ch4 -> U11 mist out, U12 PWM in, U13 enable in, U14 tank. U5 -> U15 enable out. U2 ch1/ch2 -> U16 light in, U17 light out.\n"
        "LTV-817S pins: 1 anode, 2 cathode, 3 emitter, 4 collector (same as PS2501-1). Do not ground the emitters of U11, U15 and U17.\n"
        "Tank: R11 is 220k (was 10k) and C11 100 nF filters GPIO34, so the ~0.1 mA LED current from a ~5 V tank node still pulls low.",
        12.70, 223.52,
    )

    j3 = P(sch.place(
        "Connector_Generic:Conn_01x08", "J3", "HARNESS",
        25.40, 266.70, rot=180, footprint=fp_jst8,
        ref_dx=-2.54, ref_dy=-16.51, val_dx=-2.54, val_dy=12.70, extra_props=lc(LCSC["J3"]),
    ))
    for num, y in (
        ("8", 256.54), ("7", 259.08), ("6", 261.62), ("5", 264.16),
        ("4", 266.70), ("3", 269.24), ("2", 271.78), ("1", 274.32),
    ):
        landed(j3[num], 30.48, y, "J3 pin " + num)
    sch.wire(j3["1"]["x"], j3["1"]["y"], j3["1"]["x"] + 5.08, j3["1"]["y"])
    sch.wire(j3["1"]["x"] + 5.08, j3["1"]["y"], j3["1"]["x"] + 5.08, j3["1"]["y"] + 7.62)
    sch.power("GND", j3["1"]["x"] + 5.08, j3["1"]["y"] + 7.62)
    for num, net in (
        ("8", "LIGHT_OUT"), ("7", "LIGHT_IN"), ("6", "PWM_OUT"), ("5", "PWM_IN"),
        ("4", "EN_OUT"), ("3", "EN_IN"), ("2", "TANK"),
    ):
        sch.wire(j3[num]["x"], j3[num]["y"], j3[num]["x"] + 10.16, j3[num]["y"])
        sch.label(net, j3[num]["x"] + 10.16, j3[num]["y"], 0)

    def opto(ref, x, y):
        u = P(sch.place(
            "humidifier:LTV-817S", ref, "LTV-817S-TA1-D", x, y,
            footprint=fp_opto, ref_dy=-7.62, val_dy=10.16, extra_props=lc(LCSC["OPTO"]),
        ))
        landed(u["1"], x - 12.70, y, ref + " A")
        landed(u["2"], x - 12.70, y + 2.54, ref + " K")
        landed(u["4"], x + 12.70, y, ref + " C")
        landed(u["3"], x + 12.70, y + 2.54, ref + " E")
        return u

    def led_in(u, ref, value, net):
        r = r_horiz(ref, value, u["1"]["x"] - 15.24, u["1"]["y"], ref_dy=-1.27, val_dy=1.27)
        sch.hwire(r["2"], u["1"])
        sch.wire(r["1"]["x"], r["1"]["y"], r["1"]["x"] - 5.08, r["1"]["y"])
        sch.label(net, r["1"]["x"] - 5.08, r["1"]["y"], 180)
        return r

    def k_gnd(u):
        k = u["2"]
        sch.wire(k["x"], k["y"], k["x"] - 1.27, k["y"])
        sch.wire(k["x"] - 1.27, k["y"], k["x"] - 1.27, k["y"] + 10.16)
        sch.power("GND", k["x"] - 1.27, k["y"] + 10.16)

    def sense(u, r_led, net_in, r_pull, gpio, pull="10k"):
        led_in(u, r_led, "330", net_in)
        k_gnd(u)
        c, e = u["4"], u["3"]
        pull_r = r_horiz(r_pull, pull, c["x"] + 15.24, c["y"], ref_dy=-1.27, val_dy=1.27)
        sch.hwire(c, pull_r["1"])
        sch.label(gpio, c["x"] + 2.54, c["y"], 0)
        sch.pwr(pull_r["2"], "+3V3", 5.08)
        sch.pwr(e, "GND", 5.08)
        return pull_r

    def high_side(u, gpio, out_net, r_led, r_src, r_pd):
        """ESP 5 V sources the emitter through the transistor. The emitter is not grounded."""
        led_in(u, r_led, "330", gpio)
        k_gnd(u)
        c, e = u["4"], u["3"]
        src = r_horiz(r_src, "1k", c["x"], c["y"], ref_dy=-1.27, val_dy=1.27)
        sch.hwire(c, src["1"])
        sch.pwr(src["2"], "+5V", 5.08)
        if r_pd is None:
            sch.wire(e["x"], e["y"], e["x"] + 15.24, e["y"])
            sch.label(out_net, e["x"] + 15.24, e["y"], 0)
            return
        pd_x = grid(e["x"] + 7.62)
        pd = r_vert(r_pd, "10k", pd_x, e["y"] + 7.62, ref_dx=5.08, ref_dy=-1.27)
        landed(pd["1"], pd_x, e["y"], r_pd + " pin1")
        sch.wire(e["x"], e["y"], pd_x + 7.62, e["y"])
        sch.junction(pd_x, e["y"])
        sch.label(out_net, pd_x + 7.62, e["y"], 0)
        sch.pwr(pd["2"], "GND", 5.08)

    col1, col2 = 139.70, 254.00
    # Column 1: the four rev 0.4 U1 channels.
    u11 = opto("U11", col1, 248.92)
    high_side(u11, "GPIO26", "PWM_OUT", "R3", "R4", None)
    u12 = opto("U12", col1, 271.78)
    sense(u12, "R5", "PWM_IN", "R6", "GPIO27")
    u13 = opto("U13", col1, 294.64)
    sense(u13, "R7", "EN_IN", "R8", "GPIO33")
    # Tank. 20k series, 10k from the LED anode to GND, so a dry (~1.8 V) node keeps the LED off.
    u14 = opto("U14", col1, 317.50)
    a = u14["1"]
    r9 = r_horiz("R9", "20k", a["x"] - 15.24, a["y"], ref_dy=-1.27, val_dy=1.27)
    sch.hwire(r9["2"], a)
    sch.wire(r9["1"]["x"], r9["1"]["y"], r9["1"]["x"] - 5.08, r9["1"]["y"])
    sch.label("TANK", r9["1"]["x"] - 5.08, r9["1"]["y"], 180)
    shunt_x = grid(a["x"] - 3.81)
    sch.junction(shunt_x, a["y"])
    r10 = r_vert("R10", "10k", shunt_x, a["y"] + 12.70, ref_dx=-7.62, ref_dy=-1.27)
    sch.wire(shunt_x, a["y"], r10["1"]["x"], r10["1"]["y"])
    sch.pwr(r10["2"], "GND", 2.54)
    k_gnd(u14)
    c, e = u14["4"], u14["3"]
    r11 = r_horiz("R11", "220k", c["x"] + 15.24, c["y"], ref_dy=-1.27, val_dy=1.27)
    sch.hwire(c, r11["1"])
    sch.label("GPIO34", c["x"] + 2.54, c["y"], 0)
    sch.pwr(r11["2"], "+3V3", 5.08)
    sch.pwr(e, "GND", 5.08)
    cx = grid(c["x"] + 7.62)
    sch.junction(cx, c["y"])
    c11 = P(sch.place(
        "Device:C", "C11", "100nF", cx, c["y"] - 3.81, rot=0,
        footprint=fp_c, ref_dx=2.54, ref_dy=-6.35, val_dx=2.54, val_dy=-8.89, extra_props=lc(LCSC["C100n"]),
    ))
    # C11 hangs above the collector line: pin 2 lands on it, pin 1 goes to GND above.
    landed(c11["2"], cx, c["y"], "C11 pin2")
    sch.wire(c11["1"]["x"], c11["1"]["y"], c11["1"]["x"], c11["1"]["y"] - 2.54)
    sch.place(
        "power:GND", "#PWR90", "GND", c11["1"]["x"], c11["1"]["y"] - 2.54, rot=180,
        hide_ref=True, hide_value=True, ref_dy=2.54, val_dy=3.81,
    )

    # Column 2: rev 0.4 U5 and U2.
    u15 = opto("U15", col2, 248.92)
    high_side(u15, "GPIO25", "EN_OUT", "R12", "R13", "R14")
    u16 = opto("U16", col2, 276.86)
    sense(u16, "R15", "LIGHT_IN", "R16", "GPIO32")
    u17 = opto("U17", col2, 299.72)
    high_side(u17, "GPIO4", "LIGHT_OUT", "R17", "R18", "R19")

    sch.box(10.16, 25.40, 290.83, 108.00)
    sch.box(10.16, 111.76, 210.82, 212.09)
    sch.box(10.16, 215.90, 304.80, 340.36)

    OUT.mkdir(parents=True, exist_ok=True)
    sch_path = OUT / f"{PROJECT}.kicad_sch"
    sch_path.write_text(sch.dump())
    print("wrote", sch_path)


if __name__ == "__main__":
    main()
