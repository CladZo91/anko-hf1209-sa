#!/usr/bin/env python3
"""Generate the humidifier ESP control-board schematic for KiCad 10."""

import os
import uuid
from pathlib import Path

# The flatpak runtime hash moves. KICAD10_SYMBOL_DIR is set by the launch command.
SYM = Path(os.environ.get("KICAD10_SYMBOL_DIR", "/app/extensions/Library/Symbols/symbols"))
OUT = Path(__file__).resolve().parent / "humidifier-esp"
PROJECT = "humidifier-esp"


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
                '\t\t(rev "0.4")',
                '\t\t(company "Humidifier")',
                '\t\t(comment 1 "Schematic for the PCBWay board.")',
                '\t\t(comment 2 "8-pin JST harness. PS2501-1, PS2501-2, and PS2501-4. Mains wires solder to holes.")',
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

def main():
    sch = Sch()
    sch.load("Device.kicad_sym", "R", "Device:R")
    sch.load("Device.kicad_sym", "C", "Device:C")
    sch.load("Device.kicad_sym", "C_Polarized", "Device:C_Polarized")
    sch.load("Device.kicad_sym", "Fuse", "Device:Fuse")
    sch.load("Device.kicad_sym", "Varistor", "Device:Varistor")
    sch.load("Connector_Generic.kicad_sym", "Conn_01x01", "Connector_Generic:Conn_01x01")
    sch.load("Connector_Generic.kicad_sym", "Conn_01x04", "Connector_Generic:Conn_01x04")
    sch.load("Regulator_Linear.kicad_sym", "AP1117-15", "Regulator_Linear:AP1117-15")
    sch.load("RF_Module.kicad_sym", "ESP32-WROOM-32", "RF_Module:ESP32-WROOM-32")
    sch.load("Connector_Generic.kicad_sym", "Conn_01x08", "Connector_Generic:Conn_01x08")
    sch.load("Converter_ACDC.kicad_sym", "HLK-PM01", "Converter_ACDC:HLK-PM01")
    # The mains lead is two-wire (live and neutral). There is no earth hole,
    # so no protective-earth symbol either.
    for name in ("GND", "+5V", "+3V3", "PWR_FLAG"):
        sch.load("power.kicad_sym", name, f"power:{name}")
    opto_specs = (
        (
            "PS2501-4",
            4,
            "Package_DIP:DIP-16_W7.62mm",
            "Isocom PS2501-4 quad optocoupler, DIP-16. Do not ground pin 15.",
        ),
        (
            "PS2501-2",
            2,
            "Package_DIP:DIP-8_W7.62mm",
            "Isocom PS2501-2 dual optocoupler, DIP-8. Do not ground pin 5.",
        ),
        (
            "PS2501-1",
            1,
            "Package_DIP:DIP-4_W7.62mm",
            "Isocom PS2501-1 single optocoupler, DIP-4. Do not ground pin 3.",
        ),
    )
    opto_libs = []
    for name, channels, footprint, description in opto_specs:
        body = ps2501_symbol(name, channels, footprint, description)
        embedded = body.replace(f'(symbol "{name}"', f'(symbol "humidifier:{name}"', 1)
        pins = pins_by_unit(embedded)
        unit = f"{name}_1_1"
        if len(pins.get(unit, [])) != channels * 4:
            raise SystemExit(f"{name} pin count: { {k: len(v) for k, v in pins.items()} }")
        sch.bodies[f"humidifier:{name}"] = pins
        sch.add_lib(embedded)
        opto_libs.append(body)
    lib_path = OUT / "libs" / "humidifier.kicad_sym"
    lib_path.parent.mkdir(parents=True, exist_ok=True)

    def indent_symbol(body):
        return "\t" + body.replace("\n", "\n\t")

    lib_path.write_text(
        "(kicad_symbol_lib\n"
        "\t(version 20211014)\n"
        "\t(generator \"build_schematic\")\n"
        + "".join(indent_symbol(body) + "\n" for body in opto_libs)
        + ")\n"
    )

    fp_r = "Resistor_SMD:R_0805_2012Metric"
    fp_c = "Capacitor_SMD:C_0805_2012Metric"
    fp_bulk = "Capacitor_THT:CP_Radial_D8.0mm_P3.50mm"
    fp_elec = "Capacitor_THT:CP_Radial_D5.0mm_P2.50mm"
    # Soldered radial TE5/TR5. Littelfuse 3721100 is 1 A 250 V time-lag.
    # Pitch 5.08 mm, 1.0 mm drills. Much shorter than the vertical 5x20 holder.
    fp_fuse = "Fuse:Fuse_Littelfuse_372_D8.50mm"
    fp_dip16 = "Package_DIP:DIP-16_W7.62mm"
    fp_sot = "Package_TO_SOT_SMD:SOT-223-3_TabPin2"
    fp_hdr4 = "Connector_PinHeader_2.54mm:PinHeader_1x04_P2.54mm_Vertical"
    fp_hole = "Connector_Wire:SolderWire-1.5sqmm_1x01_D1.7mm_OD3mm"
    fp_jst8 = "Connector_JST:JST_XH_B8B-XH-A_1x08_P2.50mm_Vertical"
    fp_hlk = "Converter_ACDC:Converter_ACDC_Hi-Link_HLK-PMxx"
    # 10D561K is a 10 mm disc, 12.5 mm max, 5.6 mm thick, 7.5 mm lead pitch.
    fp_mov = "Varistor:RV_Disc_D12mm_W6.1mm_P7.5mm"

    def landed(pin, x, y, what):
        if abs(pin["x"] - x) > 0.02 or abs(pin["y"] - y) > 0.02:
            raise SystemExit(f"{what} at {(pin['x'], pin['y'])} wanted {(x, y)}")

    def r_horiz(ref, value, left_x, y, dnp=False, ref_dy=-3.81, val_dy=3.81):
        pins = P(sch.place(
            "Device:R", ref, value, left_x + 3.81, y, rot=90,
            footprint=fp_r, dnp=dnp, ref_dy=ref_dy, val_dy=val_dy,
        ))
        landed(pins["1"], left_x, y, ref + " pin1")
        landed(pins["2"], left_x + 7.62, y, ref + " pin2")
        return pins

    def r_vert(ref, value, x, bottom_y, dnp=False, ref_dx=0, ref_dy=-6.35):
        pins = P(sch.place(
            "Device:R", ref, value, x, bottom_y - 3.81,
            footprint=fp_r, dnp=dnp, ref_dx=ref_dx, ref_dy=ref_dy, val_dy=6.35,
        ))
        landed(pins["2"], x, bottom_y, ref + " pin2")
        return pins

    def cap_from_rail(ref, value, x, rail_y, footprint, polarized=False):
        lib = "Device:C_Polarized" if polarized else "Device:C"
        pins = P(sch.place(
            lib, ref, value, grid(x), rail_y + 3.81,
            footprint=footprint, ref_dy=-6.35, val_dy=6.35,
        ))
        landed(pins["1"], grid(x), rail_y, ref + " pin1")
        return pins

    # --- 1. Mains, HLK-PM01, 5 V, 3.3 V --------------------------------
    sch.text("1   Mains tap, HLK-PM01, 5 V and 3.3 V", 12.70, 27.94, size=2.54)
    sch.text(
        "H1 and H2 are holes for the two-wire mains lead, soldered straight to the board. Top hole is neutral, bottom is live.\n"
        "There is no earth connection. This board does not feed the humidifier supply.\n"
        "F1 is 1 A 250 V slow, a soldered radial fuse in the live lead only. RV1 is 10D561K on a 12 mm disc footprint, 7.5 mm pitch.\n"
        "PS1 is HLK-PM01. Its footprint is Converter_ACDC_Hi-Link_HLK-PMxx. Pad 1 is the fused live pad and pad 2 is neutral.\n"
        "On that footprint the AC pads are 5.0 mm apart, the DC pads are 15 mm apart, and the two rows are 29.08 mm apart.\n"
        "C1 is 220 uF 16 V. The X2 capacitor and common-mode choke are for certification only and are not fitted.",
        12.70,
        33.02,
    )

    def hole(ref, value, y):
        pins = P(sch.place(
            "Connector_Generic:Conn_01x01", ref, value,
            33.02, y, rot=180, footprint=fp_hole, ref_dy=-3.81, val_dy=3.81,
        ))
        landed(pins["1"], 38.10, y, ref)
        return pins["1"]

    neutral = hole("H2", "NEUTRAL", 58.42)
    live = hole("H1", "LIVE", 66.04)

    def power_flag(x, y, rot=0):
        sch.pwr_n += 1
        # The driving pin lives on library unit 0. A downward flag keeps its body off the rail above.
        ref_dy = 5.08 if rot == 180 else -2.54
        sch.place(
            "power:PWR_FLAG", f"#FLG{sch.pwr_n:02d}", "PWR_FLAG",
            x, y, unit=0, rot=rot, hide_ref=True, hide_value=True,
            in_bom=False, on_board=False, ref_dy=ref_dy, val_dy=-3.81,
        )

    n_rail = neutral["y"]
    l_y = live["y"]
    n_jog_x = neutral["x"] + 7.62
    sch.wire(neutral["x"], neutral["y"], n_jog_x, neutral["y"])
    sch.junction(n_jog_x, neutral["y"])
    sch.wire(n_jog_x, neutral["y"], n_jog_x, neutral["y"] - 5.08)
    power_flag(n_jog_x, neutral["y"] - 5.08)
    f_pin1_x = live["x"] + 27.94
    f1 = P(sch.place(
        "Device:Fuse", "F1", "1A 250V slow",
        f_pin1_x + 3.81, l_y, rot=90, footprint=fp_fuse,
        ref_dy=-3.81, val_dy=3.81, hide_value=True,
    ))
    landed(f1["1"], f_pin1_x, l_y, "F1 pin1")
    # The fuse symbol is horizontal, and KiCad draws its value along that rotation.
    sch.text("1A 250V slow", f_pin1_x, l_y + 7.62)
    sch.wire(live["x"], l_y, f1["1"]["x"], l_y)
    # The fuse splits the live wire into two nets. The flag has to sit on the
    # fused side, the same net as HLK pin 1. It points down, clear of neutral.
    flag_x = f1["2"]["x"] + 7.62
    sch.junction(flag_x, l_y)
    sch.wire(flag_x, l_y, flag_x, l_y + 5.08)
    power_flag(flag_x, l_y + 5.08, rot=180)

    mov_x = f1["2"]["x"] + 15.24
    mov = P(sch.place(
        "Device:Varistor", "RV1", "10D561K", mov_x, l_y - 3.81,
        footprint=fp_mov, ref_dy=-6.35, val_dy=6.35,
    ))
    landed(mov["2"], mov_x, l_y, "RV1 pin2")
    landed(mov["1"], mov_x, n_rail, "RV1 pin1")
    sch.hwire(f1["2"], mov["2"])
    sch.wire(n_jog_x, n_rail, mov["1"]["x"], n_rail)
    sch.junction(n_jog_x, n_rail)
    sch.junction(mov["2"]["x"], l_y)
    sch.junction(mov["1"]["x"], n_rail)

    hlk_pin_x = mov_x + 22.86
    # Official symbol: pin 1 AC/L, pin 2 AC/N, pin 3 -Vout, pin 4 +Vout.
    # Rot 0 puts pin 1 at (origin_x - 10.16, origin_y - 2.54).
    hlk = P(sch.place(
        "Converter_ACDC:HLK-PM01", "PS1", "HLK-PM01",
        hlk_pin_x + 10.16, l_y + 2.54,
        footprint=fp_hlk, ref_dy=-8.89, val_dy=8.89,
    ))
    landed(hlk["1"], hlk_pin_x, l_y, "HLK pin1")
    landed(hlk["2"], hlk_pin_x, l_y + 5.08, "HLK pin2")
    sch.hwire(mov["2"], hlk["1"])
    n_drop_x = hlk["2"]["x"] - 5.08
    sch.wire(mov["1"]["x"], n_rail, n_drop_x, n_rail)
    sch.wire(n_drop_x, n_rail, n_drop_x, hlk["2"]["y"])
    sch.wire(n_drop_x, hlk["2"]["y"], hlk["2"]["x"], hlk["2"]["y"])
    sch.junction(n_drop_x, n_rail)

    plus, minus = hlk["4"], hlk["3"]
    c1 = cap_from_rail("C1", "220uF 16V", plus["x"] + 17.78, plus["y"], fp_bulk, polarized=True)
    c2 = cap_from_rail("C2", "100nF", plus["x"] + 30.48, plus["y"], fp_c)
    sch.hwire(plus, c1["1"])
    sch.hwire(c1["1"], c2["1"])
    sch.junction(c1["1"]["x"], plus["y"])
    gnd_y = c1["2"]["y"]
    sch.wire(c1["2"]["x"], gnd_y, c2["2"]["x"], gnd_y)
    gnd_sym_x = c2["2"]["x"] + 7.62
    sch.wire(c2["2"]["x"], gnd_y, gnd_sym_x, gnd_y)
    sch.power("GND", gnd_sym_x, gnd_y)
    sch.junction(c2["2"]["x"], gnd_y)

    sch.wire(minus["x"], minus["y"], minus["x"] + 5.08, minus["y"])
    sch.wire(minus["x"] + 5.08, minus["y"], minus["x"] + 5.08, minus["y"] - 7.62)
    sch.power("GND", minus["x"] + 5.08, minus["y"] - 7.62)

    five_x = c2["1"]["x"] + 7.62
    sch.wire(c2["1"]["x"], plus["y"], five_x, plus["y"])
    sch.wire(five_x, plus["y"], five_x, plus["y"] - 5.08)
    sch.power("+5V", five_x, plus["y"] - 5.08)
    sch.junction(five_x, plus["y"])

    reg = P(sch.place(
        "Regulator_Linear:AP1117-15", "U3", "AMS1117-3.3",
        five_x + 25.40, plus["y"], footprint=fp_sot, ref_dy=-5.08, val_dy=12.70,
    ))
    sch.hwire(pt(five_x, plus["y"]), reg["3"])
    c3x = grid((c2["1"]["x"] + reg["3"]["x"]) / 2)
    c3 = cap_from_rail("C3", "10uF 16V", c3x, plus["y"], fp_elec, polarized=True)
    sch.junction(c3["1"]["x"], plus["y"])
    sch.vwire(c3["2"], pt(c3["2"]["x"], gnd_y))
    sch.junction(c3["2"]["x"], gnd_y)
    sch.wire(gnd_sym_x, gnd_y, reg["1"]["x"], gnd_y)
    sch.vwire(reg["1"], pt(reg["1"]["x"], gnd_y))
    sch.junction(reg["1"]["x"], gnd_y)

    c4 = cap_from_rail("C4", "22uF 16V", reg["2"]["x"] + 15.24, plus["y"], fp_elec, polarized=True)
    c5 = cap_from_rail("C5", "100nF", reg["2"]["x"] + 27.94, plus["y"], fp_c)
    sch.hwire(reg["2"], c4["1"])
    sch.hwire(c4["1"], c5["1"])
    sch.junction(c4["1"]["x"], plus["y"])
    sch.wire(c4["2"]["x"], gnd_y, c5["2"]["x"] + 7.62, gnd_y)
    sch.junction(c4["2"]["x"], gnd_y)
    sch.junction(c5["2"]["x"], gnd_y)
    sch.power("GND", c5["2"]["x"] + 7.62, gnd_y)
    v33_x = c5["1"]["x"] + 7.62
    sch.wire(c5["1"]["x"], plus["y"], v33_x, plus["y"])
    sch.wire(v33_x, plus["y"], v33_x, plus["y"] - 5.08)
    sch.power("+3V3", v33_x, plus["y"] - 5.08)
    sch.junction(v33_x, plus["y"])

    # --- 2. ESP32 -------------------------------------------------------
    sch.text("2   ESP32-WROOM-32", 12.70, 114.30, size=2.54)
    sch.text(
        "R1 and R2 strap EN and IO0 to 3.3 V. J2 pin 1 GND, pin 2 EN, pin 3 TXD0, pin 4 RXD0.\n"
        "GPIO25 drives the fan. GPIO4 drives the light. GPIO32 senses the light button. Unused pins are not connected.",
        12.70,
        119.38,
    )
    esp_x, esp_y = 127.00, 165.10
    esp = P(sch.place(
        "RF_Module:ESP32-WROOM-32", "U4", "ESP32-WROOM-32",
        esp_x, esp_y, footprint="RF_Module:ESP32-WROOM-32", ref_dy=-40.64, val_dy=43.18,
    ))
    sch.pwr(esp["2"], "+3V3", 7.62)
    sch.pwr(esp["1"], "GND", 7.62)
    for num, name in (
        ("6", "GPIO34"), ("8", "GPIO32"), ("9", "GPIO33"), ("10", "GPIO25"),
        ("11", "GPIO26"), ("12", "GPIO27"), ("26", "GPIO4"),
        ("34", "RXD0"), ("35", "TXD0"),
    ):
        sch.net(esp[num], name, 15.24)

    en = esp["3"]
    j2 = P(sch.place(
        "Connector_Generic:Conn_01x04", "J2", "PROG",
        en["x"] - 30.48, en["y"], rot=180, footprint=fp_hdr4, ref_dy=-12.70, val_dy=10.16,
    ))
    landed(j2["2"], en["x"] - 25.40, en["y"], "J2 pin2")
    sch.hwire(j2["2"], en)
    pull_x = grid((j2["2"]["x"] + en["x"]) / 2)
    sch.junction(pull_x, en["y"])
    r1 = r_vert("R1", "10k", pull_x, en["y"] - 5.08)
    sch.wire(pull_x, en["y"], r1["2"]["x"], r1["2"]["y"])
    sch.pwr(r1["1"], "+3V3", 5.08)
    sch.pwr(j2["1"], "GND", 5.08)
    for num, name in (("3", "TXD0"), ("4", "RXD0")):
        end = sch.stub(j2[num], 10.16)
        sch.label(name, end["x"], end["y"], end["angle"])

    io0 = esp["25"]
    sch.stub(io0, 6.35)
    sch.junction(io0["x"] + 6.35, io0["y"])
    r2 = r_vert("R2", "10k", io0["x"] + 6.35, io0["y"] - 5.08)
    sch.wire(io0["x"] + 6.35, io0["y"], r2["2"]["x"], r2["2"]["y"])
    sch.pwr(r2["1"], "+3V3", 5.08)

    used = {"1", "2", "3", "6", "8", "9", "10", "11", "12", "15", "25", "26", "34", "35", "38", "39"}
    for num, pin in esp.items():
        if num not in used:
            sch.noconnect(pin["x"], pin["y"])

    # --- 3. Optocouplers and the 8-pin harness ------------------------
    sch.text("3   PS2501-4, PS2501-2, PS2501-1, and the harness", 12.70, 218.44, size=2.54)
    sch.text(
        "J3 is one JST XH 8-pin header. On this symbol pin 1 is the bottom pin.\n"
        "1 Black, control ground. 2 Yellow, tank. 3 White, enable input. 4 Orange, enable output.\n"
        "5 Green, PWM input. 6 Blue, PWM output is U1 pin 15 only. Do not ground pin 15.\n"
        "7 Brown, light input. 8 Black-brown, light output. Do not ground U5 pin 3 or U2 pin 5.\n"
        "U1 is the quad. U2 is the dual light opto. U5 is the single fan-enable opto. Enable pins are not joined.",
        12.70,
        223.52,
    )

    # Rot 180 faces the harness pins right. Library Y then runs down the page, so pin 1 is the bottom pin.
    j3 = P(sch.place(
        "Connector_Generic:Conn_01x08", "J3", "HARNESS",
        25.40, 259.08, rot=180, footprint=fp_jst8,
        ref_dx=-2.54, ref_dy=-16.51, val_dx=-2.54, val_dy=12.70,
    ))
    for num, y in (
        ("8", 248.92), ("7", 251.46), ("6", 254.00), ("5", 256.54),
        ("4", 259.08), ("3", 261.62), ("2", 264.16), ("1", 266.70),
    ):
        landed(j3[num], 30.48, y, "J3 pin " + num)

    ox, oy = 165.10, 256.54
    u1 = P(sch.place(
        "humidifier:PS2501-4", "U1", "PS2501-4",
        ox, oy, footprint=fp_dip16, ref_dy=-12.70, val_dy=38.10,
    ))
    for num, lib_y in (
        ("1", 0.0), ("2", -2.54), ("3", -7.62), ("4", -10.16),
        ("5", -15.24), ("6", -17.78), ("7", -22.86), ("8", -25.40),
    ):
        landed(u1[num], ox - 12.70, oy - lib_y, "U1 pin " + num)
    for num, lib_y in (
        ("16", 0.0), ("15", -2.54), ("14", -7.62), ("13", -10.16),
        ("12", -15.24), ("11", -17.78), ("10", -22.86), ("9", -25.40),
    ):
        landed(u1[num], ox + 12.70, oy - lib_y, "U1 pin " + num)

    def led_resistor(ref, value, anode):
        resistor = r_horiz(
            ref, value, anode["x"] - 15.24, anode["y"], ref_dy=-1.27, val_dy=1.27,
        )
        sch.hwire(resistor["2"], anode)
        return resistor

    def sense_right(collector, emitter, ref, net):
        pull = r_horiz(
            ref, "10k", collector["x"] + 15.24, collector["y"], ref_dy=-1.27, val_dy=1.27,
        )
        sch.hwire(collector, pull["1"])
        sch.label(net, collector["x"] + 2.54, collector["y"], 0)
        sch.pwr(pull["2"], "+3V3", 5.08)
        sch.pwr(emitter, "GND", 5.08)

    def high_side(anode, cathode, collector, emitter, gpio, out_net, r_led, r_src, r_pd):
        """ESP 5 V sources the emitter. The emitter is not grounded."""
        led = led_resistor(r_led, "330", anode)
        sch.wire(led["1"]["x"], led["1"]["y"], led["1"]["x"] - 10.16, led["1"]["y"])
        sch.label(gpio, led["1"]["x"] - 10.16, led["1"]["y"], 180)
        sch.pwr(cathode, "GND", 5.08)
        src = r_horiz(r_src, "1k", collector["x"], collector["y"], ref_dy=-1.27, val_dy=1.27)
        sch.hwire(collector, src["1"])
        sch.pwr(src["2"], "+5V", 5.08)
        pd_x = grid(emitter["x"] + 7.62)
        pd = r_vert(r_pd, "10k", pd_x, emitter["y"] + 7.62, ref_dx=5.08, ref_dy=-1.27)
        landed(pd["1"], pd_x, emitter["y"], r_pd + " pin1")
        sch.wire(emitter["x"], emitter["y"], pd_x + 7.62, emitter["y"])
        sch.junction(pd_x, emitter["y"])
        sch.label(out_net, pd_x + 7.62, emitter["y"], 0)
        sch.pwr(pd["2"], "GND", 5.08)

    def harness_to(pin, lane_x, dest):
        sch.wire(pin["x"], pin["y"], lane_x, pin["y"])
        sch.wire(lane_x, pin["y"], lane_x, dest["y"])
        sch.wire(lane_x, dest["y"], dest["x"], dest["y"])

    # Channel 1 mist. GPIO26 into pin 1. Pin 16 to 5 V. Pin 15 is PWM output only.
    r3 = led_resistor("R3", "330", u1["1"])
    sch.wire(r3["1"]["x"], r3["1"]["y"], r3["1"]["x"] - 10.16, r3["1"]["y"])
    sch.label("GPIO26", r3["1"]["x"] - 10.16, r3["1"]["y"], 180)
    sch.pwr(u1["2"], "GND", 5.08)
    r4 = r_horiz("R4", "1k", u1["16"]["x"], u1["16"]["y"], ref_dy=-1.27, val_dy=1.27)
    sch.hwire(u1["16"], r4["1"])
    sch.pwr(r4["2"], "+5V", 5.08)
    sch.wire(u1["15"]["x"], u1["15"]["y"], u1["15"]["x"] + 15.24, u1["15"]["y"])
    sch.label("PWM_OUT", u1["15"]["x"] + 15.24, u1["15"]["y"], 0)

    # Three harness wires, top source to bottom source: pin 5, pin 3, pin 2.
    # Lanes run right to left in that same order so a lower horizontal stops
    # before the vertical of the signal above it.
    r5 = led_resistor("R5", "330", u1["3"])
    harness_to(j3["5"], 106.68, r5["1"])
    sch.label("PWM_IN", j3["5"]["x"] + 2.54, j3["5"]["y"], 0)
    sch.pwr(u1["4"], "GND", 5.08)
    sense_right(u1["14"], u1["13"], "R6", "GPIO27")

    # Channel 3, white enable input, MCU side of the future cut.
    r7 = led_resistor("R7", "330", u1["5"])
    harness_to(j3["3"], 96.52, r7["1"])
    sch.label("EN_IN", j3["3"]["x"] + 2.54, j3["3"]["y"], 0)
    sch.pwr(u1["6"], "GND", 5.08)
    sense_right(u1["12"], u1["11"], "R8", "GPIO33")

    # Channel 4 tank, yellow. 20k in series, 10k from the LED anode node to GND.
    r9 = led_resistor("R9", "20k", u1["7"])
    harness_to(j3["2"], 76.20, r9["1"])
    sch.label("TANK", j3["2"]["x"] + 2.54, j3["2"]["y"], 0)
    shunt_x = grid((r9["2"]["x"] + u1["7"]["x"]) / 2)
    sch.junction(shunt_x, u1["7"]["y"])
    r10 = r_vert("R10", "10k", shunt_x, u1["7"]["y"] + 12.70, ref_dx=5.08, ref_dy=-1.27)
    sch.wire(shunt_x, u1["7"]["y"], r10["1"]["x"], r10["1"]["y"])
    sch.pwr(r10["2"], "GND", 5.08)
    # Pin 8 sits under the shunt tap, so its ground drops past that resistor.
    sch.wire(u1["8"]["x"], u1["8"]["y"], u1["8"]["x"], u1["8"]["y"] + 25.40)
    sch.power("GND", u1["8"]["x"], u1["8"]["y"] + 25.40)
    sense_right(u1["10"], u1["9"], "R11", "GPIO34")

    # Pin 1 black is control ground. The other harness pins are labeled.
    sch.wire(j3["1"]["x"], j3["1"]["y"], j3["1"]["x"], j3["1"]["y"] + 10.16)
    sch.power("GND", j3["1"]["x"], j3["1"]["y"] + 10.16)
    for num, net in (
        ("8", "LIGHT_OUT"), ("7", "LIGHT_IN"), ("6", "PWM_OUT"), ("4", "EN_OUT"),
    ):
        sch.wire(j3[num]["x"], j3[num]["y"], j3[num]["x"] + 7.62, j3[num]["y"])
        sch.label(net, j3[num]["x"] + 7.62, j3[num]["y"], 0)

    # U5, one PS2501-1. GPIO25 sources the orange enable wire.
    u5 = P(sch.place(
        "humidifier:PS2501-1", "U5", "PS2501-1",
        292.10, 248.92, footprint="Package_DIP:DIP-4_W7.62mm",
        ref_dy=-7.62, val_dy=12.70,
    ))
    high_side(u5["1"], u5["2"], u5["4"], u5["3"], "GPIO25", "EN_OUT", "R12", "R13", "R14")

    # U2, one PS2501-2. Channel 1 senses the brown light wire. Channel 2 sources the black-brown wire.
    u2 = P(sch.place(
        "humidifier:PS2501-2", "U2", "PS2501-2",
        292.10, 292.10, footprint="Package_DIP:DIP-8_W7.62mm",
        ref_dy=-7.62, val_dy=22.86,
    ))
    r15 = led_resistor("R15", "330", u2["1"])
    sch.wire(r15["1"]["x"], r15["1"]["y"], r15["1"]["x"] - 10.16, r15["1"]["y"])
    sch.label("LIGHT_IN", r15["1"]["x"] - 10.16, r15["1"]["y"], 180)
    sch.pwr(u2["2"], "GND", 5.08)
    sense_right(u2["8"], u2["7"], "R16", "GPIO32")
    high_side(u2["3"], u2["4"], u2["6"], u2["5"], "GPIO4", "LIGHT_OUT", "R17", "R18", "R19")

    sch.box(10.16, 25.40, 355.60, 108.00)
    sch.box(10.16, 111.76, 210.82, 212.09)
    sch.box(10.16, 215.90, 400.05, 340.36)

    OUT.mkdir(parents=True, exist_ok=True)
    sch_path = OUT / "humidifier-esp.kicad_sch"
    sch_path.write_text(sch.dump())
    print("wrote", sch_path)


if __name__ == "__main__":
    main()
