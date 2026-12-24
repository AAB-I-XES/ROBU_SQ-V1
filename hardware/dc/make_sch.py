#!/usr/bin/env python3
"""Writes carrier.kicad_sch (KiCad 7) from the parts and nets in carrier.kicad_pcb.  /usr/bin/python3 make_sch.py"""
import uuid
import pcbnew


def uid():
    return str(uuid.uuid4())


board = pcbnew.LoadBoard("carrier.kicad_pcb")
parts = {}
for f in board.GetFootprints():
    ref = f.GetReference()
    if not ref.startswith("H"):                      # mounting holes are board-only
        pins = {int(p.GetNumber()): p.GetNetname() for p in f.Pads() if p.GetNumber()}
        parts[ref] = (f.GetValue(), str(f.GetFPID().GetUniStringLibId()), pins)

FONT = "(effects (font (size 1.27 1.27)))"
libs, items, root = [], [], uid()
# columns of parts on an A3 sheet: (x, [refs])
names = sorted(parts, key=lambda r: (r.rstrip("0123456789"), int(r.lstrip("JRCUQDTP") or 0)))
columns, col, height = [], [], 0
for r in names:
    need = 2.54 * max(parts[r][2]) + 10.16
    if height + need > 240:
        columns.append(col); col, height = [], 0
    col.append(r); height += need
columns = [(50 + 60 * i, c) for i, c in enumerate(columns + [col])]

for x, refs in columns:
    y = 30.48
    x = round(x / 2.54) * 2.54
    for ref in refs:
        value, fp, pins = parts[ref]
        n, sym = max(pins), f"carrier:{ref}"
        body = [f'(rectangle (start 0 1.27) (end 10.16 {-2.54 * (n - 1) - 1.27:.2f}) (stroke (width 0.254)) (fill (type background)))']
        for i in range(1, n + 1):
            body.append(f'(pin passive line (at -2.54 {-2.54 * (i - 1):.2f} 0) (length 2.54) '
                        f'(name "{i}" {FONT}) (number "{i}" {FONT}))')
        libs.append(f'(symbol "{sym}" (pin_names hide) (in_bom yes) (on_board yes)\n'
                    f' (property "Reference" "{ref}" (at 0 3.81 0) {FONT})\n (property "Value" "{value}" (at 0 6.35 0) {FONT})\n'
                    f' (symbol "{ref}_1_1" {" ".join(body)}))')
        pin_ids = " ".join(f'(pin "{i}" (uuid {uid()}))' for i in range(1, n + 1))
        items.append(f'(symbol (lib_id "{sym}") (at {x:.2f} {y:.2f} 0) (unit 1) (in_bom yes) (on_board yes) (uuid {uid()})\n'
                     f' (property "Reference" "{ref}" (at {x:.2f} {y - 5.08:.2f} 0) (effects (font (size 1.27 1.27)) (justify left)))\n'
                     f' (property "Value" "{value}" (at {x:.2f} {y - 2.54:.2f} 0) (effects (font (size 1.27 1.27)) (justify left)))\n'
                     f' (property "Footprint" "{fp}" (at {x:.2f} {y:.2f} 0) (effects (font (size 1.27 1.27)) hide))\n'
                     f' {pin_ids}\n (instances (project "carrier" (path "/{root}" (reference "{ref}") (unit 1)))))')
        for i in range(1, n + 1):
            px, py, net = x - 2.54, y + 2.54 * (i - 1), pins.get(i, "")
            if net:
                items.append(f'(global_label "{net}" (shape passive) (at {px:.2f} {py:.2f} 180) '
                             f'(effects (font (size 1.27 1.27)) (justify right)) (uuid {uid()}))')
            else:
                items.append(f'(no_connect (at {px:.2f} {py:.2f}) (uuid {uid()}))')
        y += 2.54 * n + 10.16
    assert y < 290, "column too tall"

open("carrier.kicad_sch", "w").write(
    f'(kicad_sch (version 20230121) (generator eeschema)\n(uuid {root})\n(paper "A3")\n'
    f'(title_block (title "wheeled-biped DC carrier") (rev "1"))\n(lib_symbols\n' + "\n".join(libs) + ")\n"
    + "\n".join(items) + '\n(sheet_instances (path "/" (page "1"))))\n')
