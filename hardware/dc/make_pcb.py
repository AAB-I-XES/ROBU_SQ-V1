#!/usr/bin/env python3
"""Builds carrier.kicad_pcb (KiCad 7): places parts, autoroutes, adds ground planes.  python3 make_pcb.py"""
import heapq, math
import pcbnew
from pcbnew import FromMM as mm, ToMM, VECTOR2I

W, H, GRID, CLEAR = 110.0, 85.0, 0.25, 0.22
LIB = "/usr/share/kicad/footprints/"
board = pcbnew.BOARD()
nets = {}


def V(x, y):
    return VECTOR2I(mm(x), mm(y))


def net(name):
    if name not in nets:
        nets[name] = pcbnew.NETINFO_ITEM(board, name)
        board.Add(nets[name])
    return nets[name]


def part(ref, value, lib, fp, x, y, pins, rot=0):
    f = pcbnew.FootprintLoad(LIB + lib + ".pretty", fp)
    board.Add(f)
    f.SetReference(ref); f.SetValue(value)
    f.SetOrientationDegrees(rot); f.SetPosition(V(x, y))
    for p in f.Pads():
        n = pins.get(p.GetNumber())
        if n:
            p.SetNet(net(n))
    return f


def text(s, x, y, size=1.0):
    t = pcbnew.PCB_TEXT(board)
    t.SetText(s); t.SetPosition(V(x, y)); t.SetLayer(pcbnew.F_SilkS)
    t.SetTextSize(V(size, size)); t.SetTextThickness(mm(size * 0.15))
    board.Add(t)


SOCK, HDR = "Connector_PinSocket_2.54mm", "Connector_PinHeader_2.54mm"
TB = ("TerminalBlock_Phoenix", "TerminalBlock_Phoenix_MKDS-1,5-2-5.08_1x02_P5.08mm_Horizontal")
RES = ("Resistor_THT", "R_Axial_DIN0207_L6.3mm_D2.5mm_P10.16mm_Horizontal")
CER = ("Capacitor_THT", "C_Disc_D5.0mm_W2.5mm_P5.00mm")
ELC = ("Capacitor_THT", "CP_Radial_D8.0mm_P3.50mm")
DRV = ("Package_SO", "HTSOP-8-1EP_3.9x4.9mm_P1.27mm_EP2.4x3.2mm_ThermalVias")

right = {"1": "GND", "4": "VBAT_SNS", "21": "GND", "22": "GND"}
part("J1", "DevKit J1", SOCK, "PinSocket_1x22_P2.54mm_Vertical", 10, 14,
     {"1": "+3V3", "2": "+3V3", "4": "SERVO_L", "5": "SERVO_R", "7": "ESTOP_IO", "8": "ENC_LA", "9": "ENC_LB",
      "10": "ENC_RA", "11": "ENC_RB", "12": "SDA", "15": "SCL", "16": "ML_IN1", "17": "ML_IN2",
      "18": "MR_IN1", "19": "MR_IN2", "21": "+5V", "22": "GND"})
part("J2", "J3 0.9in", SOCK, "PinSocket_1x22_P2.54mm_Vertical", 32.86, 14, right)
part("J3", "J3 1.0in", SOCK, "PinSocket_1x22_P2.54mm_Vertical", 35.40, 14, right)

# IMU and logic supply
part("J4", "GY-521", SOCK, "PinSocket_1x08_P2.54mm_Vertical", 44, 44,
     {"1": "+3V3", "2": "GND", "3": "SCL", "4": "SDA"}, rot=90)
part("J5", "5V IN", *TB, 46, 10, {"1": "+5V_IN", "2": "GND"})
part("D1", "1N5819", "Diode_THT", "D_DO-41_SOD81_P10.16mm_Horizontal", 45, 22, {"1": "+5V", "2": "+5V_IN"})
part("C1", "100uF", *ELC, 45, 30, {"1": "+5V", "2": "GND"})

# battery input with reverse-polarity P-MOSFET, drivers
part("J6", "BATT 7-12V", *TB, 92, 10, {"1": "BATT_IN", "2": "GND"})
part("Q1", "IRF4905", "Package_TO_SOT_THT", "TO-220-3_Vertical", 84, 12, {"1": "GND", "2": "BATT_IN", "3": "VM"})
part("C2", "470uF 25V", "Capacitor_THT", "CP_Radial_D10.0mm_P5.00mm", 74, 20, {"1": "VM", "2": "GND"})
for side, y, ref, k in (("L", 34, "U1", 3), ("R", 56, "U2", 5)):
    s = "M" + side
    part(ref, "DRV8871", *DRV, 80, y, {"1": "GND", "2": s + "_IN2", "3": s + "_IN1", "4": s + "_ILIM",
                                     "5": "VM", "6": s + "_A", "7": "GND", "8": s + "_B", "9": "GND"})
    part(f"R{1 if side == 'L' else 2}", "30k", *RES, 66, y + 7, {"1": s + "_ILIM", "2": "GND"})
    part(f"C{k}", "100nF", *CER, 72, y - 6, {"1": "VM", "2": "GND"})
    part(f"C{k + 1}", "47uF 25V", *ELC, 87, y - 6, {"1": "VM", "2": "GND"})
    part("J7" if side == "L" else "J8", f"MOTOR {side}", *TB, 101, y - 1, {"1": s + "_B", "2": s + "_A"}, rot=270)
    part("J9" if side == "L" else "J10", f"ENC {side}", HDR, "PinHeader_1x04_P2.54mm_Vertical", 58, y - 6,
         {"1": "+3V3", "2": "GND", "3": f"ENC_{side}A", "4": f"ENC_{side}B"})

# servos on their own 6 V supply
part("J11", "SERVO 6V", *TB, 92, 76, {"1": "V_SERVO", "2": "GND"})
part("C7", "470uF 16V", "Capacitor_THT", "CP_Radial_D10.0mm_P5.00mm", 78, 73, {"1": "V_SERVO", "2": "GND"})
part("J12", "SERVO L", HDR, "PinHeader_1x03_P2.54mm_Vertical", 62, 72, {"1": "SERVO_L", "2": "V_SERVO", "3": "GND"})
part("J13", "SERVO R", HDR, "PinHeader_1x03_P2.54mm_Vertical", 69, 72, {"1": "SERVO_R", "2": "V_SERVO", "3": "GND"})

# stop switch and battery voltage sense
part("J14", "ESTOP NC", HDR, "PinHeader_1x02_P2.54mm_Vertical", 46, 74, {"1": "ESTOP_SW", "2": "GND"})
part("R3", "1k", *RES, 44, 68, {"1": "ESTOP_IO", "2": "ESTOP_SW"})
part("C8", "100nF", *CER, 44, 62, {"1": "ESTOP_IO", "2": "GND"})
part("R4", "100k", *RES, 58, 14, {"1": "VM", "2": "VBAT_SNS"})
part("R5", "22k", *RES, 58, 20, {"1": "VBAT_SNS", "2": "GND"})
for i, (x, y) in enumerate(((4, 4), (W - 4, 4), (4, H - 4), (W - 4, H - 4))):
    part(f"H{i + 1}", "M3", "MountingHole", "MountingHole_3.2mm_M3", x, y, {})

for f in board.GetFootprints():
    f.Value().SetVisible(False)
    if f.GetReference().startswith("H"):
        f.Reference().SetVisible(False)
for s, x, y in (("FRONT ^", 23, 8), ("5V + -", 48.5, 4), ("BATT + -", 94, 4), ("MOTOR L", 97, 27),
                ("MOTOR R", 97, 49), ("ENC 3V3 G A B", 58, 24), ("SERVO 6V + -", 94, 68), ("SERVO S V G", 66, 68),
                ("E-STOP", 47, 80), ("IMU VCC GND SCL SDA", 53, 40), ("biped DC carrier v1", 25, 80)):
    text(s, x, y)
for a, b in (((0, 0), (W, 0)), ((W, 0), (W, H)), ((W, H), (0, H)), ((0, H), (0, 0))):
    s = pcbnew.PCB_SHAPE(board)
    s.SetShape(pcbnew.SHAPE_T_SEGMENT); s.SetStart(V(*a)); s.SetEnd(V(*b))
    s.SetLayer(pcbnew.Edge_Cuts); s.SetWidth(mm(0.1)); board.Add(s)

# ---------------- grid autorouter (A*, two layers) ----------------
NX, NY = int(W / GRID) + 1, int(H / GRID) + 1
for f in board.GetFootprints():                 # keep thermal-via drills within standard fab limits
    for p in f.Pads():
        if p.HasHole() and 0 < ToMM(p.GetDrillSize().x) < 0.3:
            p.SetDrillSize(V(0.3, 0.3))
pads = []                                      # (net, x, y, half_w, half_h, layers)
for f in board.GetFootprints():
    for p in f.Pads():
        bb = p.GetBoundingBox()
        c = bb.GetCenter()
        th = p.HasHole()
        lay = (0, 1) if th else (0,)
        pads.append((p.GetNetname(), ToMM(c.x), ToMM(c.y), ToMM(bb.GetWidth()) / 2, ToMM(bb.GetHeight()) / 2, lay, f.GetReference()))
tracks, vias = [], []                          # (net, layer, p, q, width), (net, x, y)
VIA_D, VIA_DRILL = 0.7, 0.35


def cells(x, y, hw, hh):
    for i in range(max(0, math.ceil((x - hw) / GRID)), min(NX, int((x + hw) / GRID) + 1)):
        for j in range(max(0, math.ceil((y - hh) / GRID)), min(NY, int((y + hh) / GRID) + 1)):
            yield i, j


def blocked_for(name, half):
    b = [set(), set()]
    m = half + CLEAR
    for n, x, y, hw, hh, lay, _ in pads:
        if n != name or not n:
            for l in lay:
                b[l].update(cells(x, y, hw + m, hh + m))
    for n, l, (x1, y1), (x2, y2), w in tracks:
        if n != name:
            steps = int(max(abs(x2 - x1), abs(y2 - y1)) / GRID) + 1
            for k in range(steps + 1):
                b[l].update(cells(x1 + (x2 - x1) * k / steps, y1 + (y2 - y1) * k / steps, w / 2 + m, w / 2 + m))
    for n, x, y in vias:
        if n != name:
            for l in (0, 1):
                b[l].update(cells(x, y, VIA_D / 2 + m, VIA_D / 2 + m))
    return b


def astar(starts, goals, blocked, via_blocked):
    q = [(0, 0, s, None) for s in starts]
    seen, gl = {}, {(i, j) for i, j, _ in goals}
    while q:
        _, cost, node, parent = heapq.heappop(q)
        if node in seen:
            continue
        seen[node] = parent
        if node in goals:
            path = [node]
            while seen[path[-1]] is not None:
                path.append(seen[path[-1]])
            return path[::-1]
        i, j, l = node
        nxt = [((i + di, j + dj, l), c) for di, dj, c in ((1, 0, 1), (-1, 0, 1), (0, 1, 1), (0, -1, 1),
                                                          (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414))]
        if (i, j) not in via_blocked[0] and (i, j) not in via_blocked[1]:
            nxt.append(((i, j, 1 - l), 12))
        for n2, c in nxt:
            a, b, l2 = n2
            if 4 <= a < NX - 4 and 4 <= b < NY - 4 and (a, b) not in blocked[l2] and n2 not in seen:
                h = min(abs(a - x) + abs(b - y) for x, y in gl) * 0.7
                heapq.heappush(q, (cost + c + h, cost + c, n2, node))
    return None


WIDTH = {"+5V": 0.8, "+5V_IN": 0.8, "GND": 0.5, "+3V3": 0.4, "V_SERVO": 2.5, "BATT_IN": 2.0, "VM": 1.2,
         "ML_A": 1.0, "ML_B": 1.0, "MR_A": 1.0, "MR_B": 1.0}
allnets = sorted({p[0] for p in pads if p[0]})
power = ["V_SERVO", "BATT_IN", "ML_A", "ML_B", "MR_A", "MR_B", "VM"]
first = ["ML_ILIM", "MR_ILIM"]
order = first + power + [n for n in allnets if n not in first + power + ["GND"]] + ["GND"]
failed = []
for name in order:
    width = WIDTH.get(name, 0.3)
    mine = [p for p in pads if p[0] == name]
    on_u1 = False
    if on_u1:
        width = min(width, 0.4)                 # must fit between SOIC pads
    blocked = blocked_for(name, width / 2)
    via_blocked = blocked_for(name, VIA_D / 2)
    for l in (0, 1):                            # no vias inside any pad
        for n, x, y, hw, hh, lay, _ in pads:
            via_blocked[l].update(cells(x, y, hw + 0.5, hh + 0.5))

    def centre(p):
        return [(round(p[1] / GRID), round(p[2] / GRID), l) for l in p[5]]

    tree = set(centre(mine[0]))
    anchor = {(n[0], n[1], n[2]): (mine[0][1], mine[0][2]) for n in tree}
    todo = mine[1:]
    while todo:
        todo.sort(key=lambda p: min(math.hypot(p[1] - i * GRID, p[2] - j * GRID) for i, j, _ in tree))
        p = todo.pop(0)
        goals = set(centre(p))
        path = astar(list(tree), goals, blocked, via_blocked)
        used = width
        for thin in (0.6, 0.4, 0.3):                      # neck down only if the wide track cannot fit
            if path or thin >= width:
                continue
            path, used = astar(list(tree), goals, blocked_for(name, thin / 2), via_blocked), thin
        if not path:
            failed.append((name, p[6]))
            continue
        pts = [(i * GRID, j * GRID, l) for i, j, l in path]
        if (path[0]) in anchor:
            pts.insert(0, (*anchor[path[0]], path[0][2]))
        pts.append((p[1], p[2], path[-1][2]))
        start = 0
        for k in range(1, len(pts)):
            (x0, y0, l0), (x1, y1, l1) = pts[k - 1], pts[k]
            if l0 != l1:
                vias.append((name, x0, y0))
                continue
            if math.hypot(x1 - x0, y1 - y0) > 1e-6:
                last = tracks[-1] if tracks else None
                if last and last[0] == name and last[4] == used and last[1] == l0 and last[3] == (x0, y0) and abs(
                        (x0 - last[2][0]) * (y1 - y0) - (y0 - last[2][1]) * (x1 - x0)) < 1e-6:
                    tracks[-1] = (name, l0, last[2], (x1, y1), used)
                else:
                    tracks.append((name, l0, (x0, y0), (x1, y1), used))
        tree.update(path)
        for n in centre(p):
            tree.add(n); anchor[n] = (p[1], p[2])
    print(f"routed {name}", flush=True)

LAYER = (pcbnew.F_Cu, pcbnew.B_Cu)
# neck VM down where it enters the driver pin, so it clears the motor trace beside it
vm_pins = [(p[1], p[2]) for p in pads if p[0] == "VM" and p[6] in ("U1", "U2")]
tracks = [(n, l, p, q, 0.6 if n == "VM" and any(math.dist(e, v) < 2.5 for e in (p, q) for v in vm_pins) else w)
          for n, l, p, q, w in tracks]
for n, l, a, b, w in tracks:
    t = pcbnew.PCB_TRACK(board)
    t.SetStart(V(*a)); t.SetEnd(V(*b)); t.SetWidth(mm(w)); t.SetLayer(LAYER[l]); t.SetNet(nets[n]); board.Add(t)
for n, x, y in vias:
    v = pcbnew.PCB_VIA(board)
    v.SetPosition(V(x, y)); v.SetDrill(mm(VIA_DRILL)); v.SetWidth(mm(VIA_D)); v.SetNet(nets[n]); board.Add(v)
for l in LAYER:                                 # ground planes on both sides
    z = pcbnew.ZONE(board)
    z.SetLayer(l); z.SetNet(nets["GND"]); z.SetLocalClearance(mm(0.3)); z.SetMinThickness(mm(0.25))
    o = z.Outline(); o.NewOutline()
    for x, y in ((0.5, 0.5), (W - 0.5, 0.5), (W - 0.5, H - 0.5), (0.5, H - 0.5)):
        o.Append(mm(x), mm(y))
    board.Add(z)
pcbnew.SaveBoard("carrier.kicad_pcb", board)
b2 = pcbnew.LoadBoard("carrier.kicad_pcb")          # zone filling crashes on a board that was never loaded
pcbnew.ZONE_FILLER(b2).Fill(b2.Zones())
pcbnew.SaveBoard("carrier.kicad_pcb", b2)
pcbnew.WriteDRCReport(b2, "drc_report.txt", pcbnew.EDA_UNITS_MILLIMETRES, True)
print("UNROUTED:", failed, "| tracks", len(tracks), "vias", len(vias))
