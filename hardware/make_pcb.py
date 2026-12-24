#!/usr/bin/env python3
"""Builds carrier.kicad_pcb (KiCad 7): places parts, autoroutes, adds ground planes.  python3 make_pcb.py"""
import heapq, math
import pcbnew
from pcbnew import FromMM as mm, ToMM, VECTOR2I

W, H, GRID, CLEAR = 68.0, 70.0, 0.25, 0.22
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
right = {"1": "GND", "21": "GND", "22": "GND"}
# ESP32-S3-DevKitC-1: left header, plus TWO right headers so 0.9 in and 1.0 in wide boards both fit
part("J1", "DevKit J1", SOCK, "PinSocket_1x22_P2.54mm_Vertical", 10, 8,
     {"1": "+3V3", "2": "+3V3", "4": "CAN_TX", "5": "CAN_RX", "7": "ESTOP_IO", "12": "SDA", "15": "SCL",
      "21": "+5V", "22": "GND"})
part("J2", "J3 0.9in", SOCK, "PinSocket_1x22_P2.54mm_Vertical", 32.86, 8, right)
part("J3", "J3 1.0in", SOCK, "PinSocket_1x22_P2.54mm_Vertical", 35.40, 8, right)
# low parts sit UNDER the socketed DevKit, next to the pins they serve
part("U1", "SN65HVD230", "Package_SO", "SOIC-8_3.9x4.9mm_P1.27mm", 19, 17.5,
     {"1": "CAN_TX", "2": "GND", "3": "+3V3", "4": "CAN_RX", "6": "CANL", "7": "CANH", "8": "GND"})
part("C1", "100nF", "Capacitor_THT", "C_Disc_D5.0mm_W2.5mm_P5.00mm", 15, 12, {"1": "+3V3", "2": "GND"})
part("C3", "100nF", "Capacitor_THT", "C_Disc_D5.0mm_W2.5mm_P5.00mm", 15, 24, {"1": "ESTOP_IO", "2": "GND"})
part("R2", "1k", "Resistor_THT", "R_Axial_DIN0207_L6.3mm_D2.5mm_P10.16mm_Horizontal", 15, 29,
     {"1": "ESTOP_IO", "2": "ESTOP_SW"})
# right-hand side: power, IMU, CAN, stop switch
part("J5", "5V IN", HDR, "PinHeader_1x02_P2.54mm_Vertical", 62, 11, {"1": "+5V_IN", "2": "GND"})
part("D1", "1N5819", "Diode_THT", "D_DO-41_SOD81_P10.16mm_Horizontal", 45, 11, {"1": "+5V", "2": "+5V_IN"})
part("C2", "100uF", "Capacitor_THT", "CP_Radial_D8.0mm_P3.50mm", 45, 19, {"1": "+5V", "2": "GND"})
part("J4", "GY-521 MPU6050", SOCK, "PinSocket_1x08_P2.54mm_Vertical", 42, 30,
     {"1": "+3V3", "2": "GND", "3": "SCL", "4": "SDA"}, rot=90)
part("JP1", "TERM", HDR, "PinHeader_1x02_P2.54mm_Vertical", 52, 40, {"1": "CANH", "2": "TERM"})
part("R1", "120R", "Resistor_THT", "R_Axial_DIN0207_L6.3mm_D2.5mm_P10.16mm_Horizontal", 42, 48,
     {"1": "TERM", "2": "CANL"})
part("J7", "CAN H L G", HDR, "PinHeader_1x03_P2.54mm_Vertical", 62, 40, {"1": "CANH", "2": "CANL", "3": "GND"})
part("J6", "ESTOP NC", HDR, "PinHeader_1x02_P2.54mm_Vertical", 62, 54, {"1": "ESTOP_SW", "2": "GND"})
for i, (name, x, y) in enumerate((("+5V", 55, 19), ("+3V3", 42, 40), ("CANH", 57, 34), ("CANL", 57, 48), ("GND", 50, 58))):
    part(f"TP{i + 1}", name, "TestPoint", "TestPoint_THTPad_D2.0mm_Drill1.0mm", x, y, {"1": name})
for i, (x, y) in enumerate(((4, 4), (W - 4, 4), (4, H - 4), (W - 4, H - 4))):
    part(f"H{i + 1}", "M3", "MountingHole", "MountingHole_3.2mm_M3", x, y, {})

for f in board.GetFootprints():
    f.Value().SetVisible(False)
    if f.GetReference().startswith("H"):
        f.Reference().SetVisible(False)
for s, x, y in (("FRONT ^", 23, 4), ("1", 7, 8), ("5V", 7, 58.8), ("IMU VCC GND SCL SDA", 51, 26),
                ("5V + -", 60, 7), ("CAN HLG", 60, 36), ("E-STOP", 60, 50), ("TERM", 51, 36),
                ("biped carrier v2", 51, 67)):
    text(s, x, y)
for a, b in (((0, 0), (W, 0)), ((W, 0), (W, H)), ((W, H), (0, H)), ((0, H), (0, 0))):
    s = pcbnew.PCB_SHAPE(board)
    s.SetShape(pcbnew.SHAPE_T_SEGMENT); s.SetStart(V(*a)); s.SetEnd(V(*b))
    s.SetLayer(pcbnew.Edge_Cuts); s.SetWidth(mm(0.1)); board.Add(s)

# ---------------- grid autorouter (A*, two layers) ----------------
NX, NY = int(W / GRID) + 1, int(H / GRID) + 1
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


WIDTH = {"+5V": 0.8, "+5V_IN": 0.8, "GND": 0.5, "+3V3": 0.5}
order = ["CAN_TX", "CAN_RX", "CANH", "CANL", "TERM", "ESTOP_IO", "ESTOP_SW", "SDA", "SCL", "+3V3", "+5V_IN", "+5V", "GND"]
failed = []
for name in order:
    width = WIDTH.get(name, 0.3)
    mine = [p for p in pads if p[0] == name]
    on_u1 = any(p[6] == "U1" for p in mine)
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
                if last and last[0] == name and last[1] == l0 and last[3] == (x0, y0) and abs(
                        (x0 - last[2][0]) * (y1 - y0) - (y0 - last[2][1]) * (x1 - x0)) < 1e-6:
                    tracks[-1] = (name, l0, last[2], (x1, y1), width)
                else:
                    tracks.append((name, l0, (x0, y0), (x1, y1), width))
        tree.update(path)
        for n in centre(p):
            tree.add(n); anchor[n] = (p[1], p[2])
    print(f"routed {name}", flush=True)

LAYER = (pcbnew.F_Cu, pcbnew.B_Cu)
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
