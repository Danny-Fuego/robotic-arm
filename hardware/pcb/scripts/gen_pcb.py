#!/usr/bin/env python3
"""Place footprints for both arm PCBs (KiCad 7 pcbnew), export DSN for freerouting.
usage: gen_pcb.py place | finish   (finish = import SES, pour GND, DRC)
"""
import re, sys, pcbnew as P

FP = "/usr/share/kicad/footprints/"
MM = P.FromMM
OX, OY = 100, 100          # board origin on the sheet
ROW_GAP = 7.62             # INMP441 row-to-row spacing (placeholder until measured)


def v(x, y):
    return P.VECTOR2I(MM(OX + x), MM(OY + y))


def nets_from_netlist(path):
    t = open(path).read()
    out = {}
    for m in re.finditer(r'\(net \(code "\d+"\) \(name "([^"]+)"\)(.*?)\)\s*(?=\(net |\)\s*\)\s*$)', t, re.S):
        name = m.group(1).lstrip("/")
        for r, p in re.findall(r'\(ref "([^"]+)"\) \(pin "([^"]+)"\)', m.group(2)):
            out[(r, p)] = name
    return out


def text(b, s, x, y, size=1.0, layer=P.F_SilkS, just="c", rot=0):
    size = max(size, 0.8)
    t = P.PCB_TEXT(b)
    t.SetText(s)
    t.SetPosition(v(x, y))
    t.SetLayer(layer)
    t.SetTextSize(P.VECTOR2I(MM(size), MM(size)))
    t.SetTextThickness(MM(size * 0.15))
    t.SetHorizJustify({"l": P.GR_TEXT_H_ALIGN_LEFT, "r": P.GR_TEXT_H_ALIGN_RIGHT,
                       "c": P.GR_TEXT_H_ALIGN_CENTER}[just])
    if rot:
        t.SetTextAngleDegrees(rot)
    b.Add(t)


def line(b, x1, y1, x2, y2, layer, w=0.12):
    s = P.PCB_SHAPE(b)
    s.SetShape(P.SHAPE_T_SEGMENT)
    s.SetStart(v(x1, y1)); s.SetEnd(v(x2, y2))
    s.SetLayer(layer); s.SetWidth(MM(w))
    b.Add(s)


def rect(b, x1, y1, x2, y2, layer, w=0.12):
    for a in [(x1, y1, x2, y1), (x2, y1, x2, y2), (x2, y2, x1, y2), (x1, y2, x1, y1)]:
        line(b, *a, layer, w)


def circle(b, cx, cy, r, layer, w=0.12):
    s = P.PCB_SHAPE(b)
    s.SetShape(P.SHAPE_T_CIRCLE)
    s.SetCenter(v(cx, cy)); s.SetEnd(v(cx + r, cy))
    s.SetLayer(layer); s.SetWidth(MM(w))
    b.Add(s)


def new_board(w, h, netmap):
    b = P.BOARD()
    b.SetCopperLayerCount(2)
    ds = b.GetDesignSettings()
    nc = ds.m_NetSettings.m_DefaultNetClass
    nc.SetTrackWidth(MM(0.4)); nc.SetClearance(MM(0.25))
    nc.SetViaDiameter(MM(0.8)); nc.SetViaDrill(MM(0.4))
    ds.m_TrackMinWidth = MM(0.2)
    ds.SetBoardThickness(MM(1.6))
    rect(b, 0, 0, w, h, P.Edge_Cuts, 0.1)
    nets = {}
    for name in sorted(set(netmap.values())):
        n = P.NETINFO_ITEM(b, name); b.Add(n); nets[name] = n
    b._nets, b._netmap = nets, netmap
    return b


def place(b, lib, name, ref, value, x, y, rot=0):
    f = P.FootprintLoad(FP + lib + ".pretty", name)
    f.SetFPID(P.LIB_ID(lib, name))
    f.SetReference(ref); f.SetValue(value)
    f.SetOrientationDegrees(rot)
    f.SetPosition(v(x, y))          # footprint origin = pad 1 for headers/sockets/caps
    b.Add(f)
    for pad in f.Pads():
        net = b._netmap.get((ref, pad.GetNumber()))
        if net:
            pad.SetNet(b._nets[net])
    f.Value().SetVisible(False)
    f.Reference().SetTextSize(P.VECTOR2I(MM(0.8), MM(0.8)))
    f.Reference().SetTextThickness(MM(0.12))
    return f


HDR = ("Connector_PinHeader_2.54mm", "PinHeader_1x{:02d}_P2.54mm_Vertical")
SOCK = ("Connector_PinSocket_2.54mm", "PinSocket_1x{:02d}_P2.54mm_Vertical")


def hdr(b, ref, n, x, y, rot=0, val="", kind=HDR):
    return place(b, kind[0], kind[1].format(n), ref, val or ref, x, y, rot)


def hole(b, ref, x, y):
    place(b, "MountingHole", "MountingHole_3.2mm_M3", ref, "M3", x, y)


def ref_off(f, dx, dy):
    p = f.GetPosition()
    f.Reference().SetPosition(P.VECTOR2I(p.x + MM(dx), p.y + MM(dy)))
    f.Reference().SetTextAngleDegrees(0)


# ---------------------------------------------------------------- main board
def main_board():
    W, H = 64, 48
    b = new_board(W, H, nets_from_netlist("/tmp/arm-audio-board.net"))
    for i, (x, y) in enumerate([(3.5, 3.5), (W - 3.5, 3.5), (3.5, H - 3.5), (W - 3.5, H - 3.5)]):
        hole(b, f"H{i+1}", x, y)

    # J1: from Jetson, vertical on the left edge
    f = hdr(b, "J1", 9, 6, 9); ref_off(f, 0, -2.2)
    for i, s in enumerate(["3V3", "5V", "GND", "SDA", "SCL", "BCLK", "LRCK", "MIC", "AMP"]):
        text(b, s, 7.6, 9 + i * 2.54 + 0.35, 0.8, just="l")
    text(b, "JETSON", 6, 33.6, 0.9)

    # caps between J1 and amp area
    f = place(b, "Capacitor_THT", "CP_Radial_D6.3mm_P2.50mm", "C1", "100uF", 14.4, 10.5); ref_off(f, 1.25, -4)
    f = place(b, "Capacitor_THT", "C_Disc_D5.0mm_W2.5mm_P2.50mm", "C2", "100nF", 14.4, 16.5); ref_off(f, 1.25, -2.1)
    f = place(b, "Capacitor_THT", "CP_Radial_D6.3mm_P2.50mm", "C3", "10uF", 14.4, 22.5); ref_off(f, 1.25, -4)
    f = place(b, "Capacitor_THT", "C_Disc_D5.0mm_W2.5mm_P2.50mm", "C4", "100nF", 14.4, 28.5); ref_off(f, 1.25, -2.1)
    text(b, "5V", 21, 13.8, 0.8); text(b, "3V3", 21, 25.8, 0.8)

    # U1: MAX98357A socket, horizontal along the top; module body hangs down over the board
    ux, uy = 26, 7
    f = hdr(b, "U1", 7, ux, uy, 90, "MAX98357A", SOCK); ref_off(f, -2.6, 0)
    for i, s in enumerate(["LRC", "BCLK", "DIN", "GAIN", "SD", "GND", "VIN"]):
        text(b, s, ux + i * 2.54, uy - 1.7, 0.8, just="l", rot=90)
    rect(b, ux - 1.9, uy - 1.3, ux + 17.1, uy + 17.5, P.F_Fab)       # approx module outline
    text(b, "MAX98357A module", ux + 7.6, uy + 9, 0.9, P.F_Fab)
    for (x1, y1, x2, y2) in [(ux - 1.9, uy + 3, ux - 1.9, uy + 17.5), (ux - 1.9, uy + 17.5, ux + 17.1, uy + 17.5),
                             (ux + 17.1, uy + 17.5, ux + 17.1, uy + 3)]:
        line(b, x1, y1, x2, y2, P.F_SilkS)
    text(b, "AMP", ux + 7.6, uy + 15.8, 1.0)

    # JP1 solder jumper SD->VIN, right of the amp
    f = place(b, "Jumper", "SolderJumper-2_P1.3mm_Open_RoundedPad1.0x1.5mm", "JP1", "SD-VIN", 49, 9); ref_off(f, 0, -2)
    text(b, "SD>VIN", 49, 11.6, 0.7)

    # J2: to mic board, vertical right edge
    f = hdr(b, "J2", 5, W - 6, 14); ref_off(f, 0, -2.2)
    for i, s in enumerate(["3V3", "GND", "BCLK", "LRCK", "MIC"]):
        text(b, s, W - 7.6, 14 + i * 2.54 + 0.35, 0.8, just="r")
    text(b, "MIC BOARD", W - 6, 26.8, 0.9)

    # shared rows (horizontal)
    ry1, ry2 = 33, 41
    f = hdr(b, "J4", 8, 12, ry1, 90, "GND"); ref_off(f, -2.8, 0)
    text(b, "GND", 12 + 3.5 * 2.54, ry1 + 2.2, 1.0)
    f = hdr(b, "J3", 6, 36, ry1, 90, "+3V3"); ref_off(f, -2.8, 0)
    text(b, "3V3", 36 + 2.5 * 2.54, ry1 + 2.2, 1.0)
    f = hdr(b, "J5", 4, 12, ry2, 90, "SDA"); ref_off(f, -2.8, 0)
    text(b, "SDA", 12 + 1.5 * 2.54, ry2 + 2.2, 1.0)
    f = hdr(b, "J6", 4, 26, ry2, 90, "SCL"); ref_off(f, -2.8, 0)
    text(b, "SCL", 26 + 1.5 * 2.54, ry2 + 2.2, 1.0)
    f = hdr(b, "J7", 2, 40, ry2, 90, "+5V"); ref_off(f, -2.8, 0)
    text(b, "5V", 40 + 1.27, ry2 + 2.2, 1.0)

    text(b, "ARM AUDIO + I2C  v1", W / 2, H - 1.6, 1.0)
    return b


# ---------------------------------------------------------------- mic board
def mic_board():
    W, H = 50, 30
    b = new_board(W, H, nets_from_netlist("/tmp/arm-mic-board.net"))
    hole(b, "H1", 3.5, H - 3.5); hole(b, "H2", W - 3.5, H - 3.5)
    for (cx, cy, a, bb, lab) in [(12, 11, "M1", "M2", "L"), (38, 11, "M3", "M4", "R")]:
        x0 = cx - 2.54
        # row A (SCK WS L/R) and row B (SD VDD GND): pin 1 directly across from pin 1
        fa = hdr(b, a, 3, x0, cy + ROW_GAP / 2, 90, kind=SOCK); ref_off(fa, -2.4, 0)
        fbb = hdr(b, bb, 3, x0, cy - ROW_GAP / 2, 90, kind=SOCK); ref_off(fbb, -2.4, 0)
        circle(b, cx, cy, 7.0, P.F_Fab)
        circle(b, cx, cy, 7.4, P.F_SilkS)
        for i, s in enumerate(["SD", "VDD", "GND"]):
            text(b, s, x0 + i * 2.54, cy - 8.6, 0.6)
        for i, s in enumerate(["SCK", "WS", "L/R"]):
            text(b, s, x0 + i * 2.54, cy + 9.0, 0.6)
        text(b, "MIC " + lab, cx, cy + 10.6, 1.0)
    f = place(b, "Capacitor_THT", "CP_Radial_D6.3mm_P2.50mm", "C1", "10uF", 23.75, 6); ref_off(f, 1.25, -4)
    f = place(b, "Capacitor_THT", "C_Disc_D5.0mm_W2.5mm_P2.50mm", "C2", "100nF", 23.75, 12.5); ref_off(f, 1.25, 2.2)
    jx = W / 2 - 2 * 2.54
    f = hdr(b, "J1", 5, jx, H - 4, 90); ref_off(f, -2.6, 0)
    for i, s in enumerate(["3V3", "GND", "BCLK", "LRCK", "MIC"]):
        text(b, s, jx + i * 2.54, H - 5.8, 0.8, just="l", rot=90)
    text(b, "ARM MIC v1", W / 2, H - 1.4, 0.8)
    return b


BOARDS = {"arm-audio-board": main_board, "arm-mic-board": mic_board}
D = "/home/claude/pcb/{0}/{0}.kicad_pcb"


def do_place():
    for name, fn in BOARDS.items():
        b = fn()
        b.Save(D.format(name))
        ok = P.ExportSpecctraDSN(b, f"/home/claude/fr/{name}.dsn")
        print(name, "saved, dsn", ok)


def gnd_zone(b, layer, W, H):
    z = P.ZONE(b)
    z.SetLayer(layer)
    z.SetNet(b.FindNet("GND"))
    o = z.Outline(); o.NewOutline()
    for x, y in [(0.3, 0.3), (W - 0.3, 0.3), (W - 0.3, H - 0.3), (0.3, H - 0.3)]:
        o.Append(MM(OX + x), MM(OY + y))
    z.SetLocalClearance(MM(0.3))
    z.SetMinThickness(MM(0.25))
    z.SetPadConnection(P.ZONE_CONNECTION_THERMAL)
    b.Add(z)


def do_finish():
    sizes = {"arm-audio-board": (64, 48), "arm-mic-board": (50, 30)}
    for name in BOARDS:
        b = P.LoadBoard(D.format(name))
        ok = P.ImportSpecctraSES(b, f"/home/claude/fr/{name}.ses")
        print(name, "ses import", ok, "tracks", len(b.GetTracks()))
        W, H = sizes[name]
        gnd_zone(b, P.F_Cu, W, H); gnd_zone(b, P.B_Cu, W, H)
        P.ZONE_FILLER(b).Fill(b.Zones())
        b.Save(D.format(name))
        P.WriteDRCReport(b, f"/home/claude/pcb/{name}-drc.rpt", P.EDA_UNITS_MILLIMETRES, True)


if __name__ == "__main__":
    {"place": do_place, "finish": do_finish}[sys.argv[1]]()
