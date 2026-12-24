"""Generate the two KiCad schematics (main audio board, mic board) for the robot arm."""
import copy, os, uuid
from kiutils.schematic import Schematic
from kiutils.symbol import SymbolLib
from kiutils.items.schitems import SchematicSymbol, LocalLabel, NoConnect, SymbolProjectInstance, SymbolProjectPath
from kiutils.items.common import Position, Property, Effects, Font, Justify

LIBDIR = "/usr/share/kicad/symbols"
_libs = {}


def libsym(lib, name):
    if lib not in _libs:
        _libs[lib] = SymbolLib.from_file(f"{LIBDIR}/{lib}.kicad_sym")
    for s in _libs[lib].symbols:
        if s.entryName == name:
            return s
    raise KeyError(name)


def pins_of(sym):
    """pin number -> (x, y) in symbol coordinates (y up)."""
    out = {}
    for u in sym.units:
        for p in u.pins:
            out[p.number] = (p.position.X, p.position.Y)
    return out


class Sheet:
    def __init__(self, project):
        self.sch = Schematic.create_new()
        self.sch.version = 20230121
        self.sch.generator = "eeschema"
        self.project = project
        self.added = set()

    def place(self, lib, name, ref, value, footprint, x, y, nets, nc=()):
        """Place a symbol at (x, y) mm and put a net label on each pin: nets = {pin: netname}."""
        sym = libsym(lib, name)
        libid = f"{lib}:{name}"
        if libid not in self.added:
            s = copy.deepcopy(sym)
            s.libraryNickname = lib
            self.sch.libSymbols.append(s)
            self.added.add(libid)
        ss = SchematicSymbol()
        ss.libraryNickname, ss.entryName = lib, name
        ss.position = Position(x, y, 0)
        ss.unit, ss.inBom, ss.onBoard = 1, True, True
        ss.uuid = str(uuid.uuid4())
        hide = Effects(font=Font(width=1.27, height=1.27), hide=True)
        ss.properties = [
            Property("Reference", ref, id=0, position=Position(x + 4, y - 2, 0), effects=Effects(font=Font(width=1.27, height=1.27), justify=Justify(horizontally="left"))),
            Property("Value", value, id=1, position=Position(x + 4, y + 2, 0), effects=Effects(font=Font(width=1.27, height=1.27), justify=Justify(horizontally="left"))),
            Property("Footprint", footprint, id=2, position=Position(x, y, 0), effects=hide),
            Property("Datasheet", "~", id=3, position=Position(x, y, 0), effects=hide),
        ]
        pins = pins_of(sym)
        ss.pins = {n: str(uuid.uuid4()) for n in pins}
        ss.instances = [SymbolProjectInstance(name=self.project, paths=[
            SymbolProjectPath(sheetInstancePath=f"/{self.sch.uuid}", reference=ref, unit=1)])]
        self.sch.schematicSymbols.append(ss)
        for n, (px, py) in pins.items():
            ax, ay = round(x + px, 4), round(y - py, 4)
            if n in nets:
                ang = (90 if py > 0 else 270) if px == 0 else (180 if px < 0 else 0)  # text points away from the part
                self.sch.labels.append(LocalLabel(text=nets[n], position=Position(ax, ay, ang),
                                                  effects=Effects(font=Font(width=1.27, height=1.27),
                                                                  justify=Justify(horizontally="right" if (px < 0 or (px == 0 and py < 0)) else "left")), uuid=str(uuid.uuid4())))
            elif n in nc:
                self.sch.noConnects.append(NoConnect(position=Position(ax, ay), uuid=str(uuid.uuid4())))

    def save(self, path, title):
        from kiutils.items.common import TitleBlock
        self.sch.titleBlock = TitleBlock(title=title, date="2026-12-21", revision="1", company="Daniel Baadom")
        self.sch.to_file(path)


HDR = "Connector_PinHeader_2.54mm:PinHeader_1x{n:02d}_P2.54mm_Vertical"
SOCK = "Connector_PinSocket_2.54mm:PinSocket_1x{n:02d}_P2.54mm_Vertical"
CP = "Capacitor_THT:CP_Radial_D6.3mm_P2.50mm"
CC = "Capacitor_THT:C_Disc_D5.0mm_W2.5mm_P2.50mm"
HOLE = "MountingHole:MountingHole_3.2mm_M3"

# ---------------- board 1: main audio board ----------------
os.makedirs("arm-audio-board", exist_ok=True)
b = Sheet("arm-audio-board")
# from Jetson: 9 individual jumpers
jet = ["+3V3", "+5V", "GND", "I2C_SDA", "I2C_SCL", "I2S_BCLK", "I2S_LRCLK", "I2S_MIC_DATA", "I2S_AMP_DATA"]
b.place("Connector_Generic", "Conn_01x09", "J1", "From Jetson", HDR.format(n=9), 40, 60,
        {str(i + 1): n for i, n in enumerate(jet)})
# amp socket: LRC BCLK DIN GAIN SD GND VIN
b.place("Connector_Generic", "Conn_01x07", "U1", "MAX98357A module", SOCK.format(n=7), 100, 60,
        {"1": "I2S_LRCLK", "2": "I2S_BCLK", "3": "I2S_AMP_DATA", "5": "AMP_SD", "6": "GND", "7": "+5V"}, nc=("4",))
b.place("Jumper", "SolderJumper_2_Open", "JP1", "SD to VIN (left only)", "Jumper:SolderJumper-2_P1.3mm_Open_RoundedPad1.0x1.5mm",
        100, 90, {"1": "AMP_SD", "2": "+5V"})
# mic cable: 3V3 GND BCLK LRCLK DATA
b.place("Connector_Generic", "Conn_01x05", "J2", "To mic board", HDR.format(n=5), 160, 60,
        {"1": "+3V3", "2": "GND", "3": "I2S_BCLK", "4": "I2S_LRCLK", "5": "I2S_MIC_DATA"})
# shared pin rows
rows = [("J3", "+3V3", 6), ("J4", "GND", 8), ("J5", "I2C_SDA", 4), ("J6", "I2C_SCL", 4), ("J7", "+5V", 2)]
for i, (ref, net, n) in enumerate(rows):
    b.place("Connector_Generic", f"Conn_01x{n:02d}", ref, f"{net} row", HDR.format(n=n), 40 + 35 * i, 130,
            {str(k + 1): net for k in range(n)})
# decoupling
b.place("Device", "C_Polarized", "C1", "100uF 16V", CP, 220, 60, {"1": "+5V", "2": "GND"})
b.place("Device", "C", "C2", "100nF", CC, 240, 60, {"1": "+5V", "2": "GND"})
b.place("Device", "C_Polarized", "C3", "10uF 16V", CP, 220, 100, {"1": "+3V3", "2": "GND"})
b.place("Device", "C", "C4", "100nF", CC, 240, 100, {"1": "+3V3", "2": "GND"})
for i in range(4):
    b.place("Mechanical", "MountingHole", f"H{i + 1}", "M3", HOLE, 220 + 15 * i, 140, {})
b.save("arm-audio-board/arm-audio-board.kicad_sch", "Robot arm: main audio + I2C board")

# ---------------- board 2: mic board ----------------
os.makedirs("arm-mic-board", exist_ok=True)
m = Sheet("arm-mic-board")
m.place("Connector_Generic", "Conn_01x05", "J1", "To main board", HDR.format(n=5), 40, 60,
        {"1": "+3V3", "2": "GND", "3": "I2S_BCLK", "4": "I2S_LRCLK", "5": "I2S_MIC_DATA"})
# INMP441 module: two rows of 3. Side A: SCK WS L/R   Side B: SD VDD GND
for k, (side, lr) in enumerate([("L", "GND"), ("R", "+3V3")]):
    x = 90 + 100 * k
    m.place("Connector_Generic", "Conn_01x03", f"M{2 * k + 1}", f"Mic {side}: SCK WS L/R", SOCK.format(n=3), x, 60,
            {"1": "I2S_BCLK", "2": "I2S_LRCLK", "3": lr})
    m.place("Connector_Generic", "Conn_01x03", f"M{2 * k + 2}", f"Mic {side}: SD VDD GND", SOCK.format(n=3), x + 45, 60,
            {"1": "I2S_MIC_DATA", "2": "+3V3", "3": "GND"})
m.place("Device", "C_Polarized", "C1", "10uF 16V", CP, 100, 110, {"1": "+3V3", "2": "GND"})
m.place("Device", "C", "C2", "100nF", CC, 120, 110, {"1": "+3V3", "2": "GND"})
for i in range(2):
    m.place("Mechanical", "MountingHole", f"H{i + 1}", "M3", HOLE, 160 + 15 * i, 110, {})
m.save("arm-mic-board/arm-mic-board.kicad_sch", "Robot arm: mic board (2x INMP441)")
print("written")
