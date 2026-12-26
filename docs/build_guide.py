import openpyxl
from collections import OrderedDict
from PIL import Image as PI
from reportlab.lib.pagesizes import A4
from reportlab.platypus import (BaseDocTemplate, PageTemplate, Frame, Paragraph, Spacer, Table, TableStyle,
                                PageBreak, Image, KeepTogether)
from reportlab.platypus.tableofcontents import TableOfContents
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib import colors
from reportlab.lib.units import mm
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfbase.pdfmetrics import registerFontFamily

pdfmetrics.registerFont(TTFont("DV", "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"))
pdfmetrics.registerFont(TTFont("DVB", "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"))
registerFontFamily("DV", normal="DV", bold="DVB", italic="DV", boldItalic="DVB")

GREEN = colors.HexColor("#0b3d2e"); LIGHT = colors.HexColor("#f2f6f4"); AMBER = colors.HexColor("#fff4e0")
GRID = colors.HexColor("#b7c4bf")
T0 = ParagraphStyle("T0", fontName="DVB", fontSize=36, leading=42, textColor=GREEN)
H1 = ParagraphStyle("H1", fontName="DVB", fontSize=17, leading=22, textColor=GREEN, spaceBefore=4, spaceAfter=8)
H2 = ParagraphStyle("H2", fontName="DVB", fontSize=11.5, leading=15, textColor=GREEN, spaceBefore=8, spaceAfter=4)
B = ParagraphStyle("B", fontName="DV", fontSize=9, leading=13, spaceAfter=4)
S = ParagraphStyle("S", fontName="DV", fontSize=7.8, leading=10.2)
HW = ParagraphStyle("HW", fontName="DVB", fontSize=7.8, leading=10.2, textColor=colors.white)
NOTE = ParagraphStyle("N", fontName="DV", fontSize=8.6, leading=12.2, backColor=AMBER, borderPadding=6, spaceBefore=4, spaceAfter=8)
CAP = ParagraphStyle("C", fontName="DV", fontSize=6.8, leading=8.6, textColor=colors.grey, alignment=1)

class Doc(BaseDocTemplate):
    def afterFlowable(self, f):
        if isinstance(f, Paragraph):
            if f.style.name == "H1": self.notify("TOCEntry", (0, f.getPlainText(), self.page))
            elif f.style.name == "H2": self.notify("TOCEntry", (1, f.getPlainText(), self.page))

def P(t, st=S): return Paragraph(t, st)

def tbl(rows, widths):
    data = [[P(c, HW if i == 0 else S) for c in r] for i, r in enumerate(rows)]
    t = Table(data, colWidths=widths, repeatRows=1)
    t.setStyle(TableStyle([("BACKGROUND", (0, 0), (-1, 0), GREEN), ("GRID", (0, 0), (-1, -1), 0.4, GRID),
        ("VALIGN", (0, 0), (-1, -1), "TOP"), ("ROWBACKGROUNDS", (0, 1), (-1, -1), [colors.white, LIGHT]),
        ("LEFTPADDING", (0, 0), (-1, -1), 4), ("RIGHTPADDING", (0, 0), (-1, -1), 4)]))
    return t

def img(path, w):
    im = PI.open(path); return Image(path, width=w, height=w * im.height / im.width)

def part(title, rows, photo=None, cap=""):
    data = [[P(f"<b>{k}</b>", S), P(v, S)] for k, v in rows]
    t = Table(data, colWidths=[27*mm, 91*mm])
    t.setStyle(TableStyle([("GRID", (0, 0), (-1, -1), 0.4, GRID), ("BACKGROUND", (0, 0), (0, -1), LIGHT),
        ("VALIGN", (0, 0), (-1, -1), "TOP"), ("LEFTPADDING", (0, 0), (-1, -1), 4), ("RIGHTPADDING", (0, 0), (-1, -1), 4)]))
    if photo:
        im = PI.open(photo); w = 50*mm; h = min(w * im.height / im.width, 42*mm); w = h * im.width / im.height
        side = [Image(photo, width=w, height=h)]
        if cap: side.append(P(cap, CAP))
        outer = Table([[t, side]], colWidths=[120*mm, 58*mm])
    else:
        outer = Table([[t, ""]], colWidths=[120*mm, 58*mm])
    outer.setStyle(TableStyle([("VALIGN", (0, 0), (-1, -1), "TOP"), ("LEFTPADDING", (0, 0), (-1, -1), 0)]))
    return KeepTogether([P(title, H2), outer, Spacer(1, 5)])

# ---------- data from the workbook (screw count) ----------
wb = openpyxl.load_workbook("/home/user/humanoid_v3/Humanoid_V3_wiring_and_parts.xlsx", data_only=True)
rows = [r for r in wb["Screws"].iter_rows(values_only=True) if r and isinstance(r[4], (int, float)) and isinstance(r[8], (int, float))]
groups = OrderedDict()
for r in rows:
    j = r[0] if r[0] else "other"
    groups[j] = groups.get(j, 0) + int(r[8])
screw_total = sum(int(r[8]) for r in rows)
sizes = {}
for r in rows:
    sizes[r[5]] = sizes.get(r[5], 0) + int(r[8])
assert screw_total == 668, screw_total

story = []
# ---------- Cover ----------
story += [Spacer(1, 22*mm), P("RIKO", T0),
    P("Humanoid robot: open source build guide", ParagraphStyle("c1", fontName="DV", fontSize=15, leading=21, spaceAfter=10)),
    img("img/v3_front.png", 80*mm), Spacer(1, 6),
    P("Version 3 (V3). 172 cm, 48.4 kg, 29 body joints, two dexterous hands, 52-cell 936 Wh battery. "
      "Design, CAD, wiring, simulation and training package. <b>Status: design and simulation only. The physical robot has not been built or tested.</b>", B),
    P("Prices are from 2026 online listings or are estimates. Shipping, GST and import duty are not included unless stated. 1 USD = ₹93.", S),
    PageBreak()]

story += [P("Index", H1), TableOfContents(), PageBreak()]
toc = story[-2]
toc.levelStyles = [ParagraphStyle("t0", fontName="DVB", fontSize=10, leading=15),
                   ParagraphStyle("t1", fontName="DV", fontSize=8.8, leading=12.5, leftIndent=12)]

# ---------- 1 Introduction ----------
story += [P("1. Introduction", H1),
    P("RIKO is an open source design for a 172 cm humanoid robot. It is designed to be built from parts you can buy, with full CAD, wiring, a simulation model and a walking policy trained in simulation.", B),
    P("This guide explains what each part does, what is inside it, what it costs, and where to buy it. It also lists what is not yet proven. Read Chapter 13 before you buy or power anything.", B),
    P("Who this is for: robotics students, hobby builders and engineers who want to study or copy a full humanoid design.", B),
    P("What is in the repository: this guide, the CAD (2D drawings and STEP files), the wiring workbook and diagram, a MuJoCo model, the 3D viewer, the training package, and the source scripts that generate the CAD.", B),
    Spacer(1, 4),
    P("1.1 Naming", H2),
    P("RIKO is the project name. Some internal file and folder names still contain 'humanoid_v3' (for example the training package). They are kept so that the scripts keep working.", B),
    PageBreak()]

# ---------- 2 Overview ----------
story += [P("2. Robot at a glance", H1),
    tbl([
        ["Item", "RIKO V3", "Note"],
        ["Height / width / depth", "1723 / 478 / 320 mm", "CAD bounding box"],
        ["Mass", "48.42 kg", "Calculated from CAD. Head 1.11 kg"],
        ["Body joints", "29 motors (6 × RS04, 4 × RS03, 11 × 10P, 5 × RS00, 3 × RS05)", "Ankles are two linked motors each"],
        ["Hands", "2 × BrainCo Revo 2 Pro (11 joints each)", "Bought, not designed"],
        ["Computer", "NVIDIA Jetson T4000 (1200 FP4 TFLOPS, 64 GB, 40–70 W)", "Developer kit not included"],
        ["Battery", "13S4P, 52 × Molicel P50B, 46.8 V, 936 Wh", "Calculated run time: 3.5 h at 0.5 m/s"],
        ["Walking", "Simulation: 0.5 m/s, 0.7 m/s; 115/115 test lines passed", "Not tested on hardware"],
        ["Fasteners", f"{screw_total} screws", "See Chapter 9"],
        ["Wires", "152 wires, 44.8 m", "See Chapter 10"],
        ["Head", "5.5 inch AMOLED face, 2 wide cameras, depth camera, mic array, speaker, IMU", "No head motors"],
        ["Cover", "White panels, graphite pelvis, TPU cuffs and bellows", "Soft lower shell"],
    ], [38*mm, 80*mm, 60*mm]),
    Spacer(1, 6),
    img("img/v3_inside.png", 80*mm), P("Inside view (CAD render, not a photo).", CAP), Spacer(1, 4),
    img("img/v3_leg.png", 80*mm), P("One leg, exploded (CAD render).", CAP),
    PageBreak()]

# ---------- 3 Benchmark ----------
story += [P("3. Comparison with other humanoids", H1),
    P("Figure 03 and 1X NEO are commercial robots. Their specifications come from their makers or from aggregator sites. Neither has been independently tested by us.", B),
    tbl([
        ["Item", "RIKO V3", "1X NEO", "Figure 03"],
        ["Height", "172 cm", "168 cm", "173 cm"],
        ["Mass", "48.4 kg", "30 kg", "61 kg (aggregator)"],
        ["Walking speed", "0.5–0.7 m/s (sim)", "1.4 m/s (maker)", "1.2 m/s (aggregator)"],
        ["Run time", "3.5 h at 0.5 m/s (calc)", "4 h", "5 h"],
        ["Payload", "~3 kg per hand (calc)", "25 kg carry", "20 kg"],
        ["Degrees of freedom", "29 body + 2 hands", "75", "~30 (aggregator)"],
        ["Price", "Prototype ₹40–52 lakh (estimate)", "$20,000 or $499/month", "No public price"],
        ["Availability", "Open source, build yourself", "US 2026; other countries later", "Companies and partners only"],
    ], [34*mm, 52*mm, 46*mm, 46*mm]),
    Spacer(1, 4),
    P("The main difference is cost of the parts. RIKO's parts alone cost more than NEO's selling price. The comparison shows where RIKO is behind (hands, dexterity, tested software), not where it wins.", NOTE),
    PageBreak()]

# ---------- 4 Architecture ----------
story += [P("4. System architecture", H1),
    P("<b>Brain:</b> Jetson T4000 runs the walking policy and vision. <b>Spine:</b> three STM32H723 motion boards talk to all motors over CAN bus (9 buses) and to the hands over RS485. "
      "<b>Power:</b> 52 cells through a BMS to a 48 V bus, with a contactor and fuses. A DC-DC converter makes 24, 12 and 5 V. <b>Safety:</b> an emergency stop cuts the contactor, but the computer stays on through the DC-DC converter (which sits before the contactor).", B),
    tbl([
        ["CAN bus", "Used by", "Note"],
        ["0", "Right arm (shoulder, elbow, wrist)", "Arm bus load 55% at 250 Hz, 110% at 500 Hz"],
        ["1 / 2", "Right leg A / B (hip, knee, ankle)", "Leg buses load 47% at 500 Hz"],
        ["3", "Neck", ""],
        ["4", "Waist", ""],
        ["5", "Spare", ""],
        ["6 / 7", "Left leg B / A", ""],
        ["8", "Left arm", ""],
        ["RS485 ID 126 / 127", "Left and right hand", "Hands use RS485, not CAN"],
    ], [34*mm, 70*mm, 74*mm]),
    PageBreak()]

# ---------- 5 Actuators ----------
story += [P("5. Joint motors (actuators)", H1),
    P("Each joint is an 'actuator': motor, gear, encoder and driver in one module. Prices are RobStride's retail list prices in US dollars (robstride.com) and the 1 USD = ₹93 conversion. "
      "RobStride's manuals give different speed data for the 10P in places; test before you rely on it.", B),
    tbl([
        ["Model", "Rated / peak torque", "Joints in RIKO", "Qty", "Price each (USD)", "Total (₹ lakh)"],
        ["RS04", "40 / 120 N.m", "Hip roll, hip pitch, knee (with 2.5:1 booster)", "6", "$255", "1.42"],
        ["RS03", "20 / 60 N.m", "Hip yaw, shoulder pitch", "4", "$225", "0.84"],
        ["10P", "9.5 / 42 N.m", "Ankle A and B (each leg), waist, shoulder roll and yaw, elbow", "11", "$199 (verify)", "2.04"],
        ["RS00", "5 / 14 N.m", "Neck pitch, wrist roll, wrist pitch", "5", "$125", "0.58"],
        ["RS05", "1.8 / 5.5 N.m", "Neck yaw, wrist yaw", "3", "$110", "0.31"],
        ["Total", "", "", "29", "$5,574", "~5.18"],
    ], [18*mm, 28*mm, 62*mm, 11*mm, 28*mm, 31*mm]),
    Spacer(1, 4),
    part("5.1 RobStride RS04", [
        ("Quantity", "6"), ("Price", "$255 each (~₹23,700)"),
        ("What it does", "Hip roll, hip pitch and knee. The strongest joints of the robot."),
        ("Inside", "Motor (42 poles, 3 phase, 48 V), 9:1 planetary gear (machined steel), 2 magnetic encoders (14-bit), FOC driver board, CAN / CAN-FD interface. 120 × 120 × 56 mm, 1420 g, IP52."),
        ("Where to buy", "robstride.com (Beijing), Seeed, Amazon. India: no dealer found."),
        ("India?", "Import. Duty and courier extra.")], "img/rs04.jpg", "RS04 product photo (vendor page)"),
    part("5.2 RobStride RS03", [
        ("Quantity", "4"), ("Price", "$225 each (~₹20,900)"),
        ("What it does", "Hip yaw and shoulder pitch."),
        ("Inside", "Same design family as RS04: motor, planetary gear, encoder, driver, CAN. 20 / 60 N.m, ~900 g."),
        ("Where to buy", "robstride.com, Seeed, Amazon."), ("India?", "Import.")], "img/rs04b.jpg", "RobStride actuator (same family)"),
    part("5.3 RobStride 10P", [
        ("Quantity", "11"), ("Price", "$199 each (~₹18,500), workbook figure; verify before ordering"),
        ("What it does", "Ankles (A and B), waist, shoulder roll and yaw, elbow."),
        ("Inside", "Motor, gear, encoder, driver. Rated 9.5 N.m, peak 42 N.m. CAN frame gain range kp 0–500, kd 0–5."),
        ("Note", "The 10P manual is inconsistent on speed at load. Measure your own motor before using the speed limit."),
        ("Where to buy", "robstride.com, Seeed, Amazon."), ("India?", "Import.")], "img/rs04b.jpg", "RobStride actuator (same family)"),
    part("5.4 RobStride RS00 and RS05", [
        ("Quantity", "RS00: 5, RS05: 3"), ("Price", "RS00 $125 (~₹11,600); RS05 $110 (~₹10,200)"),
        ("What it does", "Neck pitch and yaw, wrist roll, pitch and yaw. Small, light joints."),
        ("Inside", "Small motor, gear, encoder, driver, CAN. RS05 is rated 5.5 N.m."),
        ("Where to buy", "robstride.com, Seeed, Amazon."), ("India?", "Import.")]),
    part("5.5 RS04 2.5:1 booster gear (designed in RIKO)", [
        ("Quantity", "6 sets"), ("Price", "Estimate ₹25,000–40,000 per set (custom machining)"),
        ("What it does", "Adds 2.5:1 torque on top of the RS04's own 9:1 gear (peak ~291 N.m calculated)."),
        ("Inside", "Sun 48 teeth, 6 planets of 12 teeth, ring 72 teeth, module 1.25, 9.8 mm thick, 560 g. Steel."),
        ("Where to buy", "Machine shops in Ludhiana, Chandigarh or Pune. Get a quote first."), ("India?", "Yes, by local machining. This is RIKO's own part.")], "img/gear.jpg", "Planetary gearbox (generic photo)"),
    PageBreak()]

# ---------- 6 Hands ----------
story += [P("6. Hands", H1),
    part("6.1 BrainCo Revo 2 Pro (2 units, left and right)", [
        ("Quantity", "2"),
        ("Price", "$6,500 each in the workbook (EU shop, ~₹6 lakh). Other sources: $4,200–4,378 (~₹3.9–4.1 lakh). Pair: ₹7.8–12.1 lakh"),
        ("What it does", "Grips with 50 N force, 20 kg payload, closes in 0.65 s, 0.1 mm precision."),
        ("Inside", "6 motors, 11 joints, aerospace aluminium and food-grade polymer. Sensors and gear design are not published. Interface RS485, CAN-FD and EtherCAT (Pro). 9–64 V (the workbook assumes 48 V)."),
        ("Weight", "383 g each"),
        ("Where to buy", "OpenELAB (US, Germany, China), Robots International, Sonny Robotics."),
        ("India?", "No dealer found. Import. This is the most expensive part of the robot.")], "img/revo.jpg", "BrainCo Revo 2 (product photo)"),
    PageBreak()]

# ---------- 7 Computer ----------
story += [P("7. Computer, display and face", H1),
    part("7.1 NVIDIA Jetson T4000 module (main computer)", [
        ("Quantity", "1 module + 1 carrier board (699-pin)"),
        ("Price", "$2,999 at 1000 units (physicalailab.io). Waveshare retail $3,749. NVIDIA's launch price was $1,999 at 1000 units; check which price applies to you."),
        ("What it does", "Runs the walking policy and vision. 1200 FP4 TFLOPS, 64 GB memory, 40–70 W."),
        ("Inside", "Blackwell GPU module. The carrier board provides USB3, Ethernet and NVMe. Developer kit not included."),
        ("Heat", "Plate limit 75 °C. Without a fan it reaches 80–100 °C (calculated), so it needs cooling."),
        ("Where to buy", "NVIDIA partners: Waveshare, Seeed, Edom. India: distributor not verified."),
        ("India?", "Import")], "img/jetson.jpg", "Jetson T4000 module (product photo)"),
    part("7.2 Raspberry Pi Zero 2 W (drives the face screen)", [
        ("Quantity", "1"), ("Price", "~₹2,000–3,000 (estimate)"),
        ("What it does", "Shows the face animation on the 5.5 inch display."),
        ("Inside", "Quad-core ARM, Wi-Fi, Bluetooth, mini HDMI."),
        ("Where to buy", "Robu, Amazon India, Vilros"), ("India?", "Yes")], "img/pi.jpg", "Raspberry Pi Zero 2 W (product photo)"),
    part("7.3 Waveshare 5.5 inch AMOLED HDMI display", [
        ("Quantity", "1"), ("Price", "$122 (~₹11,300)"),
        ("What it does", "The robot's face. 1080 × 1920, capacitive touch."),
        ("Inside", "AMOLED panel, toughened glass, HDMI board, 5 V supply."),
        ("Where to buy", "Waveshare, Amazon, Indian resellers"), ("India?", "Import")], "img/amoled.jpg", "Waveshare 5.5 inch (product photo)"),
    PageBreak()]

# ---------- 8 Power ----------
story += [P("8. Battery and power", H1),
    part("8.1 Molicel INR21700-P50B cells (52 cells, 13S4P)", [
        ("Quantity", "52"), ("Price", "~₹790 each excl. GST (UAVGarage). 52 × ₹790 ≈ ₹41,000. Voltsnamps ~₹859 (incl.)"),
        ("What it does", "Stores 936 Wh (46.8 V, 20 Ah). Continuous discharge up to 60 A."),
        ("Inside", "5000 mAh, 3.6 V, 60 A continuous, 25 A charge. 4 cells in parallel, 13 groups in series."),
        ("Where to buy", "UAVGarage, Voltsnamps (India). Be careful with very cheap listings (for example Indiamart ₹699). Ask for batch codes and a UN38.3 certificate."),
        ("India?", "Yes, from Indian sellers")], "img/cell.jpg", "Molicel P50B (product photo)"),
    part("8.2 Battery management system (BMS), 13S, 60 A+", [
        ("Quantity", "1"), ("Price", "Estimate ₹3,000–8,000"),
        ("What it does", "Balances the cells and protects them from over-voltage, under-voltage, over-current and over-temperature. Talks to the computer over CAN or UART."),
        ("Inside", "BMS board, balance wires, temperature sensors. About 58 g."),
        ("Where to buy", "Amazon, AliExpress, local EV pack shops"), ("India?", "Yes")], "img/bms.jpg", "13S BMS board (product photo)"),
    part("8.3 Battery pack housing", [
        ("Quantity", "1"), ("Price", "Estimate ₹50,000–1,00,000 (excluding cells)"),
        ("What it does", "Holds the cells, the BMS, fuses and the connector. Gives cooling and mechanical protection."),
        ("Inside", "Aluminium housing, cell holders, fuse, main connector."),
        ("Where to buy", "Local battery pack builders"), ("India?", "Yes")], "img/pack.jpg", "48 V battery pack (generic photo)"),
    part("8.4 Contactor, fuses, DC-DC converter, brake resistor, emergency stop", [
        ("Quantity", "1 set"), ("Price", "Estimate ₹15,000–25,000 (set)"),
        ("What it does", "Contactor cuts main power. Fuses: main 60 A, arms 15 A, legs 25 A, neck 5 A, waist 10 A, DC-DC 10 A. DC-DC makes 24, 12 and 5 V (10 A+). Brake resistor absorbs energy returned by motors. Emergency stop opens the contactor."),
        ("Inside", "Custom 48 V board (contactor and 10 fuses, 373 g). DC-DC board (175 g). Brake resistor 100 W."),
        ("Where to buy", "Robu, local electrical shop, Mouser, DigiKey"), ("India?", "Yes")], "img/estop.jpg", "Emergency stop (product photo)"),
    PageBreak()]

# ---------- 9 Structure and screws ----------
story += [P("9. Structure and fasteners", H1),
    part("9.1 Machined aluminium joints and carbon fibre plates", [
        ("Quantity", "29 joints, plus carbon plates"),
        ("Price", "Estimate ₹6–10 lakh (CNC, plus carbon)"),
        ("What it does", "The skeleton: joint housings, brackets, plates. Carries the loads of the joint motors."),
        ("Inside", "Black anodised aluminium joints. Carbon fibre (CFRP) thigh, shin and chest plates. Hardened pins at the gear output."),
        ("Where to buy", "CNC shops in Ludhiana or Chandigarh. Carbon sheet: import or Indian composite shops."),
        ("India?", "Yes for CNC. Carbon is mostly imported.")]),
    part("9.2 Shells and cover", [
        ("Quantity", "One set"), ("Price", "Estimate ₹1–2 lakh for prototype 3D-printed shells. Production moulds cost lakhs."),
        ("What it does", "Gives the robot its look: white panels, graphite pelvis and neck, TPU cuffs and bellows. Covers the wires."),
        ("Where to buy", "3D printing or MJF service, moulding shops in Ludhiana"), ("India?", "Yes")]),
    P("9.3 Screw list", H2),
    P(f"The robot uses <b>{screw_total} screws</b>, counted from the workbook's 'Screws' sheet. Each joint is listed with its screw size, hole circle and number of holes. "
      "Screw length should be the part thickness plus 1.5 × the diameter, and must not exceed the motor's datasheet limit.", B),
    tbl([["Joint or group", "Screws"]] + [[k, str(v)] for k, v in groups.items()] + [["Total", str(screw_total)]],
        [120*mm, 58*mm]),
    Spacer(1, 4),
    tbl([["Screw size", "Count"]] + [[k, str(v)] for k, v in sizes.items()] + [["Total", str(screw_total)]], [120*mm, 58*mm]),
    PageBreak()]

# ---------- 10 Wires ----------
story += [P("10. Wiring", H1),
    P("The full wire list is in the workbook <i>Humanoid_V3_wiring_and_parts.xlsx</i>: 152 wires, 44.8 m total (including 5% extra), and the harness and CAN map. The wiring diagram is in <i>Humanoid_V3_wiring_diagram.pdf</i>.", B),
    tbl([
        ["Fuse / circuit", "Rating (suggested)", "Note"],
        ["Main", "60 A", "Before contactor"],
        ["Arms", "15 A", ""], ["Legs A / B", "25 A each", ""],
        ["Neck", "5 A", ""], ["Waist", "10 A", ""],
        ["DC-DC converter", "10 A", "Before contactor, so the computer stays on at E-stop"],
    ], [50*mm, 45*mm, 83*mm]),
    Spacer(1, 4),
    P("<b>Known issue:</b> two wires press slightly on parts (left hand cable 0.68 mm on the shoulder roll bracket, right hand cable 0.65 mm on the right wrist yaw motor). Add rubber edge guards there.", NOTE),
    PageBreak()]

# ---------- 11 Software and training ----------
story += [P("11. Software and training", H1),
    P("The training package is in <i>training/</i>. It has the walking policy (<i>policy/walk.onnx</i>), a checked model (<i>robot/</i>), MuJoCo and mjlab tasks, Isaac Lab and ROS 2 code, and a laptop guide (<i>LAPTOP_GUIDE.md</i>).", B),
    tbl([
        ["Test (simulation, MuJoCo)", "Result"],
        ["Standing still", "Stands, pelvis 0.845 m"],
        ["Walk commands 0.3 / 0.5 / 0.7 m/s", "0.30 / 0.50 / 0.69 m/s"],
        ["Test lines passed", "115 of 115 (23 conditions × 5 runs)"],
        ["Push tests", "Side 0.6 and 0.8 m/s: 5/5. Side 1.0 m/s: 0/5"],
        ["Slope and load", "Up / down 6°: passed. Carries 4 kg on the torso: passed"],
        ["mjlab check at 0.5 m/s", "0.51 m/s, no falls"],
    ], [80*mm, 98*mm]),
    Spacer(1, 4),
    P("Known weaknesses: turning at 0.4 rad/s gives only 0.27 rad/s. Sideways walking at 0.15 m/s gives 0.12 m/s. On a 5° side slope the robot drifts 0.04 m/s sideways.", NOTE),
    P("The policy was trained on a CPU for 4450 iterations in simulation. It has not been run on the real robot. Ankle motor load in simulation is 61–67% of continuous rating at 0.5–0.7 m/s.", B),
    PageBreak()]

# ---------- 12 Cost ----------
story += [P("12. Cost to build one RIKO", H1),
    tbl([
        ["Part group", "₹ lakh", "Status"],
        ["29 joint motors (RobStride)", "5.18", "Price found (2026)"],
        ["2 hands (Revo 2 Pro)", "7.8 – 12.1", "Price found; range from sources"],
        ["Jetson T4000 module", "2.79", "Price found (1000-unit price)"],
        ["Camera, cells, display", "0.89", "Price found (India listings)"],
        ["Subtotal, priced parts", "~17.7 – 21.0", ""],
        ["Gears, CNC joints, carbon, shells", "~8 – 13", "Estimate"],
        ["Boards, BMS, pack, sensors, cables, screws", "~6 – 9", "Estimate"],
        ["Import duty and courier (15–25%)", "3 – 5", "Estimate"],
        ["Assembly, tools, test rig, safety", "2 – 4", "Estimate"],
        ["Total, one prototype", "~40 – 52", "Excludes the builder's time"],
    ], [72*mm, 40*mm, 66*mm]),
    Spacer(1, 4),
    P("Bulk orders reduce the motor and hand prices. The cost of a second robot is lower than the first because tooling is already paid for.", B),
    P("A ₹1 lakh full robot is not possible with these parts. A ₹55,000–80,000 single-arm test rig is possible (see the separate test-rig plan).", NOTE),
    PageBreak()]

# ---------- 13 Safety and status ----------
story += [P("13. Safety and status (read before building)", H1),
    P("<b>Status:</b> the design, CAD, simulation and training are complete. The physical robot has <u>not</u> been built or tested.", B),
    P("<b>Safety rules:</b>", B),
    P("1. Test every joint on a hanging frame first. An emergency stop makes a standing robot fall.<br/>"
      "2. Keep an emergency stop within reach at all times.<br/>"
      "3. The battery is 48 V and can deliver very high current. Use fuses at the rated values and never short the pack.<br/>"
      "4. Check that each motor stays under its temperature limit (60 °C is a safe working limit for a first test).<br/>"
      "5. Lithium cells: ask for UN38.3 certification and genuine batch codes. Follow your country's rules for shipping and storage.<br/>"
      "6. The depth camera fails above 45 °C room temperature. Keep the room below 38 °C.<br/>"
      "7. Do not use a policy trained in simulation on hardware without first checking it on a single joint.", B),
    P("<b>Known limitations:</b> sensor and control code are not tested on hardware. Hand integration is untested. Some 3D viewer part descriptions are still in Hindi-English.", B),
    PageBreak()]

# ---------- 14 Where to buy ----------
story += [P("14. Where to buy", H1),
    tbl([
        ["Part", "In India?", "Where"],
        ["RobStride motors (RS00, RS03, RS04, RS05, 10P)", "No dealer found", "robstride.com, Seeed, Amazon"],
        ["BrainCo Revo 2 Pro", "No", "OpenELAB, Robots International, Sonny Robotics"],
        ["NVIDIA Jetson T4000 + carrier", "Not verified", "NVIDIA partners: Waveshare, Seeed, Edom"],
        ["Molicel P50B cells", "Yes", "UAVGarage, Voltsnamps (check batch codes)"],
        ["Orbbec Gemini 335", "Yes", "ThinkRobotics, Tanotis, Robu"],
        ["Raspberry Pi Zero 2 W", "Yes", "Robu, Amazon India, Vilros"],
        ["Waveshare 5.5 inch AMOLED", "Import", "Waveshare, Amazon, Indian resellers"],
        ["Fans (Delta 80 mm, Noctua 40 mm)", "Yes", "Amazon India, Robu, Noctua, Newegg"],
        ["Custom PCBs", "Yes", "JLCPCB, PCBWay, local PCB shops"],
        ["BMS, DC-DC, contactor, E-stop", "Yes", "Robu, Amazon India, local electrical shops"],
        ["CNC aluminium, gears", "Yes", "Ludhiana, Chandigarh, Pune machine shops"],
        ["Carbon fibre plate", "Limited", "Import, or Indian composite shops"],
        ["Screws and fasteners", "Yes", "Ludhiana fastener shops"],
        ["Wire and connectors (XT30, GH1.25)", "Yes", "Robu, Mouser, DigiKey"],
    ], [66*mm, 34*mm, 78*mm]),
    PageBreak()]

# ---------- 15 Repository ----------
story += [P("15. Repository contents", H1),
    tbl([
        ["Folder", "What is inside"],
        ["docs/", "This guide, and the engineering spec (Humanoid_V3_engineering_spec.pdf)"],
        ["hardware/cad_2d/", "2D DXF drawings: general arrangement and plates"],
        ["hardware/cad_step/", "STEP files of the full robot and of modules 01–09 (zipped)"],
        ["hardware/wiring/", "Wiring and parts workbook (7 sheets), wiring diagram PDF"],
        ["hardware/mujoco/", "MuJoCo model of the robot"],
        ["viewer/", "RIKO_viewer.html: 3D viewer (open in Chrome or Edge, works offline)"],
        ["renders/", "CAD renders of the robot"],
        ["training/", "Walking policy, training code, MuJoCo and mjlab tasks, ROS 2 code, laptop guide"],
        ["source/", "Python scripts that generate the CAD, wiring and drawings"],
    ], [42*mm, 136*mm]),
    Spacer(1, 6),
    P("Licence: MIT. Third-party photos in this guide belong to their owners and are shown only to identify parts. Replace them before any commercial use. RobStride and BrainCo names and specifications are used for reference only.", NOTE),
    ]

def on_page(c, d):
    c.saveState(); c.setFont("DV", 7.2); c.setFillColor(colors.grey)
    c.drawString(15*mm, 9*mm, "RIKO humanoid: open source build guide. Design and simulation only. Prices are 2026 listings or estimates.")
    c.drawRightString(195*mm, 9*mm, f"Page {d.page}")
    c.restoreState()

doc = Doc("/home/user/RIKO/docs/RIKO_Build_Guide.pdf", pagesize=A4, leftMargin=15*mm, rightMargin=15*mm,
          topMargin=14*mm, bottomMargin=16*mm, title="RIKO Humanoid Build Guide", author="RIKO project")
doc.addPageTemplates([PageTemplate(id="p", frames=[Frame(doc.leftMargin, doc.bottomMargin, doc.width, doc.height, id="f")], onPage=on_page)])
doc.multiBuild(story)
print("screws", screw_total, sizes)
