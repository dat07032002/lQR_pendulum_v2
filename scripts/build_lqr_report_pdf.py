"""Build the verified technical report for the moving-board LQR project."""

from __future__ import annotations

import json
from datetime import date
from pathlib import Path

from reportlab.lib import colors
from reportlab.lib.enums import TA_CENTER, TA_LEFT
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle, getSampleStyleSheet
from reportlab.lib.units import mm
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfbase import pdfmetrics
from reportlab.platypus import (
    BaseDocTemplate,
    Frame,
    Image,
    KeepTogether,
    PageBreak,
    PageTemplate,
    Paragraph,
    Spacer,
    Table,
    TableStyle,
)


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "output" / "pdf" / "furuta_moving_board_lqr_report.pdf"
ARTIFACTS = ROOT / "artifacts" / "moving_board_lqr"

NAVY = colors.HexColor("#17324D")
BLUE = colors.HexColor("#246B9E")
TEAL = colors.HexColor("#278C82")
ORANGE = colors.HexColor("#D47A38")
PALE_BLUE = colors.HexColor("#EAF2F8")
PALE_TEAL = colors.HexColor("#E9F5F2")
PALE_ORANGE = colors.HexColor("#FFF1E7")
INK = colors.HexColor("#25313B")
MUTED = colors.HexColor("#667684")
GRID = colors.HexColor("#CCD6DE")
WHITE = colors.white


def load_summary(name: str) -> dict:
    path = ARTIFACTS / name / "summary.json"
    return json.loads(path.read_text(encoding="utf-8"))


def styles() -> dict[str, ParagraphStyle]:
    base = getSampleStyleSheet()
    return {
        "title": ParagraphStyle(
            "Title",
            parent=base["Title"],
            fontName="Helvetica-Bold",
            fontSize=27,
            leading=32,
            textColor=WHITE,
            alignment=TA_LEFT,
            spaceAfter=8 * mm,
        ),
        "subtitle": ParagraphStyle(
            "Subtitle",
            parent=base["Normal"],
            fontName="Helvetica",
            fontSize=12,
            leading=17,
            textColor=colors.HexColor("#D7E6F2"),
        ),
        "h1": ParagraphStyle(
            "H1",
            parent=base["Heading1"],
            fontName="Helvetica-Bold",
            fontSize=19,
            leading=23,
            textColor=NAVY,
            spaceBefore=1 * mm,
            spaceAfter=5 * mm,
        ),
        "h2": ParagraphStyle(
            "H2",
            parent=base["Heading2"],
            fontName="Helvetica-Bold",
            fontSize=12.5,
            leading=16,
            textColor=BLUE,
            spaceBefore=4 * mm,
            spaceAfter=2 * mm,
        ),
        "body": ParagraphStyle(
            "Body",
            parent=base["BodyText"],
            fontName="Helvetica",
            fontSize=9.4,
            leading=13.2,
            textColor=INK,
            spaceAfter=2.4 * mm,
        ),
        "small": ParagraphStyle(
            "Small",
            parent=base["BodyText"],
            fontName="Helvetica",
            fontSize=7.8,
            leading=10.4,
            textColor=MUTED,
        ),
        "callout": ParagraphStyle(
            "Callout",
            parent=base["BodyText"],
            fontName="Helvetica-Bold",
            fontSize=10.5,
            leading=15,
            textColor=NAVY,
        ),
        "code": ParagraphStyle(
            "Code",
            parent=base["Code"],
            fontName="Courier",
            fontSize=7.8,
            leading=10.5,
            textColor=INK,
        ),
        "table": ParagraphStyle(
            "Table",
            parent=base["BodyText"],
            fontName="Helvetica",
            fontSize=7.6,
            leading=9.5,
            textColor=INK,
        ),
        "table_header": ParagraphStyle(
            "TableHeader",
            parent=base["BodyText"],
            fontName="Helvetica-Bold",
            fontSize=7.5,
            leading=9.2,
            textColor=WHITE,
            alignment=TA_LEFT,
        ),
        "center": ParagraphStyle(
            "Center",
            parent=base["BodyText"],
            fontName="Helvetica-Bold",
            fontSize=8,
            leading=10,
            textColor=INK,
            alignment=TA_CENTER,
        ),
    }


def P(text: str, style: ParagraphStyle) -> Paragraph:
    return Paragraph(text, style)


def bullet(text: str, s: dict[str, ParagraphStyle]) -> Paragraph:
    return Paragraph(f"&nbsp;&nbsp;- {text}", s["body"])


def callout(text: str, s: dict[str, ParagraphStyle], color=PALE_TEAL) -> Table:
    table = Table([[P(text, s["callout"])]], colWidths=[171 * mm])
    table.setStyle(
        TableStyle(
            [
                ("BACKGROUND", (0, 0), (-1, -1), color),
                ("BOX", (0, 0), (-1, -1), 0.8, TEAL),
                ("LEFTPADDING", (0, 0), (-1, -1), 5 * mm),
                ("RIGHTPADDING", (0, 0), (-1, -1), 5 * mm),
                ("TOPPADDING", (0, 0), (-1, -1), 4 * mm),
                ("BOTTOMPADDING", (0, 0), (-1, -1), 4 * mm),
            ]
        )
    )
    return table


def styled_table(
    rows: list[list], widths: list[float], s: dict[str, ParagraphStyle], repeat: int = 1
) -> Table:
    converted = []
    for row_index, row in enumerate(rows):
        style = s["table_header"] if row_index == 0 else s["table"]
        converted.append([cell if hasattr(cell, "wrap") else P(str(cell), style) for cell in row])
    table = Table(converted, colWidths=widths, repeatRows=repeat, hAlign="LEFT")
    table.setStyle(
        TableStyle(
            [
                ("BACKGROUND", (0, 0), (-1, 0), NAVY),
                ("GRID", (0, 0), (-1, -1), 0.45, GRID),
                ("VALIGN", (0, 0), (-1, -1), "TOP"),
                ("LEFTPADDING", (0, 0), (-1, -1), 2.2 * mm),
                ("RIGHTPADDING", (0, 0), (-1, -1), 2.2 * mm),
                ("TOPPADDING", (0, 0), (-1, -1), 1.8 * mm),
                ("BOTTOMPADDING", (0, 0), (-1, -1), 1.8 * mm),
                ("ROWBACKGROUNDS", (0, 1), (-1, -1), [WHITE, colors.HexColor("#F6F8FA")]),
            ]
        )
    )
    return table


def architecture_table(s: dict[str, ParagraphStyle]) -> Table:
    labels = [
        "Encoder +<br/>board IMU",
        "Gravity<br/>planner",
        "Hybrid<br/>supervisor",
        "LQI voltage<br/>controller",
        "Delayed motor<br/>+ MuJoCo plant",
    ]
    colors_row = [PALE_BLUE, PALE_TEAL, PALE_ORANGE, PALE_BLUE, PALE_TEAL]
    cells = []
    for index, label in enumerate(labels):
        cells.append(P(label, s["center"]))
        if index < len(labels) - 1:
            cells.append(P("->", s["center"]))
    widths = [28 * mm, 6 * mm, 28 * mm, 6 * mm, 28 * mm, 6 * mm, 28 * mm, 6 * mm, 35 * mm]
    table = Table([cells], colWidths=widths, rowHeights=[20 * mm])
    commands = [("VALIGN", (0, 0), (-1, -1), "MIDDLE")]
    box_columns = [0, 2, 4, 6, 8]
    for color, column in zip(colors_row, box_columns):
        commands.extend(
            [
                ("BACKGROUND", (column, 0), (column, 0), color),
                ("BOX", (column, 0), (column, 0), 0.8, BLUE),
            ]
        )
    table.setStyle(TableStyle(commands))
    return table


class ReportDoc(BaseDocTemplate):
    def __init__(self, filename: str, **kwargs) -> None:
        super().__init__(filename, pagesize=A4, **kwargs)
        frame = Frame(19 * mm, 17 * mm, 172 * mm, 260 * mm, id="main")
        self.addPageTemplates(PageTemplate(id="report", frames=frame, onPage=self.decorate))

    @staticmethod
    def decorate(canvas, doc) -> None:
        width, height = A4
        if doc.page == 1:
            canvas.setFillColor(NAVY)
            canvas.rect(0, 0, width, height, stroke=0, fill=1)
            return
        canvas.saveState()
        canvas.setStrokeColor(GRID)
        canvas.line(19 * mm, 14 * mm, width - 19 * mm, 14 * mm)
        canvas.setFont("Helvetica", 7.5)
        canvas.setFillColor(MUTED)
        canvas.drawString(19 * mm, 9.5 * mm, "Furuta moving-board classical control")
        canvas.drawRightString(width - 19 * mm, 9.5 * mm, f"Page {doc.page}")
        canvas.restoreState()


def build_story() -> list:
    s = styles()
    story: list = []

    # Cover
    story.extend(
        [
            Spacer(1, 43 * mm),
            P("Furuta Pendulum:<br/>Moving-Board LQR Control", s["title"]),
            P(
                "Design, implementation, measured-I/O integration, and MuJoCo validation",
                s["subtitle"],
            ),
            Spacer(1, 24 * mm),
            Table(
                [
                    [P("CONTROL", s["small"]), P("Energy shaping + moving-equilibrium LQI", s["subtitle"])],
                    [P("SENSING", s["small"]), P("Encoders + board IMU roll/pitch", s["subtitle"])],
                    [P("VALIDATION", s["small"]), P("Nonlinear MuJoCo with characterized I/O", s["subtitle"])],
                    [P("STATUS", s["small"]), P("Nominal moving-board profiles pass", s["subtitle"])],
                ],
                colWidths=[31 * mm, 116 * mm],
                style=TableStyle(
                    [
                        ("LINEBELOW", (0, 0), (-1, -2), 0.35, colors.HexColor("#54728C")),
                        ("VALIGN", (0, 0), (-1, -1), "MIDDLE"),
                        ("TOPPADDING", (0, 0), (-1, -1), 3.5 * mm),
                        ("BOTTOMPADDING", (0, 0), (-1, -1), 3.5 * mm),
                        ("TEXTCOLOR", (0, 0), (-1, -1), WHITE),
                    ]
                ),
            ),
            Spacer(1, 34 * mm),
            P(f"Prepared {date.today().isoformat()}", s["subtitle"]),
            P("Project: C:/Users/thanh/Desktop/furuta_classical_control", s["small"]),
            PageBreak(),
        ]
    )

    # Executive summary
    story.extend(
        [
            P("1. Executive summary", s["h1"]),
            callout(
                "Outcome: the pendulum swings up from hanging, hands off to a newly derived LQI regulator, and remains balanced during nominal roll/pitch board motion while using the existing measured sensor and actuator characteristics.",
                s,
            ),
            Spacer(1, 5 * mm),
            P(
                "This is a separate classical-control project. It does not reuse the unrelated LQR implementation that was previously rejected. The successful RL project is used only as the source of measured plant and I/O parameters and as a future comparison benchmark.",
                s["body"],
            ),
            P("What was implemented", s["h2"]),
            bullet("An independent nonlinear Furuta model with a two-axis moving board in MuJoCo.", s),
            bullet("Energy-shaping swing-up with a mode supervisor and cable safety guard.", s),
            bullet("A discrete LQR derived from a fresh upright linearization, augmented with arm-position integral action (LQI).", s),
            bullet("An IMU-based gravity-equilibrium planner for simultaneous roll and pitch.", s),
            bullet("The existing encoder filtering, IMU sampling/latency/error, action delay, and actuator lag model.", s),
            bullet("Automated evaluation, machine-readable traces, plots, unit tests, and an interactive MuJoCo viewer.", s),
            P("Current conclusion", s["h2"]),
            P(
                "All six nominal profiles documented here pass, including the requested +/-10 deg two-axis profile at doubled frequency. The fastest case reaches 6.02 deg RMS true-vertical error and remains below 10 deg for 97.3% of its final evaluation window. The combined randomized capture test is not yet reliable, so this report is a simulation design record rather than a hardware-release certificate.",
                s["body"],
            ),
            PageBreak(),
        ]
    )

    # Architecture
    story.extend(
        [
            P("2. Controller architecture", s["h1"]),
            P(
                "The system is hybrid because one linear controller cannot stabilize the pendulum from the downward state. Energy shaping first injects energy. Near upright, the supervisor transfers control to the local LQI balance regulator.",
                s["body"],
            ),
            Spacer(1, 2 * mm),
            architecture_table(s),
            Spacer(1, 5 * mm),
            P("Signals available to the controller", s["h2"]),
            styled_table(
                [
                    ["Signal", "Source", "Use"],
                    ["Arm angle and rate", "Arm encoder + filtered derivative", "Cable-aware arm regulation and swing-up centering"],
                    ["Pole angle and rate", "Pole encoder + filtered derivative", "Energy calculation, capture test, and balance state"],
                    ["Board roll and pitch", "Board-mounted IMU", "Gravity-aligned equilibrium reference"],
                    ["Board commands", "Not provided", "The controller has no preview of future board motion"],
                ],
                [42 * mm, 49 * mm, 80 * mm],
                s,
            ),
            P("Supervisor modes", s["h2"]),
            styled_table(
                [
                    ["Mode", "Purpose", "Transition"],
                    ["SWING_UP", "Energy pumping with arm-centering feedback", "Enter LQR after angle/rate capture confirmation"],
                    ["LQR_BALANCE", "Track gravity-aligned moving equilibrium", "Return to swing-up if pole error leaves the exit region"],
                    ["SAFE", "Command zero voltage", "Entered at the hard arm-travel limit"],
                ],
                [34 * mm, 72 * mm, 65 * mm],
                s,
            ),
            P(
                "The arm state is deliberately not wrapped modulo 2*pi. A full revolution is physically different on a wired mechanism because it consumes cable travel.",
                s["body"],
            ),
            PageBreak(),
        ]
    )

    # Model and LQR
    story.extend(
        [
            P("3. Mathematical model and LQI design", s["h1"]),
            P("Local state", s["h2"]),
            P(
                "The balance state is x = [phi, theta, phi_dot, theta_dot]^T, where phi is arm azimuth and theta = 0 is pendulum upright relative to the board. The controller runs at 200 Hz (dt = 0.005 s).",
                s["body"],
            ),
            P("Fresh discrete linearization", s["h2"]),
            P(
                "MuJoCo is finite-differenced around the level-board upright equilibrium. Coulomb friction is removed only during differentiation because its derivative is undefined at zero speed; measured friction remains active in nonlinear validation.",
                s["body"],
            ),
            Table(
                [[P("x[k+1] = A x[k] + B u[k]", s["code"])], [P("u = motor voltage", s["code"])]],
                colWidths=[120 * mm],
                style=TableStyle(
                    [
                        ("BACKGROUND", (0, 0), (-1, -1), colors.HexColor("#F2F5F7")),
                        ("BOX", (0, 0), (-1, -1), 0.6, GRID),
                        ("LEFTPADDING", (0, 0), (-1, -1), 4 * mm),
                        ("TOPPADDING", (0, 0), (-1, -1), 2 * mm),
                        ("BOTTOMPADDING", (0, 0), (-1, -1), 2 * mm),
                    ]
                ),
            ),
            P("Integral augmentation", s["h2"]),
            P(
                "A tilted board creates a nearly constant gravity torque about the arm axis. Plain LQR has no memory and produced steady drift. One arm-position integral state eta is therefore added: eta[k+1] = eta[k] + dt*(phi - phi_ref). Integrating only arm position avoids competing integral states in this single-input plant.",
                s["body"],
            ),
            P("Control law", s["h2"]),
            P(
                "u[k] = -K [e_phi, e_theta, e_phi_dot, e_theta_dot, eta]^T",
                s["code"],
            ),
            P(
                "K = [-5.577373, -45.897550, -1.410271, -3.175279, -1.601966]",
                s["code"],
            ),
            styled_table(
                [
                    ["Design item", "Value"],
                    ["Q diagonal", "[100, 200, 0.5, 5, 10]"],
                    ["R", "0.50"],
                    ["Voltage limit", "+/-8.5 V"],
                    ["Command slew limit", "1.0 V per 5 ms tick"],
                    ["Integral limit", "+/-2 rad*s"],
                ],
                [75 * mm, 55 * mm],
                s,
            ),
            P(
                "This is called LQI because LQR is applied to an augmented state containing an integral. It remains a classical linear-quadratic design.",
                s["body"],
            ),
            PageBreak(),
        ]
    )

    # Planner + swingup
    story.extend(
        [
            P("4. Moving-board equilibrium and swing-up", s["h1"]),
            P("Gravity-equilibrium planner", s["h2"]),
            P(
                "The IMU measures board roll r and pitch p. Using the same nested-gimbal convention as MuJoCo, the world-from-board rotation is R = Rx(r) Ry(p). World up expressed in board coordinates is g_b = R^T [0, 0, 1]^T.",
                s["body"],
            ),
            P(
                "The pendulum hinge axis at arm angle phi is h(phi) = [-cos(phi), -sin(phi), 0]^T. Exact gravity alignment is possible when h(phi_ref)^T g_b = 0. The planner therefore selects phi_ref perpendicular to the horizontal projection of g_b, then computes theta_ref by projecting world up into the pole hinge plane.",
                s["body"],
            ),
            styled_table(
                [
                    ["Planner protection", "Value", "Reason"],
                    ["Arm-reference interval", "+/-120 deg", "Choose equivalent hinge branches without accumulating turns"],
                    ["Arm-reference rate", "30 deg/s", "Remain stable with measured IMU latency"],
                    ["Level deadband", "1.5 deg", "Cover characterized mounting/tare uncertainty near level"],
                    ["Reference-rate filter", "0.25 new-sample weight", "Smooth sample-and-hold reference derivatives"],
                ],
                [48 * mm, 40 * mm, 83 * mm],
                s,
            ),
            P("Energy-shaping swing-up", s["h2"]),
            P(
                "The swing-up energy is E = 0.5*Jp*theta_dot^2 + m*g*l*cos(theta). The desired upright energy is Ed = m*g*l. Voltage is selected from the energy error and swing phase, with physical arm-position and arm-rate feedback to limit cable consumption.",
                s["body"],
            ),
            P(
                "The characterized delay and motor lag changed the required swing-up trajectory. The validated hanging-start configuration uses energy gain 2500, a 2.0 V kick for 0.10 s, arm-position gain 0.15, and arm-rate gain 0.08. Nominal LQR capture occurs at approximately 0.63 s.",
                s["body"],
            ),
            callout(
                "Design lesson: the balance LQI was not the only timing-sensitive element. Sensor filtering and actuator lag materially changed the swing-up handoff and equilibrium-reference bandwidth.",
                s,
                PALE_ORANGE,
            ),
            PageBreak(),
        ]
    )

    # measured params
    story.extend(
        [
            P("5. Existing measurements reused", s["h1"]),
            P(
                "No new measurement campaign was performed. The following values were transferred from the successful local project and its sysid, firmware, and BNO086 model.",
                s["body"],
            ),
            styled_table(
                [
                    ["Category", "Parameter", "Value used"],
                    ["Motor", "Torque per commanded volt", "0.0127 N*m/V"],
                    ["Arm", "Effective inertia", "6.50e-5 kg*m^2"],
                    ["Arm", "Viscous damping", "9.44213e-4 N*m*s/rad"],
                    ["Arm", "Coulomb friction", "6.85382e-3 N*m"],
                    ["Pole", "Energy-model inertia", "4.8709e-5 kg*m^2"],
                    ["Pole", "Viscous damping", "3.41989e-5 N*m*s/rad"],
                    ["Pole", "Coulomb friction", "1.64973e-4 N*m"],
                    ["Timing", "Controller period / action delay", "5 ms / 1 control step"],
                    ["Encoders", "Velocity EMA new-sample weight", "0.50 (about 5 ms lag)"],
                    ["IMU", "Orientation report rate", "100 Hz"],
                    ["IMU", "Latency model", "3.7 ms base + 2-3 ms orientation path"],
                    ["IMU", "Orientation noise", "0.012 deg"],
                    ["IMU", "Mounting + tare bounds", "0.5 deg + 0.5 deg per modeled axis"],
                    ["Actuator", "Nominal first-order lag", "6 ms midpoint of existing 3-9 ms range"],
                ],
                [32 * mm, 72 * mm, 67 * mm],
                s,
            ),
            Spacer(1, 3 * mm),
            P(
                "Qualification note: the 3.7 ms absolute gyro latency is manufacturer-based in the existing model; hardware characterization measured orientation arriving an additional 2-3 ms behind gyro. The 6 ms actuator value is a nominal midpoint of the existing robustness range, not a separately identified point estimate.",
                s["small"],
            ),
            PageBreak(),
        ]
    )

    # results table and plot
    names = [
        "static_roll_10",
        "static_pitch_10",
        "static_roll_10_pitch_-10",
        "sine_roll",
        "sine_two_axis",
        "sine_two_axis_fast",
    ]
    labels = {
        "static_roll_10": "Static roll +10 deg",
        "static_pitch_10": "Static pitch +10 deg",
        "static_roll_10_pitch_-10": "Static roll +10 / pitch -10 deg",
        "sine_roll": "Roll +/-8 deg, 0.15 Hz",
        "sine_two_axis": "Roll +/-7 at 0.10 Hz; pitch +/-5 at 0.13 Hz",
        "sine_two_axis_fast": "Roll/pitch +/-10 deg at 0.20/0.26 Hz",
    }
    summaries = [load_summary(name) for name in names]
    result_rows = [["Profile", "RMS", "p95", "<10 deg", "Max arm"]]
    for name, summary in zip(names, summaries):
        result_rows.append(
            [
                labels[name],
                f"{summary['final_vertical_rms_deg']:.2f} deg",
                f"{summary['final_vertical_p95_deg']:.2f} deg",
                f"{100.0 * summary['final_under_10deg_fraction']:.1f}%",
                f"{summary['max_abs_arm_deg']:.1f} deg",
            ]
        )
    story.extend(
        [
            P("6. MuJoCo validation results", s["h1"]),
            P(
                "Every nominal case starts exactly hanging, uses the characterized I/O pipeline, captures LQI, and then applies board motion. Success requires final LQI mode, at least 90% of the final window below 10 deg true-vertical error, and no 300 deg arm-limit violation.",
                s["body"],
            ),
            styled_table(result_rows, [74 * mm, 22 * mm, 22 * mm, 24 * mm, 29 * mm], s),
            Spacer(1, 5 * mm),
            P("Nominal two-axis trace", s["h2"]),
            Image(str(ARTIFACTS / "sine_two_axis" / "trace.png"), width=166 * mm, height=103 * mm),
            P(
                "The trace shows true-vertical error, measured board angles, and arm/reference motion. Board commands are not exposed to the controller.",
                s["small"],
            ),
            PageBreak(),
        ]
    )

    # Fast result
    fast = summaries[-1]
    story.extend(
        [
            P("7. Requested +/-10 deg doubled-speed test", s["h1"]),
            callout(
                f"PASS: 6.02 deg RMS, 9.82 deg p95, {100.0 * fast['final_under_10deg_fraction']:.1f}% below 10 deg, and {fast['max_abs_arm_deg']:.1f} deg maximum arm travel.",
                s,
            ),
            Spacer(1, 4 * mm),
            styled_table(
                [
                    ["Axis", "Amplitude", "Frequency", "Period", "Maximum sine speed"],
                    ["Roll", "+/-10 deg", "0.20 Hz", "5.00 s", "12.57 deg/s"],
                    ["Pitch", "+/-10 deg", "0.26 Hz", "3.85 s", "16.34 deg/s"],
                ],
                [28 * mm, 35 * mm, 34 * mm, 34 * mm, 40 * mm],
                s,
            ),
            P(
                "A two-second half-cosine amplitude ramp prevents the pitch phase offset from creating an artificial 4.8 deg command step at motion onset. This preserves the requested steady-state amplitude and frequency while testing a physically meaningful transition.",
                s["body"],
            ),
            Image(str(ARTIFACTS / "sine_two_axis_fast" / "trace.png"), width=166 * mm, height=103 * mm),
            P(
                "This is the fastest documented nominal profile. Its reduced margin relative to the slower profiles is visible in the larger true-vertical error.",
                s["small"],
            ),
            PageBreak(),
        ]
    )

    # Limitations/reproduce
    story.extend(
        [
            P("8. Limits, files, and reproduction", s["h1"]),
            P("What is demonstrated", s["h2"]),
            bullet("End-to-end hanging swing-up, capture, and moving-board balance in nonlinear MuJoCo.", s),
            bullet("Controller operation with the existing characterized nominal sensor and actuator pipeline.", s),
            bullet("Cable-aware arm error, bounded equilibrium branch selection, voltage limits, and a hard safety mode.", s),
            P("What is not yet demonstrated", s["h2"]),
            bullet("Reliable combined random plant and sensor-error capture across all seeds.", s),
            bullet("A certified operating envelope for board amplitudes, rates, and accelerations.", s),
            bullet("Hardware-in-the-loop or physical-rig validation of this new controller.", s),
            P(
                "The main unresolved weakness is delayed-state capture robustness. Once a good capture is obtained, nominal moving-board balance is strong; some combined randomized trials reach the LQI region with unfavorable phase/rate and then consume cable travel. This is a controller-design issue, not a request for new measurements.",
                s["body"],
            ),
            P("Primary implementation files", s["h2"]),
            styled_table(
                [
                    ["File", "Purpose"],
                    ["src/furuta_control/lqr.py", "Gravity planner and augmented LQR/LQI"],
                    ["src/furuta_control/hybrid_lqr.py", "Energy-shaping/LQI supervisor"],
                    ["src/furuta_control/characterized_io.py", "Existing measured I/O effects"],
                    ["src/furuta_control/sim.py", "MuJoCo state contract and nonlinear stepping"],
                    ["scripts/evaluate_moving_board_lqr.py", "Reproducible metrics, traces, and plots"],
                    ["scripts/view_moving_board_lqr.py", "Interactive real-time viewer"],
                ],
                [73 * mm, 98 * mm],
                s,
            ),
            P("Commands", s["h2"]),
            P(
                "cd C:/Users/thanh/Desktop/furuta_classical_control<br/>"
                "python -m unittest discover -s tests -v<br/>"
                "python scripts/evaluate_moving_board_lqr.py<br/>"
                "python scripts/view_moving_board_lqr.py --profile sine-two-axis-fast",
                s["code"],
            ),
            P("Source provenance", s["h2"]),
            P(
                "Measured values originate from tilt_pendulum_2d/sysid.json, rl/bno086.py, rl/furuta_env_2d.py, and firmware/furuta_foc/furuta_foc.ino. Generated evaluation data are stored under artifacts/moving_board_lqr/.",
                s["small"],
            ),
        ]
    )
    return story


def main() -> None:
    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    doc = ReportDoc(
        str(OUTPUT),
        title="Furuta Pendulum Moving-Board LQR Control",
        author="Codex with Thanh",
        subject="Classical-control design and MuJoCo validation report",
        leftMargin=19 * mm,
        rightMargin=19 * mm,
        topMargin=17 * mm,
        bottomMargin=17 * mm,
    )
    doc.build(build_story())
    print(OUTPUT)


if __name__ == "__main__":
    main()
