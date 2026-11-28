"""Robocar — single-board wiring schematic.

XIAO ESP32-S3 Sense driving everything via an I2C multiplexer:
  - TCA9548A ch0 → PCA9685 → 2x RGB LEDs, 2x SG90 servos, TB6612FNG → motors
  - TCA9548A ch1 → SSD1306 OLED
  - TCA9548A ch2 → MCP23017 GPIO expander (optional; no roles assigned yet)
  - TCA9548A ch3 / ch4 → RCWL-1601 rangefinders, front / rear, in I2C mode
  - TCA9548A ch5 / ch6 → VL53L4CD ToF cliff sensors, front left / right
Direct GPIO: STBY (motor enable), piezo, the mux's active-low RST,
and I2S (D8-D10) → MAX98357A → speaker for the robot's voice (ADR-019).
On-module, drawn dashed: the Sense board's PDM microphone (GPIO42/41).
Standalone between a rail tag and ground: the suggested capacitors C1-C6
(#628), which no breakout carries.

Every board with a vendor-sourced layout is drawn physically (#495): the
XIAO, TCA9548A, PCA9685, TB6612FNG and MAX98357A show every pad of their real
headers, on the real edge, in the real order, as seen from the component side,
read from docs/reference/boards/. None of them is rotated or mirrored — that
would draw a board nobody can hold — so placement works around the boards'
own pin order rather than choosing it. The two RCWL-1601s are drawn from their
board page too, which was read from the listing's photos rather than a vendor
board file (none is published). The SSD1306 and MCP23017 keep schematic
symbols: no vendor board file identifies the modules fitted.

Every MCU wire and every pin label is read from the hardware join (#462,
ADR-021) at render time: packages/robotics/robocar/hardware.toml says which part
pin each pin role is wired to, main/pin_config.h which GPIO the role is, and
the board reference which header pad that GPIO is. Placement, net order and
net colour stay hand-authored here.
"""

import sys
from pathlib import Path
from typing import NamedTuple

import schemdraw
import schemdraw.elements as elm
from components import (
    max98357a,
    mcp23017,
    pca9685,
    pdm_microphone,
    rcwl1601,
    ssd1306_oled,
    tb6612fng,
    tca9548a,
    vl53l4cd,
    xiao_esp32s3_sense,
)
from hardware_nets import JoinedNets
from routing import Router, net_color

_REPO = Path(__file__).resolve().parents[3]
if str(_REPO / "tools") not in sys.path:
    sys.path.insert(0, str(_REPO / "tools"))
from hardware import HardwareModel, join  # noqa: E402

PROJECT = _REPO / "packages/robotics/robocar"


# PCA9685 channel -> TB6612FNG pin. The channel half is the firmware's; the
# pin half is which motor-driver input each define says it drives.
MOTOR_LINES = (
    ("MOTOR_RIGHT_PWM_CHANNEL", "PWMA"),
    ("MOTOR_RIGHT_IN2_CHANNEL", "AIN2"),
    ("MOTOR_RIGHT_IN1_CHANNEL", "AIN1"),
    ("MOTOR_LEFT_IN1_CHANNEL", "BIN1"),
    ("MOTOR_LEFT_IN2_CHANNEL", "BIN2"),
    ("MOTOR_LEFT_PWM_CHANNEL", "PWMB"),
)
LED_CHANNELS = (
    "LED_LEFT_R_CHANNEL",
    "LED_LEFT_G_CHANNEL",
    "LED_LEFT_B_CHANNEL",
    "LED_RIGHT_R_CHANNEL",
    "LED_RIGHT_G_CHANNEL",
    "LED_RIGHT_B_CHANNEL",
)
SERVO_CHANNELS = ("SERVO_PAN_CHANNEL", "SERVO_TILT_CHANNEL")


class SuggestedCap(NamedTuple):
    """A capacitor the builder adds; none of these is on a breakout (#628)."""

    ref: str
    value: str
    rating: str
    rail: str
    part_pin: str
    polar: bool
    recommended: bool


# Read from the vendor board files and datasheets, not recalled; WIRING.md's
# "Suggested capacitors" section carries the sources row by row, and
# test_components.py holds that table and the build guide to this list.
#
# The bulk electrolytics sit on the three 5 V transient loads, each fed by its
# own jumper run from the LM2596 — the "long input traces" the MAX98357A
# datasheet asks additional bulk for. Every breakout already carries the
# datasheet's own 10 uF (TB6612FNG VM: 0.1 + 10 uF; MAX98357A VDD: 0.1 +
# 10 uF); the PCA9685 leaves its V+ electrolytic footprint empty for the
# builder. 16 V: the rail cannot exceed the 8.4 V pack it is bucked from.
#
# The ceramics are the smaller half of TI's "larger plus smaller" bypass pair:
# the Adafruit PCA9685 and TCA9548A boards fit a 10 uF on VCC and nothing
# smaller. The MCP23017 module is unidentified (#662), so whether it has one
# is unknown; Microchip's datasheet names no value, and 100 nF is generic
# practice.
SUGGESTED_CAPS = (
    SuggestedCap("C1", "470 µF", "16 V", "+5V", "PCA9685 V+", True, True),
    SuggestedCap("C2", "470 µF", "16 V", "+5V", "TB6612FNG VM", True, True),
    SuggestedCap("C3", "470 µF", "16 V", "+5V", "MAX98357A Vin", True, True),
    SuggestedCap("C4", "100 nF", "ceramic", "+3V3", "PCA9685 VCC", False, False),
    SuggestedCap("C5", "100 nF", "ceramic", "+3V3", "TCA9548A VIN", False, False),
    SuggestedCap("C6", "100 nF", "ceramic", "+3V3", "MCP23017 VCC", False, False),
)


def _suggested_cap(d, cap: SuggestedCap, top) -> None:
    """``cap`` standing between its rail tag at ``top`` and ground below it.

    Drawn standalone rather than on the pin's own tag: the rail symbol names
    the net, and the label says which pin to fit it at. Hanging each one off
    its pin would put a capacitor body in every crowded power-pin row.
    """
    d.add(elm.Vdd().at(top).label(cap.rail).color(net_color("power")))
    text = f"{cap.ref} {cap.value}\n{cap.rating}\nat {cap.part_pin}"
    # Drawn downward, the element's "bot" side is the drawing's right.
    body = d.add(
        elm.Capacitor(polar=cap.polar)
        .down(1.5)
        .at(top)
        .label(text, loc="bot", fontsize=10)
    )
    d.add(elm.Ground().at(body.end).color(net_color("ground")))


def _tag(
    d, pin, direction: str, length: float, kind: str, label: str = "", loc: str = "top"
) -> None:
    """A power or ground tag on ``pin``, leading ``direction`` for ``length``.

    ``loc`` places a power tag's label; ``"top"`` by default.
    """
    line = getattr(elm.Line(), direction)(length).at(pin)
    d.add(line.color(net_color("power" if kind == "power" else "ground")))
    if kind == "power":
        d.add(elm.Vdd().label(label, loc=loc).color(net_color("power")))
    else:
        d.add(elm.Ground().color(net_color("ground")))


def _stubs(d, ic, pads, label: str, net: str) -> None:
    """Short leads down from PCA9685 channel pads, one label for the group."""
    xs = []
    for pad in pads:
        point = ic[pad]
        d.add(elm.Arrow().down(1.0).at(point).color(net_color(net)))
        xs.append(point[0])
    y = ic[pads[0]][1] - 1.0
    d.add(
        elm.Label()
        .at(((min(xs) + max(xs)) / 2, y - 0.45))
        .label(label, fontsize=10, color=net_color(net))
    )


def draw(model: HardwareModel | None = None) -> schemdraw.Drawing:
    """Draw the schematic from ``model``, by default robocar's live join.

    Taking the model as an argument lets a test hand in a join with one net
    added, and see the render refuse it.
    """
    if model is None:
        model = join(PROJECT)

    def value(macro: str) -> int:
        """A numeric ``#define`` from the project's headers (``0x40`` included)."""
        return int(model.defines[macro], 0)

    # A PCA9685 channel's pad is named by its number, which comes from the
    # firmware, not from this file: a renumbered channel in pin_config.h moves
    # the wire to the new pad instead of leaving the drawing on the old one.
    # The mux channels' pad pairs come from the join (nets.bus_ends).
    def channel(macro: str) -> str:
        return str(value(macro))

    d = schemdraw.Drawing(show=False)
    d.config(unit=2.0, fontsize=11)

    # === Components first, so every net below routes with full obstacle
    # awareness (the auto-router only avoids components already placed). ===
    #
    # The XIAO's signal pads are on its left edge (D0-D6) and its power and
    # I2S pads on the right, so the I2C chain runs off to the left: mux below
    # and left of the module, PCA9685 further left, motor driver under the
    # PCA9685's channel row. The amplifier sits above-right, facing the I2S
    # trio.
    xiao = d.add(
        xiao_esp32s3_sense(layout="physical")
        .right()
        .label("XIAO ESP32-S3 Sense\n(USB-C at top)", loc="bot", ofst=0.4)
    )
    # Every wire from the XIAO is looked up here by pin role. Each part a
    # hardware.toml net names is registered as it is placed, under its id.
    parts: dict[str, elm.Element] = {}
    nets = JoinedNets(model, xiao, parts)

    mux = parts["mux"] = d.add(
        tca9548a(layout="physical")
        .right()
        .at((xiao.center.x - 5, xiao.center.y - 11))
        .anchor("center")
        .label(f"TCA9548A\n0x{value('TCA9548A_ADDR'):02X}", loc="bot", ofst=0.4)
    )

    pca = parts["pwm"] = d.add(
        pca9685(layout="physical")
        .right()
        .at((mux.center.x - 20, mux.center.y - 3))
        .anchor("center")
        .label(
            f"PCA9685\n0x{value('PCA9685_ADDR'):02X} @ {value('PCA9685_FREQ_HZ')}Hz",
            loc="top",
            ofst=0.4,
        )
    )

    tb = parts["motor_driver"] = d.add(
        tb6612fng(layout="physical")
        .right()
        .at((pca.center.x - 4, pca.center.y - 15))
        .anchor("center")
        .label("TB6612FNG", loc="bot", ofst=0.4)
    )

    # Motors on the far left, driven by the outputs down TB's left edge.
    # A01/A02 are channel A, the right motor; B01/B02 channel B, the left.
    # Stood upright and drawn one pad pitch long (scaled down so the body
    # fits), so each motor spans exactly its own pair of output pads and
    # neither pair of wires has to pass the other motor. The left motor stands
    # further out so its top terminal's lead clears the right motor's bottom
    # one.
    tb_left = tb["A01"].x
    pitch = tb["A01"].y - tb["A02"].y
    motor_r = d.add(
        elm.Motor()
        .down(pitch)
        .scale(0.625)
        .at((tb_left - 2, tb["A01"].y))
        .label("Right motor", loc="bot", ofst=0.3)
    )
    motor_l = d.add(
        elm.Motor()
        .up(pitch)
        .scale(0.625)
        .at((tb_left - 3.5, tb["B01"].y))
        .label("Left motor", loc="top", ofst=0.3)
    )
    # Each motor's terminals 1 and 2, the load pins hardware.toml's
    # [[outputs]] maps the driver's A and B pairs onto (#769).
    for key, motor in (("motor_right", motor_r), ("motor_left", motor_l)):
        motor.absanchors["1"] = motor.absanchors["start"]
        motor.absanchors["2"] = motor.absanchors["end"]
        parts[key] = motor

    # Mux ch1 → SSD1306 OLED. Explicit .right() locks orientation — without
    # it, the OLED inherits the previous element's "up" direction and gets
    # rotated 90°.
    oled = parts["oled"] = d.add(
        ssd1306_oled()
        .right()
        .at((mux.center.x + 1, mux.center.y - 12))
        .anchor("center")
        .label(
            f"SSD1306 OLED\n0x{value('OLED_I2C_ADDR'):02X}, "
            f"{value('OLED_WIDTH')}x{value('OLED_HEIGHT')}",
            loc="bot",
            ofst=0.4,
        )
    )

    # MCP23017 on mux ch2, which leaves the mux's right edge at the bottom.
    # Optional hardware: the firmware boots fine without the board fitted.
    mcp = parts["expander"] = d.add(
        mcp23017()
        .right()
        .at((mux.center.x + 10, mux.center.y - 9))
        .anchor("center")
        .label(
            f"MCP23017\n0x{value('MCP23017_ADDR'):02X} (optional)", loc="bot", ofst=0.4
        )
    )

    # Onboard PDM microphone (issue #486): on the Sense expansion board, wired
    # to its GPIOs there and not to any header pad, so it is drawn dashed
    # with dashed gray leads into the XIAO body instead of routed nets — there
    # is nothing for a builder to connect. Up and to the left of the module,
    # clear of the I2S bus that leaves the right edge for the amplifier. It
    # shares I2S0 with the MAX98357A: PDM RX exists only on I2S0 on the
    # ESP32-S3, and the RX channel needs its own i2s_new_channel() call or the
    # 16 kHz mic is clocked off the 24 kHz amp. Both roles are [[undrawn]] in
    # hardware.toml; their GPIOs label the pins because there is no Dn to print.
    xiao_box = xiao.get_bbox(transform=True, includetext=False)
    mic = d.add(
        pdm_microphone(
            clk=f"GPIO{model.roles['MIC_PDM_CLK_PIN']}",
            data=f"GPIO{model.roles['MIC_PDM_DATA_PIN']}",
        )
        .right()
        .at((xiao.center.x - 5, xiao_box.ymax + 3))
        .anchor("center")
        .label(
            "PDM mic (MSM261D)\non Sense board, no wiring\nI2S0 RX, same port as amp",
            loc="top",
            ofst=0.4,
        )
    )
    # CLK (the upper pin) drops the further right, so the two leads nest.
    for pin, drop_x in (
        (mic.DATA, xiao.center.x - 0.75),
        (mic.CLK, xiao.center.x - 0.25),
    ):
        d.add(
            elm.Wire("-|")
            .at(pin)
            .to((drop_x, xiao_box.ymax))
            .linestyle("--")
            .color("gray")
        )

    # The rangefinders and the ToF sensors right of the mux, header edge down,
    # so mux ch3-ch6 (on its right edge) climb into their SCL/SDA pins from
    # below. Each higher channel sits above the one before on that edge, so
    # the boards go out from the mux in channel order from the top, ch6 the
    # nearest, and the four buses nest instead of crossing.
    tofs = {}
    for key, dx, where in (
        ("tof_right", 15, "front right"),
        ("tof_left", 23.5, "front left"),
    ):
        tofs[key] = parts[key] = d.add(
            vl53l4cd()
            .right()
            .at((mux.center.x + dx, mux.center.y + 6.5))
            .anchor("center")
            .label(f"VL53L4CD ({where})\n0x29, cliff sensor", loc="top", ofst=0.4)
        )
    rangers = {}
    for key, dx, where in (("ranger_rear", 29, "rear"), ("ranger_front", 36, "front")):
        rangers[key] = parts[key] = d.add(
            rcwl1601()
            .right()
            .at((mux.center.x + dx, mux.center.y + 3))
            .anchor("center")
            .label(
                f"RCWL-1601 ({where})\n0x{value('RCWL1601_I2C_ADDR'):02X}, I2C mode",
                loc="top",
                ofst=0.4,
            )
        )

    # MAX98357A above-right: its header is the bottom edge, so the I2S trio
    # leaves the XIAO's right edge and climbs into it from below. The speaker
    # terminal is the top edge.
    amp = parts["amp"] = d.add(
        max98357a(layout="physical")
        .right()
        .at((xiao.center.x + 8.5, xiao.center.y + 7))
        .anchor("center")
        .label("MAX98357A", loc="right", ofst=0.4)
    )

    # Speaker above the amp's terminal block. 8 Ω is the safer starting
    # point — it roughly halves peak current versus 4 Ω on a rail that already
    # has brownout detection disabled for motor inrush.
    spk = d.add(
        elm.Speaker()
        .up()
        .at((amp.center.x, amp["VO-"].y + 1.5))
        .label("8 Ω  2-3 W", loc="bot", ofst=0.4)
    )
    spk.absanchors["-"] = spk.absanchors["in1"]
    spk.absanchors["+"] = spk.absanchors["in2"]
    parts["speaker"] = spk

    # Piezo buzzer on PIEZO_PIN (D1) — a small branch through a resistor to
    # ground, leaving the XIAO's left edge. Placed before routing: the
    # resistor/speaker are real components, not cosmetic tags.
    d.add(elm.Line().left(0.5).at(nets.start("PIEZO_PIN")))
    d.add(elm.Resistor().left().label("100 Ω"))
    buz = d.add(elm.Speaker().left().label("Piezo", loc="lft", ofst=0.3))
    d.add(elm.Line().down(0.5).at(buz.in2).color(net_color("ground")))
    d.add(elm.Ground().color(net_color("ground")))

    # === Power rails. ===
    # Drawn before the nets so the router sees the tags (#591): it charges a
    # wire for running over a power/ground tag it is not wired to, and a tag
    # added after routing is invisible to it.
    # XIAO 5V / GND / 3V3 sit together at the top of its right edge.
    # The 5V/3V3 tags reach just past the router's stub point, so the I2S
    # wires leaving the pads below pay the tag charge if they climb through
    # them and run out along their own rows instead. GND reaches further so
    # its symbol clears the +3V3 label one pad down.
    _tag(d, xiao["5V"], "right", 0.75, "power", nets.rail("mcu", "5V"))
    _tag(d, xiao["GND"], "right", 1.5, "ground")
    _tag(d, xiao["3V3"], "right", 0.75, "power", nets.rail("mcu", "3V3"))

    # Mux power at the top of its left edge.
    _tag(d, mux.VIN, "left", 0.5, "power", nets.rail("mux", "VIN"))
    _tag(d, mux.GND, "left", 0.5, "ground")

    # PCA9685: logic, servo rail and ground come in on the same right-edge
    # header as the I2C feed from the mux; the left header chains onward and
    # is left open. V+ is 5 V. The terminal block (top) is the alternative,
    # reverse-protected V+ input and is not used here.
    _tag(d, pca["VCC.R5"], "right", 0.5, "power", nets.rail("pwm", "VCC"))
    _tag(d, pca["V+.R6"], "right", 0.5, "power", nets.rail("pwm", "V+"))
    _tag(d, pca["GND.R1"], "right", 0.5, "ground")

    # TB6612FNG: VCC = 3V3 logic, VM = 5V motor supply, at the top of its
    # left edge.
    _tag(d, tb.VM, "left", 0.5, "power", nets.rail("motor_driver", "VM"))
    _tag(d, tb.VCC, "left", 0.5, "power", nets.rail("motor_driver", "VCC"))
    _tag(d, tb["GND.L3"], "left", 0.5, "ground")

    # OLED, ultrasonic and MCP23017 have their pins on the left, so their tags
    # extend leftward — going right would draw into the chip body. The OLED's
    # +3V3 label sits beside its tag: above it, the text reached the SDA row
    # and that net's stub ran through it (#641).
    _tag(d, oled.VCC, "left", 1.0, "power", nets.rail("oled", "VCC"), loc="right")
    _tag(d, oled.GND, "left", 1.0, "ground")
    # Rangefinder power on the bottom header, beside the bus pins it frames.
    for key, us in rangers.items():
        _tag(d, us.VCC, "down", 0.5, "power", nets.rail(key, "VCC"), loc="left")
        _tag(d, us.GND, "down", 0.5, "ground")
    for key, tof in tofs.items():
        _tag(d, tof.VIN, "down", 0.5, "power", nets.rail(key, "VIN"), loc="left")
        _tag(d, tof.GND, "down", 0.5, "ground")
    _tag(d, mcp.VCC, "left", 1.0, "power", nets.rail("expander", "VCC"))
    _tag(d, mcp.GND, "left", 1.0, "ground")

    # Amp power on its bottom header. VIN is 5 V — take a separate feed from
    # the LM2596 regulator's output terminal rather than daisy-chaining off
    # the motor rail, and fit C3's bulk here (SUGGESTED_CAPS, WIRING.md).
    _tag(d, amp.Vin, "down", 0.5, "power", nets.rail("amp", "Vin"))
    _tag(d, amp.GND, "down", 0.5, "ground")

    # === Suggested capacitors (#628). ===
    # Each stands in free space beside the board it belongs to, placed before
    # routing like the tags above so the router steers round it.
    def box(el):
        return el.get_bbox(transform=True, includetext=False)

    pca_box, tb_box, amp_box = box(pca), box(tb), box(amp)
    mux_box, mcp_box = box(mux), box(mcp)
    # Each label reads to the right of its capacitor, into the free space the
    # position was chosen for.
    where = {
        "C1": (pca_box.xmax + 1.5, pca_box.ymin - 1.5),
        "C2": (tb_box.xmin - 1.5, tb_box.ymax + 3.5),
        "C3": (amp_box.xmax + 1.5, amp_box.ymin - 1.0),
        "C4": (pca_box.xmax + 2.5, pca_box.ymin - 5.5),
        "C5": (mux_box.xmin - 3.5, mux_box.ymax - 5.5),
        "C6": (mcp_box.xmax + 2.0, mcp_box.ymin - 1.0),
    }
    for cap in SUGGESTED_CAPS:
        _suggested_cap(d, cap, where[cap.ref])

    def legend_line(recommended: bool) -> str:
        caps = [c for c in SUGGESTED_CAPS if c.recommended == recommended]
        kinds = sorted(
            {f"{c.value} {'electrolytic' if c.polar else 'ceramic'}" for c in caps}
        )
        status = "recommended" if recommended else "optional"
        return f"{', '.join(c.ref for c in caps)}: {', '.join(kinds)} — {status}"

    d.add(
        elm.Label()
        .at((pca_box.xmin, xiao_box.ymax + 3))
        .label(
            "Suggested capacitors, none on any breakout (see WIRING.md):\n"
            f"{legend_line(True)}\n{legend_line(False)}",
            fontsize=10,
            halign="left",
        )
    )

    # === Nets: auto-routed orthogonal, obstacle-avoiding wires. ===
    router = Router(d)

    # I2C bus: XIAO D4/D5 → the mux's upstream pins near the top of its left
    # edge.
    router.wire(*nets.ends("I2C_SDA_PIN"), net="i2c")
    router.wire(*nets.ends("I2C_SCL_PIN"), net="i2c")

    # Mux ch0 (bottom of its left edge) → the PCA9685's right-edge header.
    # The channel and the part it reaches are the join's ([[bus_nets]]); which
    # of the PCA9685's two identical side headers takes them is the drawing's.
    pca_header = {"pwm.SDA": "SDA.R4", "pwm.SCL": "SCL.R3"}
    for ends in nets.bus_ends("I2C_BUS_CHANNEL_PCA9685", pca_header):
        router.wire(*ends, net="i2c")

    # PCA9685 channel pads → TB6612FNG control row. The driver's right edge
    # runs PWMA, AIN2, AIN1, STBY, BIN1, BIN2, PWMB top to bottom, and the
    # channels run left to right in the same order, so the six wires nest.
    for macro, pin in MOTOR_LINES:
        router.wire(pca[channel(macro)], tb[pin], net="pwm")

    # Motor leads: which driver pin reaches which motor terminal is the
    # join's ([[outputs]] load_pins).
    for ends in nets.output_ends("motor_driver"):
        router.wire(*ends, net="load")

    # STBY direct from MCU GPIO1 (D0) to the gap in the control row.
    router.wire(*nets.ends("MOTOR_STBY_PIN"), net="signal")

    for role in ("I2C_BUS_CHANNEL_OLED", "I2C_BUS_CHANNEL_MCP23017"):
        for ends in nets.bus_ends(role):
            router.wire(*ends, net="i2c")

    # ch3-ch6 from the top of the mux's right edge down, the nearest board
    # first, so each bus is laid before the ones that pass outside it.
    for role in (
        "I2C_BUS_CHANNEL_TOF_RIGHT",
        "I2C_BUS_CHANNEL_TOF_LEFT",
        "I2C_BUS_CHANNEL_RANGER_REAR",
        "I2C_BUS_CHANNEL_RANGER_FRONT",
    ):
        for ends in nets.bus_ends(role):
            router.wire(*ends, net="i2c")

    # The mux's RESET: XIAO D2 to RST on the mux's left edge.
    router.wire(*nets.ends("TCA9548A_RST_PIN"), net="signal")

    # I2S bus → amplifier. 24 kHz mono, matching Gemini TTS's native rate.
    router.wire(*nets.ends("I2S_BCLK_PIN"), net="i2s")
    router.wire(*nets.ends("I2S_LRCLK_PIN"), net="i2s")
    router.wire(*nets.ends("I2S_DIN_PIN"), net="i2s")

    for ends in nets.output_ends("amp"):
        router.wire(*ends, net="load")

    # Every MCU net, mux channel bus and driver output in hardware.toml has
    # now been drawn, or this fails the render naming the one that was not.
    nets.check_all_drawn()
    # Likewise every drawn part pin hardware.toml puts on a rail has a tag.
    nets.check_all_tagged()

    # === Local stubs (servo/LED and spare-GPIO arrows) stay hand-drawn —
    # these aren't point-to-point nets between two components, so the router
    # adds nothing here. ===

    # PCA9685 servo + LED channels: short leads down from each pad in use.
    # elm.Arrow renders the arrowhead as an SVG path, not a glyph, so the
    # destination marker survives PNG rendering on hosts whose default sans
    # font lacks U+2192 (e.g. macOS Verdana).
    _stubs(d, pca, [channel(m) for m in LED_CHANNELS], "2× RGB LED", "pwm")
    _stubs(d, pca, [channel(m) for m in SERVO_CHANNELS], "Pan / Tilt\nSG90", "pwm")

    # MCP23017 ports: 16 generic GPIOs, no roles assigned yet — direction is
    # set per pin at runtime. (A0-A2 are strapped to GND for 0x20; that's in
    # the component label rather than drawn, since they carry no signal.)
    d.add(
        elm.Arrow()
        .right(2.5)
        .at(mcp["GPA0-7"])
        .label("8 spare GPIO", loc="right", ofst=0.1, fontsize=10)
        .color(net_color("signal"))
    )
    d.add(
        elm.Arrow()
        .right(2.5)
        .at(mcp["GPB0-7"])
        .label("8 spare GPIO", loc="right", ofst=0.1, fontsize=10)
        .color(net_color("signal"))
    )

    # SD_MODE floating = (L+R)/2, which is what the firmware expects: it
    # duplicates the mono sample into both I2S slots. Tying it low shuts the
    # amplifier down. Gray, not a net class: the arrow is an annotation on a
    # pin left unconnected, and a class colour would claim it carries a net.
    d.add(
        elm.Arrow()
        .down(2.5)
        .at(amp.SD)
        .label("float = (L+R)/2", loc="end", ofst=(0, -0.3), fontsize=10)
        .color("gray")
    )

    # Draw the routed nets last: finish() hops every hand-drawn lead already
    # in the drawing and dots every junction with one (#493), and the power
    # stubs drawn before routing cross routed wires. Routing itself was fixed
    # at wire() time, so this moves only the Paths' place in the SVG's paint
    # order.
    router.finish()

    return d


if __name__ == "__main__":
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("robocar.svg")
    draw().save(str(out))
    print(f"wrote {out}")
