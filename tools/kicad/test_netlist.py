"""Tests for the carrier netlist built from the hardware join (ADR-027).

The netlist built from the frozen balancebot inputs (`kicad.testfixture`) must
equal `testdata/balancebot-carrier.net.json`, which is `parity.normalise` of
KiCad's own netlist export of the #749 schematic
(`testdata/balancebot-carrier.xml`). The live project is not read here: its
drift is `kicad.schematic --check`'s and the check stamp's job. Mutations run
on a temp copy of the frozen inputs.

    python3 -m unittest discover -s tools/kicad -t tools
"""

from __future__ import annotations

import contextlib
import io
import json
import re
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

from kicad import netlist, testfixture
from kicad.errors import KicadError
from kicad.paths import REPO_ROOT

ROOT, PROJECT = testfixture.shared()
TESTDATA = Path(__file__).resolve().parent / "testdata"
FIXTURE = TESTDATA / "balancebot-carrier.net.json"
EXPORT = TESTDATA / "balancebot-carrier.xml"


def fixture() -> dict:
    return json.loads(FIXTURE.read_text(encoding="utf-8"))


class BalancebotTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.nl = netlist.build(PROJECT, ROOT)

    def test_equals_the_749_export(self):
        self.assertEqual(netlist.as_dict(self.nl), fixture())

    def test_counts(self):
        self.assertEqual(
            (len(self.nl.comps), len(self.nl.nets), len(self.nl.no_connect)),
            (19, 22, 6),
        )

    def test_ordering_is_kicads(self):
        refs = [c.ref for c in self.nl.comps]
        self.assertEqual(refs, sorted(refs, key=netlist.ref_key))
        self.assertEqual(list(self.nl.nets), sorted(self.nl.nets))
        # Pins sort as plain strings, as KiCad's export does: 1, 12, 7.
        self.assertEqual(
            [p for r, p in self.nl.nets["GND"] if r == "A1"], ["1", "12", "7"]
        )
        root = ET.parse(EXPORT).getroot()
        self.assertEqual(refs, [c.get("ref") for c in root.iter("comp")])
        self.assertEqual(
            list(self.nl.nets) + list(netlist.unconnected(self.nl)),
            [n.get("name") for n in root.find("nets")],
        )

    def test_component_fields(self):
        comps = {c.ref: c for c in self.nl.comps}
        self.assertEqual(comps["U1"].value, "XIAO RP2350")
        self.assertEqual(comps["U1"].part_key, "mcu")
        self.assertEqual(comps["R1"].fields, (("LCSC", "C17414"),))
        self.assertEqual((comps["D1"].value, comps["D1"].lcsc), ("B5819W", "C8598"))
        self.assertEqual(comps["J3"].value, "GY-521 MPU6050")  # the part's name
        self.assertEqual((comps["H1"].in_bom, comps["H1"].on_board), (False, True))
        self.assertEqual(comps["A1"].registry, "pololu-drv8825")

    def test_cli(self):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            self.assertEqual(netlist.main([str(PROJECT)], ROOT), 0)
        self.assertIn("19 components, 22 nets, 6 no-connects", out.getvalue())
        self.assertIn("unconnected-(A1-~{FLT}-Pad2): A1.2", out.getvalue())


class NamingTests(unittest.TestCase):
    def test_nc_net_names_match_kicads(self):
        root = ET.parse(EXPORT).getroot()
        kicad = sorted(
            n.get("name")
            for n in root.find("nets")
            if n.get("name").startswith("unconnected-")
        )
        nl = netlist.build(PROJECT, ROOT)
        self.assertEqual(sorted(netlist.unconnected(nl)), kicad)
        self.assertEqual(
            netlist.nc_net_name("A1", "~{FLT}", "2"), "unconnected-(A1-~{FLT}-Pad2)"
        )
        self.assertEqual(netlist.nc_net_name("C1", "", "1"), "unconnected-(C1-Pad1)")

    def test_ref_sort(self):
        self.assertLess(netlist.ref_key("R2"), netlist.ref_key("R10"))
        self.assertEqual(netlist.ref_key("SW1"), ("SW", 1))
        self.assertEqual(netlist.ref_key("#FLG01"), ("#FLG", 1))
        self.assertEqual(
            sorted(["R10", "SW1", "R2", "C1"], key=netlist.ref_key),
            ["C1", "R2", "R10", "SW1"],
        )
        with self.assertRaisesRegex(KicadError, "not a reference designator"):
            netlist.ref_key("U1A")


class MutationTests(unittest.TestCase):
    """A temp copy of the frozen inputs; each edit must change or fail the build."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.project = testfixture.materialise(self.root)
        self.toml = self.project / "hardware.toml"
        self.header = self.project / "src/pin_config.h"

    def build(self) -> netlist.Netlist:
        return netlist.build(self.project, self.root)

    def edit(self, path: Path, old: str, new: str) -> None:
        text = path.read_text(encoding="utf-8")
        self.assertEqual(text.count(old), 1, old)
        path.write_text(text.replace(old, new), encoding="utf-8")

    def fails(self, msg: str) -> None:
        with self.assertRaisesRegex(KicadError, msg):
            self.build()

    def test_unedited_copy_equals_the_fixture(self):
        self.assertEqual(netlist.as_dict(self.build()), fixture())

    def test_imu_ad0_off_gnd(self):
        self.edit(self.toml, '    "imu.AD0",\n', "")
        self.fails(r"J3\.7 \(AD0\) unconnected, not declared")

    def test_dropped_net_name_renames_the_net(self):
        self.edit(self.toml, 'PIN_STEP_LEFT = "STEP_L"\n', "")
        nets = self.build().nets
        self.assertIn("PIN_STEP_LEFT", nets)
        self.assertNotIn("STEP_L", nets)
        self.assertNotEqual(netlist.as_dict(self.build()), fixture())

    def test_same_pin_on_two_nets(self):
        # Two roles onto one pin is now the join's error (#722), so this
        # reaches the netlist's own check through what the join lets past:
        # one load driven by two drivers' outputs.
        self.edit(
            self.toml,
            'to = ["stepper_right"]',
            'to = ["stepper_right", "stepper_left"]',
        )
        self.fails(r"J4\.1 is on net 'MOTL_A1' and net 'MOTR_A1'")

    def test_two_roles_on_one_pin_fail_in_the_join(self):
        self.edit(
            self.toml,
            '[[nets]]\nrole = "PIN_IMU_INT"\n',
            '[[nets]]\nrole = "PIN_IMU_INT"\nto = "imu.SDA"\n\n[[nets]]\nrole = "PIN_IMU_INT"\n',
        )
        self.fails(r"imu\.SDA is driven by both PIN_IMU_SDA and PIN_IMU_INT")

    def test_part_without_ref(self):
        self.edit(self.toml, 'part = "gy-521"\nref = "J3"\n', 'part = "gy-521"\n')
        self.fails(r"\[parts\.imu\]: the carrier needs `part` and `ref`")

    def test_mcu_without_ref(self):
        self.edit(self.toml, 'ref = "U1"\n', "")
        self.fails(r"\[source\]: the carrier needs `part` and `ref` for the MCU")

    def test_mcu_role_off_the_header(self):
        self.edit(self.header, "#define PIN_IMU_INT 5 ", "#define PIN_IMU_INT 21 ")
        self.fails(r"role PIN_IMU_INT \(GPIO21\) is not on a header pad")

    def test_moved_pin_moves_the_net(self):
        self.edit(self.header, "#define PIN_DIR_LEFT 4 ", "#define PIN_DIR_LEFT 27 ")
        nl = self.build()
        self.assertEqual(nl.nets["DIR_L"], (("A1", "16"), ("U1", "2")))
        self.assertIn(("U1", "10"), nl.no_connect)

    def test_mcu_gnd_off_its_rail(self):
        self.edit(self.toml, '    "mcu.GND",\n', "")
        self.fails(r"U1\.13 \(GND\) is a power pad and is on no rail")

    def test_mcu_5v_off_its_rail(self):
        self.edit(
            self.toml,
            '[[rails]]\nname = "XIAO_5V"\nbuild = "carrier"\n'
            'from = "buck_diode.K"\nto = ["mcu.5V"]\n',
            "",
        )
        self.fails(r"U1\.14 \(5V\) is a power pad and is on no rail")

    def test_unknown_pin_name(self):
        self.edit(self.toml, 'to = "imu.SDA"', 'to = "imu.SDAX"')
        self.fails(r"imu\.SDAX: gy-521\.toml has no pin 'SDAX'")

    def test_unknown_registry_entry(self):
        self.edit(self.toml, 'part = "gy-521"', 'part = "gy-522"')
        self.fails("no parts-registry entry 'gy-522'")

    def test_output_without_pins(self):
        self.edit(
            self.toml, 'pins = ["A1", "A2", "B1", "B2"]\nnet = "MOTL_{pin}"\n', ""
        )
        self.fails(r"\[\[outputs\]\] from 'drv_left' has no `pins`")

    def test_registry_value_and_lcsc_are_defaults(self):
        self.edit(self.toml, 'value = "10k"\nlcsc = "C17414"\n', "")
        r1 = {c.ref: c for c in self.build().comps}["R1"]
        self.assertEqual((r1.value, r1.fields), ("10 kΩ resistor", ()))

    def test_join_errors_become_kicad_errors(self):
        self.edit(self.toml, 'role = "PIN_IMU_SDA"', 'role = "PIN_IMU_SDAX"')
        self.fails("PIN_IMU_SDAX")


# --- Mux channel buses (#768) ---------------------------------------------------
# A stand-in project on the frozen tree's XIAO and registry: robocar's
# own I2C and TCA9548A channel macros, a mux on a 1x8 socket and three 2-pin
# loads. A stand-in rather than the real project, so a change to its
# hardware.toml cannot move these cases.

ROBOCAR_HEADER = REPO_ROOT / "packages/robotics/robocar/main/pin_config.h"

MUX_PARTS = {
    "test-mux": """\
[part]
name = "Test I2C mux"
source = "test stand-in (#768)"
symbol = "Connector_Generic:Conn_01x08"
footprint = "Connector_PinSocket_2.54mm:PinSocket_1x08_P2.54mm_Vertical"

[pins]
SDA = 1
SCL = 2
SD0 = 3
SC0 = 4
SD1 = 5
SC1 = 6
SD2 = 7
SC2 = 8
""",
    "test-i2c-load": """\
[part]
name = "Test I2C load"
source = "test stand-in (#768)"
symbol = "Connector_Generic:Conn_01x02"
footprint = "Connector_PinHeader_2.54mm:PinHeader_1x02_P2.54mm_Vertical"

[pins]
SDA = 1
SCL = 2
""",
    "test-power": """\
[part]
name = "Test power lead"
source = "test stand-in (#768)"
symbol = "Connector_Generic:Conn_01x04"
footprint = "Connector_PinHeader_2.54mm:PinHeader_1x04_P2.54mm_Vertical"
no_connect = ["NC"]

[pins]
"5V" = 1
GND = 2
"3V3" = 3
NC = 4
""",
}

MUX_SIDECAR = """\
[source]
convention = "robocar"
header = "main/pin_config.h"
board = "docs/reference/boards/xiao-rp2350.md"
part = "seeed-xiao-rp2350-socket"
ref = "U1"

[parts.mux]
name = "TCA9548A"
kind = "i2c-mux"
part = "test-mux"
ref = "J1"

[parts.pwm]
name = "PCA9685"
kind = "pwm-driver"
part = "test-i2c-load"
ref = "J2"

[parts.oled]
name = "SSD1306"
kind = "display"
part = "test-i2c-load"
ref = "J3"

[parts.expander]
name = "MCP23017"
kind = "gpio-expander"
part = "test-i2c-load"
ref = "J4"

[parts.power]
name = "Power lead"
kind = "connector"
part = "test-power"
ref = "J5"

[[nets]]
role = "I2C_SDA_PIN"
to = "mux.SDA"

[[nets]]
role = "I2C_SCL_PIN"
to = "mux.SCL"

[[bus_nets]]
role = "I2C_BUS_CHANNEL_PCA9685"
from = "mux"
to = "pwm"

[[bus_nets]]
role = "I2C_BUS_CHANNEL_OLED"
from = "mux"
to = "oled"

[[bus_nets]]
role = "I2C_BUS_CHANNEL_MCP23017"
from = "mux"
to = "expander"

[[rails]]
name = "5V"
from = "mcu.5V"
to = ["power.5V"]

[[rails]]
name = "GND"
from = "mcu.GND"
to = ["power.GND"]

[[rails]]
name = "3V3"
from = "mcu.3V3"
to = ["power.3V3"]
"""


class BusNetTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        testfixture.materialise(self.root)
        for slug, text in MUX_PARTS.items():
            (self.root / f"docs/reference/parts/{slug}.toml").write_text(
                text, encoding="utf-8"
            )
        self.project = self.root / "packages/test/muxed"
        (self.project / "main").mkdir(parents=True)
        # The real header's I2C and mux-channel macros, extracted, not retyped.
        wanted = re.compile(r"#define (I2C_SDA_PIN|I2C_SCL_PIN|I2C_BUS_CHANNEL_\w+) ")
        text = ROBOCAR_HEADER.read_text(encoding="utf-8")
        lines = [line for line in text.splitlines() if wanted.match(line)]
        # SDA, SCL and seven mux channels (#782 added the two rangefinders',
        # ADR-040 the two ToF sensors'). MUX_SIDECAR wires three of them; a bus
        # channel role need not be wired.
        self.assertEqual(len(lines), 9, lines)
        self.header = self.project / "main/pin_config.h"
        self.header.write_text("\n".join(lines) + "\n", encoding="utf-8")
        self.toml = self.project / "hardware.toml"
        self.toml.write_text(MUX_SIDECAR, encoding="utf-8")

    def build(self) -> netlist.Netlist:
        return netlist.build(self.project, self.root)

    def buses(self, nl: netlist.Netlist) -> dict[str, tuple[tuple[str, str], ...]]:
        return {k: v for k, v in nl.nets.items() if "BUS_CHANNEL" in k}

    def test_each_mux_channel_is_an_sda_and_an_scl_net(self):
        self.assertEqual(
            self.buses(self.build()),
            {
                "I2C_BUS_CHANNEL_MCP23017_SCL": (("J1", "8"), ("J4", "2")),
                "I2C_BUS_CHANNEL_MCP23017_SDA": (("J1", "7"), ("J4", "1")),
                "I2C_BUS_CHANNEL_OLED_SCL": (("J1", "6"), ("J3", "2")),
                "I2C_BUS_CHANNEL_OLED_SDA": (("J1", "5"), ("J3", "1")),
                "I2C_BUS_CHANNEL_PCA9685_SCL": (("J1", "4"), ("J2", "2")),
                "I2C_BUS_CHANNEL_PCA9685_SDA": (("J1", "3"), ("J2", "1")),
            },
        )

    def test_the_upstream_bus_stays_an_mcu_net(self):
        nl = self.build()
        self.assertIn(("J1", "1"), nl.nets["I2C_SDA_PIN"])
        self.assertIn(("J1", "2"), nl.nets["I2C_SCL_PIN"])

    def test_a_renumbered_channel_moves_its_nets(self):
        # pin_config.h swaps the OLED and the expander between channels 1 and 2.
        swap = {"OLED": "2", "MCP23017": "1"}
        text = re.sub(
            r"(I2C_BUS_CHANNEL_(OLED|MCP23017)) \d",
            lambda m: f"{m.group(1)} {swap[m.group(2)]}",
            self.header.read_text(encoding="utf-8"),
        )
        self.header.write_text(text, encoding="utf-8")
        nets = self.buses(self.build())
        self.assertEqual(nets["I2C_BUS_CHANNEL_OLED_SDA"], (("J1", "7"), ("J3", "1")))
        self.assertEqual(
            nets["I2C_BUS_CHANNEL_MCP23017_SCL"], (("J1", "6"), ("J4", "2"))
        )

    def test_net_names_rename_both_lines(self):
        with self.toml.open("a", encoding="utf-8") as f:
            f.write('\n[net_names]\nI2C_BUS_CHANNEL_OLED = "OLED"\n')
        nl = self.build()
        self.assertNotIn("I2C_BUS_CHANNEL_OLED_SDA", nl.nets)
        self.assertEqual(nl.nets["OLED_SDA"], (("J1", "5"), ("J3", "1")))
        self.assertEqual(nl.nets["OLED_SCL"], (("J1", "6"), ("J3", "2")))

    def test_a_one_line_load_joins_the_net_named_for_its_line(self):
        # A pull-up per line (#750): the resistor's pin B joins the channel's
        # <name>_SDA / _SCL, named by the line, not by the resistor's pin.
        parts = "".join(
            f'\n[parts.pull_{x}]\nname = "10k"\nkind = "resistor"\n'
            f'part = "r0805"\nref = "R{n}"\nvalue = "10k"\n'
            for n, x in ((1, "sda"), (2, "scl"))
        )
        buses = "".join(
            f'\n[[bus_nets]]\nrole = "I2C_BUS_CHANNEL_OLED"\nfrom = "mux"\n'
            f'to = "pull_{x.lower()}.B"\nline = "{x}"\n'
            for x in ("SDA", "SCL")
        )
        rail = '\n[[rails]]\nname = "3V3"\nto = ["pull_sda.A", "pull_scl.A"]\n'
        with self.toml.open("a", encoding="utf-8") as f:
            f.write(parts + buses + rail)
        nets = self.buses(self.build())
        self.assertEqual(
            nets["I2C_BUS_CHANNEL_OLED_SDA"], (("J1", "5"), ("J3", "1"), ("R1", "2"))
        )
        self.assertEqual(
            nets["I2C_BUS_CHANNEL_OLED_SCL"], (("J1", "6"), ("J3", "2"), ("R2", "2"))
        )
        self.assertNotIn("I2C_BUS_CHANNEL_OLED_B", nets)

    def test_a_dropped_bus_net_leaves_its_pins_unconnected(self):
        text = self.toml.read_text(encoding="utf-8")
        entry = (
            '[[bus_nets]]\nrole = "I2C_BUS_CHANNEL_OLED"\nfrom = "mux"\nto = "oled"\n'
        )
        self.assertEqual(text.count(entry), 1)
        self.toml.write_text(text.replace(entry, ""), encoding="utf-8")
        with self.assertRaisesRegex(KicadError, r"J1\.5 \(SD1\) unconnected"):
            self.build()

    def test_a_bus_pin_missing_from_the_registry_fails(self):
        mux = self.root / "docs/reference/parts/test-mux.toml"
        mux.write_text(
            mux.read_text(encoding="utf-8").replace("SC2 = 8", "XX = 8"),
            encoding="utf-8",
        )
        with self.assertRaisesRegex(KicadError, r"mux\.SC2: test-mux\.toml has no pin"):
            self.build()


# --- One driver, two loads on separate pins (#769) -------------------------------
# robocar's TB6612FNG drives the right motor from A01/A02 and the left
# from B01/B02 (sparkfun-tb6612fng.md), and both motors use one 2-pin connector
# entry. A stand-in project on the frozen tree's XIAO and registry, so a change
# to the real project's hardware.toml cannot move these cases.

LOAD_PIN_PARTS = {
    "test-motor-driver": """\
[part]
name = "Test motor driver outputs"
source = "test stand-in (#769)"
symbol = "Connector_Generic:Conn_01x04"
footprint = "Connector_PinHeader_2.54mm:PinHeader_1x04_P2.54mm_Vertical"

[pins]
A01 = 1
A02 = 2
B01 = 3
B02 = 4
""",
    "test-motor": """\
[part]
name = "Test DC motor lead"
source = "test stand-in (#769)"
symbol = "Connector_Generic:Conn_01x02"
footprint = "Connector_PinHeader_2.54mm:PinHeader_1x02_P2.54mm_Vertical"

[pins]
"1" = 1
"2" = 2
""",
    "test-power": """\
[part]
name = "Test power lead"
source = "test stand-in (#769)"
symbol = "Connector_Generic:Conn_01x04"
footprint = "Connector_PinHeader_2.54mm:PinHeader_1x04_P2.54mm_Vertical"
no_connect = ["NC"]

[pins]
"5V" = 1
GND = 2
"3V3" = 3
NC = 4
""",
}

LOAD_PIN_SIDECAR = """\
[source]
convention = "robocar"
header = "main/pin_config.h"
board = "docs/reference/boards/xiao-rp2350.md"
part = "seeed-xiao-rp2350-socket"
ref = "U1"

[parts.motor_driver]
name = "TB6612FNG"
kind = "motor-driver"
part = "test-motor-driver"
ref = "J1"

[parts.motor_left]
name = "Left motor"
kind = "dc-motor"
part = "test-motor"
ref = "J2"

[parts.motor_right]
name = "Right motor"
kind = "dc-motor"
part = "test-motor"
ref = "J3"

[parts.power]
name = "Power lead"
kind = "connector"
part = "test-power"
ref = "J4"

[[rails]]
name = "5V"
from = "mcu.5V"
to = ["power.5V"]

[[rails]]
name = "GND"
from = "mcu.GND"
to = ["power.GND"]

[[rails]]
name = "3V3"
from = "mcu.3V3"
to = ["power.3V3"]

[[outputs]]
from = "motor_driver"
to = ["motor_left", "motor_right"]
pins = ["A01", "A02", "B01", "B02"]
net = "MOT_{pin}"
load_pins.motor_right = { A01 = "1", A02 = "2" }
load_pins.motor_left = { B01 = "1", B02 = "2" }
"""


class LoadPinTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        testfixture.materialise(self.root)
        for slug, text in LOAD_PIN_PARTS.items():
            (self.root / f"docs/reference/parts/{slug}.toml").write_text(
                text, encoding="utf-8"
            )
        self.project = self.root / "packages/test/motors"
        (self.project / "main").mkdir(parents=True)
        (self.project / "main/pin_config.h").write_text(
            "// no pin roles\n", encoding="utf-8"
        )
        self.toml = self.project / "hardware.toml"
        self.toml.write_text(LOAD_PIN_SIDECAR, encoding="utf-8")

    def build(self) -> netlist.Netlist:
        return netlist.build(self.project, self.root)

    def test_each_motor_is_on_its_own_pair_of_nets(self):
        nets = {k: v for k, v in self.build().nets.items() if k.startswith("MOT_")}
        self.assertEqual(
            nets,
            {
                "MOT_A01": (("J1", "1"), ("J3", "1")),
                "MOT_A02": (("J1", "2"), ("J3", "2")),
                "MOT_B01": (("J1", "3"), ("J2", "1")),
                "MOT_B02": (("J1", "4"), ("J2", "2")),
            },
        )

    def test_without_load_pins_a_load_needs_the_drivers_pin_names(self):
        # Pin p to pin p of every load: the motor connector has no pin A01.
        text = self.toml.read_text(encoding="utf-8")
        mapping = (
            'load_pins.motor_right = { A01 = "1", A02 = "2" }\n'
            'load_pins.motor_left = { B01 = "1", B02 = "2" }\n'
        )
        self.assertEqual(text.count(mapping), 1)
        self.toml.write_text(text.replace(mapping, ""), encoding="utf-8")
        with self.assertRaisesRegex(
            KicadError, r"motor_left\.A01: test-motor\.toml has no pin 'A01'"
        ):
            self.build()

    def test_a_load_pin_missing_from_the_registry_fails(self):
        text = self.toml.read_text(encoding="utf-8")
        self.toml.write_text(
            text.replace('{ B01 = "1", B02 = "2" }', '{ B01 = "1", B02 = "3" }'),
            encoding="utf-8",
        )
        with self.assertRaisesRegex(
            KicadError, r"motor_left\.3: test-motor\.toml has no pin '3'"
        ):
            self.build()


# --- A cable between the head board and the main board (#750) --------------------
# robocar's XIAO ESP32-S3 rides on the pan-tilt head and reaches the main
# board through a ribbon cable. A stand-in project: the real S3 socket entry and
# board page, the real header's I2C and UART0 macros, and an 8-way cable whose
# [pins] are keyed by the XIAO's pad names.

S3_SOCKET = "seeed-xiao-esp32s3-socket"
S3_BOARD = "docs/reference/boards/xiao-esp32s3.md"

CABLE_PARTS = {
    "test-cable": """\
[part]
name = "Test head cable"
source = "test stand-in (#750)"
symbol = "Connector_Generic:Conn_01x08"
footprint = "Connector_PinSocket_2.54mm:PinSocket_1x08_P2.54mm_Vertical"

[pins]
D4 = 1
GND = [2, 6, 7]
D5 = 3
"5V" = [4, 5, 8]
""",
    "test-i2c-load": MUX_PARTS["test-i2c-load"],
    "test-lead": """\
[part]
name = "Test power lead"
source = "test stand-in (#750)"
symbol = "Connector_Generic:Conn_01x02"
footprint = "Connector_PinHeader_2.54mm:PinHeader_1x02_P2.54mm_Vertical"

[pins]
"5V" = 1
GND = 2
""",
}

CABLE_SIDECAR = f"""\
[source]
convention = "robocar"
header = "main/pin_config.h"
board = "{S3_BOARD}"
part = "{S3_SOCKET}"
ref = "U1"

[parts.sensor]
name = "I2C sensor"
kind = "sensor"
part = "test-i2c-load"
ref = "J3"

[parts.power]
name = "Power lead"
kind = "connector"
part = "test-lead"
ref = "J4"

[[nets]]
role = "I2C_SDA_PIN"
to = "sensor.SDA"

[[nets]]
role = "I2C_SCL_PIN"
to = "sensor.SCL"

[[undrawn]]
role = "UART0_TX_PIN"
why = "stays on the head"

[[undrawn]]
role = "POWER_HOLD_PIN"
why = "stays on the head"

[[rails]]
name = "5V"
from = "power.5V"
to = ["mcu.5V"]

[[rails]]
name = "GND"
from = "power.GND"
to = ["mcu.GND"]

[[cables]]
part = "test-cable"
head_ref = "J1"
main_ref = "J2"
head_no_connect = ["3V3", "D6", "D7"]
build = "carrier"
"""


class CableTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        testfixture.materialise(self.root)
        for rel in (S3_BOARD, f"docs/reference/parts/{S3_SOCKET}.toml"):
            (self.root / rel).write_bytes((REPO_ROOT / rel).read_bytes())
        for slug, text in CABLE_PARTS.items():
            self.registry(slug).write_text(text, encoding="utf-8")
        self.project = self.root / "packages/test/headed"
        (self.project / "main").mkdir(parents=True)
        # The real header's I2C and UART0 macros, extracted, not retyped.
        wanted = re.compile(
            r"#define (I2C_SDA_PIN|I2C_SCL_PIN|UART0_TX_PIN|POWER_HOLD_PIN) "
        )
        text = ROBOCAR_HEADER.read_text(encoding="utf-8")
        lines = [line for line in text.splitlines() if wanted.match(line)]
        self.assertEqual(len(lines), 4, lines)
        (self.project / "main/pin_config.h").write_text(
            "\n".join(lines) + "\n", encoding="utf-8"
        )
        self.toml = self.project / "hardware.toml"
        self.toml.write_text(CABLE_SIDECAR, encoding="utf-8")

    def registry(self, slug: str) -> Path:
        return self.root / f"docs/reference/parts/{slug}.toml"

    def edit(self, path: Path, old: str, new: str) -> None:
        text = path.read_text(encoding="utf-8")
        self.assertEqual(text.count(old), 1, old)
        path.write_text(text.replace(old, new), encoding="utf-8")

    def build(self) -> netlist.Netlist:
        return netlist.build(self.project, self.root)

    def fails(self, msg: str) -> None:
        with self.assertRaisesRegex(KicadError, msg):
            self.build()

    def test_each_carried_signal_is_a_head_net_and_a_main_net(self):
        nets = self.build().nets
        # XIAO D4 is socket pin 5 and D5 pin 6; the cable carries them on pins 1, 3.
        self.assertEqual(nets["HEAD_I2C_SDA_PIN"], (("J1", "1"), ("U1", "5")))
        self.assertEqual(nets["I2C_SDA_PIN"], (("J2", "1"), ("J3", "1")))
        self.assertEqual(nets["HEAD_I2C_SCL_PIN"], (("J1", "3"), ("U1", "6")))
        self.assertEqual(nets["I2C_SCL_PIN"], (("J2", "3"), ("J3", "2")))

    def test_rails_split_at_the_cable(self):
        nets = self.build().nets
        self.assertEqual(
            nets["HEAD_5V"], (("J1", "4"), ("J1", "5"), ("J1", "8"), ("U1", "14"))
        )
        self.assertEqual(
            nets["5V"], (("J2", "4"), ("J2", "5"), ("J2", "8"), ("J4", "1"))
        )
        self.assertEqual(
            nets["HEAD_GND"], (("J1", "2"), ("J1", "6"), ("J1", "7"), ("U1", "13"))
        )
        self.assertEqual(
            nets["GND"], (("J2", "2"), ("J2", "6"), ("J2", "7"), ("J4", "2"))
        )

    def test_no_net_runs_from_the_mcu_to_the_main_board(self):
        nl = self.build()
        for name, members in nl.nets.items():
            refs = {r for r, _ in members}
            with self.subTest(net=name):
                self.assertFalse({"U1"} & refs and refs & {"J2", "J3", "J4"})

    def test_both_ends_are_one_registry_entry(self):
        comps = {c.ref: c for c in self.build().comps}
        self.assertEqual(comps["J1"].registry, "test-cable")
        self.assertEqual(comps["J2"].registry, "test-cable")
        self.assertEqual(comps["J1"].lib_id, comps["J2"].lib_id)
        self.assertEqual(comps["J1"].value, "Test head cable")

    def test_net_names_rename_both_halves(self):
        with self.toml.open("a", encoding="utf-8") as f:
            f.write('\n[net_names]\nI2C_SDA_PIN = "SDA"\n5V = "+5V"\n')
        nets = self.build().nets
        self.assertEqual(nets["HEAD_SDA"], (("J1", "1"), ("U1", "5")))
        self.assertEqual(nets["SDA"], (("J2", "1"), ("J3", "1")))
        self.assertIn("HEAD_+5V", nets)
        self.assertIn("+5V", nets)

    def test_head_no_connect_lets_a_power_pad_float(self):
        nl = self.build()
        self.assertIn(("U1", "12"), nl.no_connect)  # 3V3
        self.edit(self.toml, '["3V3", "D6", "D7"]', '["D6", "D7"]')
        self.fails(r"U1\.12 \(3V3\) is a power pad and is on no rail")

    def test_an_uncarried_role_fails(self):
        # The cable carries D4 and D5; move SCL to D8 (GPIO7), which it does not.
        self.edit(
            self.project / "main/pin_config.h",
            "#define I2C_SCL_PIN GPIO_NUM_6 ",
            "#define I2C_SCL_PIN GPIO_NUM_7 ",
        )
        self.fails(
            r"role I2C_SCL_PIN is on U1 pad D8, which cable J1-J2 \(test-cable\) "
            r"does not carry"
        )

    def test_an_uncarried_rail_pad_fails(self):
        self.edit(self.registry("test-cable"), '"5V" = [4, 5, 8]', "D8 = [4, 5, 8]")
        self.fails(r"rail 5V is on U1 pad 5V, which cable J1-J2 .* does not carry")

    def test_a_cable_pin_on_no_source_pad_fails(self):
        self.edit(self.registry("test-cable"), "D5 = 3", "SCL = 3")
        self.fails(r"test-cable\.toml \[pins\] 'SCL' is not a pad of xiao-esp32s3\.md")

    def test_a_no_connect_cable_pin_is_open_at_both_ends(self):
        # A spare conductor: named for no XIAO pad, listed under no_connect.
        cable = self.registry("test-cable")
        self.edit(cable, '"5V" = [4, 5, 8]', '"5V" = [4, 8]\nNC = 5')
        self.edit(cable, 'footprint = "', 'no_connect = ["NC"]\nfootprint = "')
        nl = self.build()
        self.assertIn(("J1", "5"), nl.no_connect)
        self.assertIn(("J2", "5"), nl.no_connect)
        self.assertNotIn(("J1", "5"), nl.nets["HEAD_5V"])

    def test_an_unlisted_spare_cable_pin_fails(self):
        self.edit(
            self.registry("test-cable"), '"5V" = [4, 5, 8]', '"5V" = [4, 8]\nNC = 5'
        )
        self.fails(r"test-cable\.toml \[pins\] 'NC' is not a pad of xiao-esp32s3\.md")

    def test_a_carried_pad_cannot_stay_unconnected_on_the_head(self):
        self.edit(self.registry("test-cable"), "D5 = 3", "D5 = 3\nD7 = 5")
        self.edit(self.registry("test-cable"), '"5V" = [4, 5, 8]', '"5V" = [4, 8]')
        self.fails(r"head_no_connect \['D7'\]: test-cable\.toml carries")

    def test_a_carried_pad_on_no_net_leaves_its_cable_pins_open(self):
        self.edit(self.registry("test-cable"), "D5 = 3", "D5 = 3\nD0 = 5")
        self.edit(self.registry("test-cable"), '"5V" = [4, 5, 8]', '"5V" = [4, 8]')
        self.fails(r"J1\.5 \(D0\) unconnected, not declared")

    def test_an_unknown_cable_entry_fails(self):
        self.edit(self.toml, 'part = "test-cable"', 'part = "test-cabel"')
        self.fails("no parts-registry entry 'test-cabel'")

    # spare_heads (#750): more head boards, each its own MCU copy and connector.
    def add_spares(self) -> None:
        self.edit(
            self.toml,
            'build = "carrier"\n',
            'spare_heads = [{ mcu_ref = "U3", head_ref = "J16" }, '
            '{ mcu_ref = "U4", head_ref = "J17" }]\nbuild = "carrier"\n',
        )

    def test_each_spare_head_gets_its_own_head_nets(self):
        self.add_spares()
        nets = self.build().nets
        self.assertEqual(nets["HEAD_I2C_SDA_PIN"], (("J1", "1"), ("U1", "5")))
        self.assertEqual(nets["HEAD2_I2C_SDA_PIN"], (("J16", "1"), ("U3", "5")))
        self.assertEqual(nets["HEAD3_I2C_SDA_PIN"], (("J17", "1"), ("U4", "5")))
        self.assertEqual(
            nets["HEAD2_5V"],
            (("J16", "4"), ("J16", "5"), ("J16", "8"), ("U3", "14")),
        )
        self.assertEqual(
            nets["HEAD3_GND"],
            (("J17", "2"), ("J17", "6"), ("J17", "7"), ("U4", "13")),
        )

    def test_the_main_end_is_still_the_only_main_end(self):
        without = self.build().nets
        self.add_spares()
        nets = self.build().nets
        for name, members in without.items():
            if not name.startswith("HEAD"):
                with self.subTest(net=name):
                    self.assertEqual(nets[name], members)
        self.assertEqual(
            sorted(n for n in nets if n not in without),
            sorted(
                f"HEAD{k}_{n}"
                for k in (2, 3)
                for n in ("5V", "GND", "I2C_SDA_PIN", "I2C_SCL_PIN")
            ),
        )

    def test_no_net_runs_from_a_spare_head_to_another_board(self):
        self.add_spares()
        boards = ({"U1", "J1"}, {"U3", "J16"}, {"U4", "J17"}, {"J2", "J3", "J4"})
        for name, members in self.build().nets.items():
            refs = {r for r, _ in members}
            with self.subTest(net=name):
                self.assertEqual(sum(1 for b in boards if refs & b), 1)

    def test_spare_heads_are_copies_of_the_mcu_and_the_head_connector(self):
        self.add_spares()
        comps = {c.ref: c for c in self.build().comps}
        for mcu, head in (("U3", "J16"), ("U4", "J17")):
            with self.subTest(mcu=mcu):
                self.assertEqual(comps[mcu].registry, S3_SOCKET)
                self.assertEqual(comps[mcu].value, comps["U1"].value)
                self.assertEqual(comps[head].registry, "test-cable")

    def test_head_no_connect_applies_to_every_copy(self):
        self.add_spares()
        nl = self.build()
        for ref in ("U1", "U3", "U4"):
            self.assertIn((ref, "12"), nl.no_connect)  # 3V3

    # A carrier split into two PCBs: board.toml [project] side = "main" holds
    # every part but the heads; a second project, side = "head" with `join`
    # naming the first project's directory, holds the MCU copies, the head
    # connectors and the cable's head_parts.
    HOLE_SLUG = "m2-mounting-hole"

    def split(self, head_parts: str = '["hole"]') -> Path:
        """Add a head hole, a main board.toml and a head project; return the latter."""
        rel = f"docs/reference/parts/{self.HOLE_SLUG}.toml"
        (self.root / rel).write_bytes((REPO_ROOT / rel).read_bytes())
        self.edit(
            self.toml,
            'build = "carrier"\n',
            f'head_parts = {head_parts}\nbuild = "carrier"\n',
        )
        with self.toml.open("a", encoding="utf-8") as f:
            f.write(
                '\n[parts.hole]\nname = "Head hole"\nkind = "mounting-hole"\n'
                f'build = "carrier"\npart = "{self.HOLE_SLUG}"\nref = "H1"\n'
            )
        self.board_toml(self.project, 'name = "main"\nside = "main"\n')
        head = self.project / "head"
        self.board_toml(head, 'name = "head"\nside = "head"\njoin = ".."\n')
        return head

    def board_toml(self, project: Path, body: str) -> None:
        path = project / "hardware/carrier/board.toml"
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(f"[project]\n{body}", encoding="utf-8")

    def whole(self) -> netlist.Netlist:
        """The unsplit netlist of the current hardware.toml."""
        board = self.project / "hardware/carrier/board.toml"
        saved = board.read_text(encoding="utf-8")
        board.unlink()
        try:
            return self.build()
        finally:
            board.write_text(saved, encoding="utf-8")

    def test_the_main_side_leaves_out_the_heads(self):
        self.add_spares()
        self.split()
        nl = self.build()
        self.assertEqual([c.ref for c in nl.comps], ["J2", "J3", "J4"])
        self.assertFalse([n for n in nl.nets if n.startswith("HEAD")])
        self.assertFalse([r for r, _ in nl.no_connect if r not in {"J2", "J3", "J4"}])

    def test_the_head_side_holds_the_heads_and_their_parts(self):
        self.add_spares()
        head = self.split()
        nl = netlist.build(head, self.root)
        self.assertEqual(
            [c.ref for c in nl.comps], ["H1", "J1", "J16", "J17", "U1", "U3", "U4"]
        )
        self.assertTrue(all(n.startswith("HEAD") for n in nl.nets), list(nl.nets))
        self.assertIn(("U1", "12"), nl.no_connect)
        self.assertEqual(nl.project, head)

    def test_the_two_sides_together_are_the_whole_carrier(self):
        self.add_spares()
        head = self.split()
        main, heads, whole = self.build(), netlist.build(head, self.root), self.whole()
        self.assertEqual(
            sorted(c.ref for c in main.comps + heads.comps),
            sorted(c.ref for c in whole.comps),
        )
        self.assertEqual({**main.nets, **heads.nets}, whole.nets)
        self.assertEqual(
            sorted(main.no_connect + heads.no_connect), sorted(whole.no_connect)
        )

    def test_a_net_cannot_span_both_boards(self):
        # The I2C sensor named as a head part puts I2C_SDA_PIN on both PCBs.
        self.split('["hole", "sensor"]')
        self.fails(r"net 'I2C_SCL_PIN' joins the head board \(J3\) and the main board")

    def test_a_side_needs_a_cable(self):
        text = self.toml.read_text(encoding="utf-8")
        self.toml.write_text(text[: text.index("[[cables]]")], encoding="utf-8")
        self.board_toml(self.project, 'name = "main"\nside = "main"\n')
        self.fails(r"side = 'main' splits the carrier at a \[\[cables\]\] entry")

    def test_side_takes_main_or_head(self):
        self.board_toml(self.project, 'name = "main"\nside = "left"\n')
        self.fails(r"\[project\] side must be one of \['main', 'head'\]")

    def test_join_names_a_project_with_a_hardware_toml(self):
        head = self.split()
        self.board_toml(head, 'name = "head"\nside = "head"\njoin = "../nowhere"\n')
        with self.assertRaisesRegex(
            KicadError, r"join = '../nowhere': no hardware.toml"
        ):
            netlist.build(head, self.root)


# --- Board pages on carrier parts (#750 step 2) -----------------------------------
# robocar's breakouts name a `board` page that documents a module's
# headers, not a GPIO pin map. Only a `pin_numbers` entry reads its page; a
# breakout's [pins] come from the registry, so its page must not be parsed.

BREAKOUT_PAGE = "docs/reference/boards/adafruit-tca9548a.md"


class BoardPageTests(unittest.TestCase):
    def setUp(self):
        BusNetTests.setUp(self)  # the same stand-in project, without its tests

    def add_board(self, part: str, page: str) -> None:
        text = self.toml.read_text(encoding="utf-8")
        old = f"[parts.{part}]\n"
        self.assertEqual(text.count(old), 1, old)
        self.toml.write_text(
            text.replace(old, f'{old}board = "{page}"\n'), encoding="utf-8"
        )

    def test_a_breakout_board_page_is_not_parsed(self):
        before = netlist.as_dict(netlist.build(self.project, self.root))
        self.copy_page()
        self.add_board("mux", BREAKOUT_PAGE)
        after = netlist.as_dict(netlist.build(self.project, self.root))
        self.assertEqual(after, before)

    def copy_page(self) -> None:
        dest = self.root / BREAKOUT_PAGE
        dest.parent.mkdir(parents=True, exist_ok=True)
        dest.write_text(
            (REPO_ROOT / BREAKOUT_PAGE).read_text(encoding="utf-8"), encoding="utf-8"
        )

    def test_a_pin_numbers_part_on_a_breakout_page_is_a_fail_line(self):
        # The join accepts the page (it has a physical layout); the pin_numbers
        # mapping needs a GPIO pin table, which a breakout page does not have.
        self.copy_page()
        with self.toml.open("a", encoding="utf-8") as f:
            f.write(
                '\n[parts.spare]\nname = "Spare XIAO"\nkind = "mcu"\n'
                'part = "seeed-xiao-rp2350-socket"\nref = "U2"\n'
                f'board = "{BREAKOUT_PAGE}"\n'
            )
        msg = r"adafruit-tca9548a\.md: no pin-mapping table"
        with self.assertRaisesRegex(KicadError, msg):
            netlist.build(self.project, self.root)
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            self.assertEqual(netlist.main([str(self.project)], self.root), 1)
        self.assertRegex(out.getvalue(), rf"(?m)^FAIL: .*{msg}")


class RobocarPowerSwitchTests(unittest.TestCase):
    """The socketed robocar carrier's power switch, latch and divider (ADR-038, #1270).

    Reads the committed hardware.toml and the registry: the pin numbers below
    are the cable's (idc-2x08-xiao-cable: pin 11 is D7, pin 8 is D3) and the
    expander mirror header's (J18 pin 6 is GPB0).
    """

    @classmethod
    def setUpClass(cls):
        cls.nets = netlist.build(
            REPO_ROOT / "packages/robotics/robocar", REPO_ROOT
        ).nets

    def test_hold_reaches_the_latch_through_the_cable(self):
        # HOLD: the cable's pin 11 (main end J1), the hold FET's gate and its
        # pull-down, and nothing else.
        self.assertEqual(
            set(self.nets["PWR_HOLD"]), {("J1", "11"), ("Q3", "1"), ("R16", "1")}
        )

    def test_the_divider_reads_the_switched_rail_into_the_cable(self):
        self.assertEqual(
            set(self.nets["PACK_SENSE"]),
            {("J1", "8"), ("R17", "2"), ("R18", "1"), ("C9", "1")},
        )
        # R17 is on VBAT, after the switch and the fuse, so it draws nothing
        # while the robot is off.
        self.assertIn(("R17", "1"), self.nets["VBAT"])
        self.assertIn(("F1", "2"), self.nets["VBAT"])

    def test_the_input_stage_is_the_switched_block(self):
        # XT30 + -> reverse-polarity FET Q1; the switch FET Q2 and the fuse
        # follow; the latch drives the switch's gate net through D2.
        # The charger's BAT pins (U5 13 and 14) and its two BAT capacitors
        # join the pack side of the input stage (#1272) through their own PTC,
        # F2, so a shorted BAT capacitor is fused (#1280).
        self.assertEqual(
            set(self.nets["PACK_IN"]), {("J3", "2"), ("Q1", "5"), ("F2", "1")}
        )
        self.assertEqual(
            set(self.nets["CHG_BAT"]),
            {
                ("F2", "2"),
                ("U5", "13"),
                ("U5", "14"),
                ("C16", "1"),
                ("C17", "1"),
                ("C20", "1"),
            },
        )
        self.assertIn(("D2", "2"), self.nets["PWR_SW"])
        self.assertIn(("R15", "2"), self.nets["PWR_SW"])

    def test_the_button_sense_is_on_the_expander_not_the_mcu(self):
        # No MCU pad is left for it: SENSE is the MCP23017's GPB0 (A5) and the
        # mirror header's matching pin, with R32 pulling it up to 3V3 against
        # D2's leakage (#1280).
        self.assertEqual(
            set(self.nets["PWR_SENSE"]),
            {("A5", "13"), ("D3", "2"), ("J18", "6"), ("R32", "2")},
        )
        self.assertIn(("R32", "1"), self.nets["+3V3"])
        self.assertNotIn("J1", {ref for ref, _ in self.nets["PWR_SENSE"]})


class RobocarChargerTests(unittest.TestCase):
    """The socketed robocar carrier's USB-C charger (ADR-038, #1272).

    The USB-C receptacle is J20 (HRO TYPE-C-31-M-12: VBUS A4 A9 B4 B9, CC1 A5,
    CC2 B5, shield SH) and the balance header J21 (1 B-, 2 midpoint, 3 B+).
    """

    @classmethod
    def setUpClass(cls):
        cls.nets = netlist.build(
            REPO_ROOT / "packages/robotics/robocar", REPO_ROOT
        ).nets

    def _net_of(self, ref, pin):
        for name, pins in self.nets.items():
            if (ref, pin) in pins:
                return name
        return None

    def test_the_port_vbus_reaches_only_the_charger(self):
        # All four receptacle VBUS pins, the charger's VBUS pin (U5 23) and its
        # 1 uF capacitor: nothing else, so nothing feeds the XIAO's 5V pin
        # (its VBUS, #1252) from this port.
        vbus = {("J20", p) for p in ("A4", "A9", "B4", "B9")}
        self.assertEqual(
            set(self.nets["CHG_VBUS"]), vbus | {("U5", "23"), ("C10", "1")}
        )

    def test_the_status_led_lights_from_regn_into_stat(self):
        # STAT is open drain, LOW while charging (SLUSD89B §6): REGN, R33, D4's
        # anode, D4's cathode on STAT.
        self.assertEqual(set(self.nets["CHG_STAT"]), {("U5", "2"), ("D4", "1")})
        self.assertEqual(set(self.nets["CHG_STAT_LED"]), {("R33", "2"), ("D4", "2")})
        self.assertEqual(self._net_of("R33", "1"), "CHG_REGN")

    def test_the_port_cc_pins_are_on_their_own_pull_downs(self):
        self.assertEqual(set(self.nets["CHG_CC1"]), {("J20", "A5"), ("R30", "1")})
        self.assertEqual(set(self.nets["CHG_CC2"]), {("J20", "B5"), ("R31", "1")})

    def test_pg_and_cd_reach_the_expander_and_its_mirror_header(self):
        # #1315: PG (U5 1) on GPB1, CD (U5 3) on GPA7, which the MCP23017 only
        # drives; A5 is the module's socket, J18 the header beside it.
        self.assertEqual(self._net_of("U5", "1"), "CHG_PG")
        self.assertEqual(self._net_of("U5", "3"), "CHG_CD")
        for net in ("CHG_PG", "CHG_CD"):
            self.assertEqual(
                sorted(ref for ref, _ in self.nets[net]), ["A5", "J18", "U5"]
            )

    def test_the_midpoint_is_the_only_balance_wire(self):
        mid = set(self.nets["CHG_MID"])
        self.assertIn(("J21", "2"), mid)
        self.assertIn(("R20", "2"), mid)
        # The end pins are the raw cell terminals: on no net with anything
        # else, so the BMS's switch cannot be bypassed through the carrier.
        for pin in ("1", "3"):
            net = self._net_of("J21", pin)
            self.assertTrue(
                net is None or len(self.nets[net]) == 1,
                f"J21 {pin} is connected: {net}",
            )

    def test_the_port_ground_and_shield_are_the_carrier_ground(self):
        for pin in ("A1", "A12", "B1", "B12", "SH"):
            self.assertEqual(self._net_of("J20", pin), "GND")
        self.assertEqual(self._net_of("U5", "25"), "GND")


class CarrierTopologyTests(unittest.TestCase):
    """Nets the carriers share by decision, not by a common file."""

    @staticmethod
    def _nets(project: str) -> dict[str, set[tuple[str, str]]]:
        nets = netlist.build(REPO_ROOT / "packages/robotics" / project, REPO_ROOT).nets
        return {name: set(pins) for name, pins in nets.items()}

    def test_the_usb_bat_jumper_is_the_diodes_only_feed(self):
        # #1252, #1315: the 5V rail reaches D1's anode through JP1 alone, so an
        # open JP1 leaves the XIAO's VBUS to USB.
        for project, rail in (
            ("balancebot", "BUCK_5V"),
            ("robocar", "+5V"),
            ("robocar/integrated", "+5V"),
        ):
            with self.subTest(project=project):
                nets = self._nets(project)
                self.assertEqual(nets["BAT_5V"], {("JP1", "2"), ("D1", "2")})
                self.assertIn(("JP1", "1"), nets[rail])
                self.assertIn(("D1", "1"), nets["XIAO_5V"])
                self.assertFalse(nets["XIAO_5V"] & nets[rail])

    def test_the_supply_test_header_keeps_rails_apart(self):
        # #969: every other pin is GND.
        for project, ref in (
            ("balancebot", "J8"),
            ("robocar", "J11"),
            ("robocar/integrated", "J11"),
        ):
            with self.subTest(project=project):
                gnd = self._nets(project)["GND"]
                on_gnd = [(ref, str(n)) in gnd for n in range(1, 6)]
                self.assertEqual(on_gnd, [False, True, False, True, False])

    def test_the_integrated_pack_divider_crosses_the_ribbon(self):
        # #1270: main board J1:9 to the divider, head J2:9 to the XIAO's D3.
        nets = self._nets("robocar/integrated")
        self.assertEqual(
            nets["PACK_SENSE"], {("J1", "9"), ("R28", "2"), ("R29", "1"), ("C22", "1")}
        )
        self.assertIn(("J2", "9"), nets["HEAD_PACK_SENSE"])
        self.assertIn(("R28", "1"), nets["VBAT"])


if __name__ == "__main__":
    unittest.main()
