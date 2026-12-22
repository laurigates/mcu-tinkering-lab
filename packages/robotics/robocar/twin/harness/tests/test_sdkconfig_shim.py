"""The twin's sdkconfig.h holds the values the robot is built with.

src/shims/sdkconfig.h gives the firmware sources the twin compiles their
Kconfig symbols. A value that is not the Kconfig default would have the twin
run a robot nobody ships. (tests/drift_guard.py covers the other direction: a
symbol a source reads and the shim lacks.)
"""

import re
from pathlib import Path

ROBOCAR = Path(__file__).resolve().parents[3]
SHIM = ROBOCAR / "twin" / "src" / "shims" / "sdkconfig.h"
KCONFIG = ROBOCAR / "main" / "Kconfig.projbuild"
SDKCONFIG_DEFAULTS = ROBOCAR / "sdkconfig.defaults"


def test_every_shimmed_symbol_is_the_shipped_value():
    shim = dict(re.findall(r"^#define CONFIG_(\w+) (\S+)$", SHIM.read_text(), re.M))
    assert shim, f"no symbols read from {SHIM}"
    kconfig = dict(
        re.findall(
            r"config (\w+)\n\s+int \"[^\"]*\"\n(?:\s+range [^\n]+\n)?\s+default (\d+)",
            KCONFIG.read_text(),
        )
    )
    # A symbol sdkconfig.defaults sets is built with that value instead.
    kconfig |= dict(
        re.findall(r"^CONFIG_(\w+)=(\d+)$", SDKCONFIG_DEFAULTS.read_text(), re.M)
    )
    assert shim == {name: kconfig.get(name) for name in shim}
