"""Tests for drift_guard.py: synthetic robocar trees, then the real one.

Run: python3 -m unittest discover -s packages/robotics/robocar/twin/tests -p 'test_*.py'
"""

from __future__ import annotations

import sys
import tempfile
import textwrap
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import drift_guard

TWIN_CMAKE = """\
set(FIRMWARE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/..")
set(MAIN_SRC_DIR "${FIRMWARE_DIR}/main")
set(TEST_DIR "${FIRMWARE_DIR}/test")
set(SHIM_DIR "${TEST_DIR}/include")
add_compile_definitions(
    WIDGET_HOST_TEST=1
)
add_executable(robocar-twin
    src/twin_main.c
    # The decision path, from the firmware.
    "${MAIN_SRC_DIR}/widget.c"
    "${MAIN_SRC_DIR}/gate_core.c"
)
target_include_directories(robocar-twin PRIVATE
    "${SHIM_DIR}"
    "${MAIN_SRC_DIR}"
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    ${CJSON_INCLUDE_DIRS}
)
"""

TEST_CMAKE = """\
set(MAIN_SRC_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../main")
add_executable(test_tested_core
    "${MAIN_SRC_DIR}/tested_core.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/test_tested_core.c"
)
"""

FILES = {
    "twin/CMakeLists.txt": TWIN_CMAKE,
    "test/CMakeLists.txt": TEST_CMAKE,
    "test/include/esp_err.h": "typedef int esp_err_t;\n",
    "test/include/freertos/FreeRTOS.h": "/* host shim */\n",
    "twin/src/twin_main.c": '#include <stdio.h>\n#include "cJSON.h"\n#include "widget.h"\n',
    "main/widget.h": '#pragma once\n#include <stdint.h>\n#include "esp_err.h"\n',
    "main/widget.c": textwrap.dedent(
        """\
        #include "widget.h"
        #include "gate_core.h"

        #ifndef WIDGET_HOST_TEST
        #include "freertos/FreeRTOS.h"
        #include "esp_http_client.h"
        #else
        #include <string.h>
        #endif
        """
    ),
    "main/gate_core.h": "#pragma once\n#include <stdbool.h>\n",
    "main/gate_core.c": '#include "gate_core.h"\n',
    "main/tested_core.c": "#include <stdint.h>\n",
    "main/device_only.c": '#include "freertos/task.h"\n',
}


class DriftGuardFixture(unittest.TestCase):
    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        self.root = Path(self._tmp.name) / "robocar"
        for rel, text in FILES.items():
            self.write(rel, text)

    def tearDown(self) -> None:
        self._tmp.cleanup()

    def write(self, rel: str, text: str) -> None:
        p = self.root / rel
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(text)

    def append(self, rel: str, text: str) -> None:
        p = self.root / rel
        p.write_text(p.read_text() + text)

    def messages(self) -> list[str]:
        return [v.render(self.root) for v in drift_guard.check(self.root)]

    # ---- the clean tree ------------------------------------------------

    def test_clean_tree_passes(self) -> None:
        self.assertEqual(self.messages(), [])

    def test_device_branch_of_a_host_test_ifdef_is_not_read(self) -> None:
        # widget.c includes FreeRTOS and esp_http_client.h under
        # #ifndef WIDGET_HOST_TEST, which the twin defines.
        self.assertEqual(self.messages(), [])

    def test_a_main_source_the_twin_does_not_compile_is_not_checked(self) -> None:
        # device_only.c includes freertos/task.h and is in no twin source list.
        self.assertEqual(self.messages(), [])

    # ---- rule 1: includes ----------------------------------------------

    def test_twin_compiled_source_gaining_freertos_fails(self) -> None:
        self.append("main/gate_core.c", '#include "freertos/FreeRTOS.h"\n')
        msgs = self.messages()
        self.assertEqual(len(msgs), 1, msgs)
        self.assertIn("main/gate_core.c:2", msgs[0])
        self.assertIn("freertos/FreeRTOS.h", msgs[0])

    def test_freertos_fails_even_though_a_shim_provides_it(self) -> None:
        self.assertTrue((self.root / "test/include/freertos/FreeRTOS.h").is_file())
        self.append("main/widget.c", "#include <freertos/FreeRTOS.h>\n")
        self.assertEqual(len(self.messages()), 1)

    def test_header_included_by_a_twin_source_is_followed(self) -> None:
        self.append("main/gate_core.h", '#include "freertos/semphr.h"\n')
        msgs = self.messages()
        self.assertEqual(len(msgs), 1, msgs)
        self.assertIn("main/gate_core.h", msgs[0])

    def test_header_reached_from_the_twins_own_source_is_followed(self) -> None:
        self.write("main/only_twin.h", '#include "driver/rmt_tx.h"\n')
        self.append("twin/src/twin_main.c", '#include "only_twin.h"\n')
        msgs = self.messages()
        self.assertEqual(len(msgs), 1, msgs)
        self.assertIn("driver/rmt_tx.h", msgs[0])

    def test_esp_idf_only_header_fails(self) -> None:
        self.append("main/gate_core.c", '#include "esp_http_client.h"\n')
        msgs = self.messages()
        self.assertEqual(len(msgs), 1, msgs)
        self.assertIn("resolves only in ESP-IDF", msgs[0])

    def test_shimmed_esp_header_passes(self) -> None:
        self.append("main/gate_core.c", '#include "esp_err.h"\n')
        self.assertEqual(self.messages(), [])

    def test_host_branch_include_fails_when_it_is_esp_idf_only(self) -> None:
        self.write(
            "main/gate_core.c",
            '#ifdef WIDGET_HOST_TEST\n#include "sdkconfig.h"\n#endif\n',
        )
        self.assertEqual(len(self.messages()), 1)

    def test_elif_and_if_expressions(self) -> None:
        self.write(
            "main/gate_core.c",
            textwrap.dedent(
                """\
                #if defined(WIDGET_HOST_TEST) && !defined(NOT_SET)
                #include <stdint.h>
                #elif 1
                #include "freertos/task.h"
                #endif
                #if WIDGET_HOST_TEST == 0
                #include "freertos/queue.h"
                #endif
                """
            ),
        )
        self.assertEqual(self.messages(), [])

    def test_unreadable_if_reads_every_branch(self) -> None:
        self.write(
            "main/gate_core.c",
            '#if __has_include("x.h")\n#include <stdint.h>\n'
            '#else\n#include "freertos/task.h"\n#endif\n',
        )
        self.assertEqual(len(self.messages()), 1)

    def test_file_local_define_counts(self) -> None:
        self.write(
            "main/gate_core.c",
            '#define LOCAL_HOST 1\n#ifndef LOCAL_HOST\n#include "freertos/task.h"\n#endif\n',
        )
        self.assertEqual(self.messages(), [])

    # ---- rule 3: CONFIG_ symbols -----------------------------------------

    def shim_sdkconfig(self) -> None:
        self.write("test/include/sdkconfig.h", "#define CONFIG_KNOWN 1\n")

    def test_config_symbol_the_shim_defines_passes(self) -> None:
        self.shim_sdkconfig()
        self.append(
            "main/gate_core.c", '#include "sdkconfig.h"\nint x = CONFIG_KNOWN;\n'
        )
        self.assertEqual(self.messages(), [])

    def test_config_symbol_missing_from_the_shim_fails(self) -> None:
        # In an #ifdef the compiler would say nothing and take the other branch.
        self.shim_sdkconfig()
        for line in ("#ifdef CONFIG_NEW\n#endif\n", "int y = CONFIG_NEW;\n"):
            with self.subTest(line=line):
                self.write("main/gate_core.c", '#include "sdkconfig.h"\n' + line)
                msgs = self.messages()
                self.assertEqual(len(msgs), 1, msgs)
                self.assertIn("main/gate_core.c:2", msgs[0])
                self.assertIn("CONFIG_NEW", msgs[0])

    def test_config_symbol_in_an_elif_is_read(self) -> None:
        self.write("main/gate_core.c", "#if 0\n#elif defined(CONFIG_NEW)\n#endif\n")
        self.assertEqual(len(self.messages()), 1)

    def test_config_symbol_in_a_comment_or_device_branch_is_not_read(self) -> None:
        self.append(
            "main/gate_core.c",
            "/* CONFIG_A\n   CONFIG_B */ // CONFIG_C\n"
            "#ifndef WIDGET_HOST_TEST\nint z = CONFIG_D;\n#endif\n",
        )
        self.assertEqual(self.messages(), [])

    # ---- rule 2: orphan cores ------------------------------------------

    def test_orphan_core_fails(self) -> None:
        self.write("main/foo_core.c", "#include <stdint.h>\n")
        msgs = self.messages()
        self.assertEqual(len(msgs), 1, msgs)
        self.assertIn("main/foo_core.c", msgs[0])
        self.assertIn("built by neither", msgs[0])

    def test_core_named_only_in_a_cmake_comment_is_still_an_orphan(self) -> None:
        self.write("main/foo_core.c", "#include <stdint.h>\n")
        self.append(
            "test/CMakeLists.txt", '# "${MAIN_SRC_DIR}/foo_core.c" was dropped\n'
        )
        self.assertEqual(len(self.messages()), 1)

    def test_core_built_by_a_host_suite_passes(self) -> None:
        self.write("main/foo_core.c", "#include <stdint.h>\n")
        self.append(
            "test/CMakeLists.txt",
            'add_executable(test_foo_core\n    "${MAIN_SRC_DIR}/foo_core.c"\n)\n',
        )
        self.assertEqual(self.messages(), [])

    def test_main_returns_nonzero_on_a_violation(self) -> None:
        self.write("main/foo_core.c", "")
        with open("/dev/null", "w") as devnull:
            stdout, sys.stdout = sys.stdout, devnull
            stderr, sys.stderr = sys.stderr, devnull
            try:
                rc = drift_guard.main(["--robocar-dir", str(self.root)])
            finally:
                sys.stdout, sys.stderr = stdout, stderr
        self.assertEqual(rc, 1)


class RealTree(unittest.TestCase):
    def test_the_robocar_tree_passes(self) -> None:
        root = drift_guard.ROBOCAR_DIR
        violations = [v.render(root) for v in drift_guard.check(root)]
        self.assertEqual(violations, [], "\n" + "\n".join(violations))

    def test_the_twin_build_is_read(self) -> None:
        # Guards the guard: a CMake reshuffle that left it reading nothing
        # would make the include rule pass vacuously.
        cm = drift_guard.CMakeFile.read(
            drift_guard.ROBOCAR_DIR / "twin" / "CMakeLists.txt"
        )
        sources, include_dirs, definitions = drift_guard.twin_build(cm)
        names = {p.name for p in sources}
        self.assertIn("planner_cycle_core.c", names)
        self.assertIn("reactive_controller.c", names)
        self.assertIn("REACTIVE_CONTROLLER_HOST_TEST", definitions)
        self.assertTrue(any(d.name == "include" for d in include_dirs))


if __name__ == "__main__":
    unittest.main()
