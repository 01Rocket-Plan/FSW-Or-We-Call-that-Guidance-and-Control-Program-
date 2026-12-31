#!/usr/bin/env python3
"""Tests for check_pinmap.py using independent fixtures (Python standard library only)."""
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.dont_write_bytecode = True
import check_pinmap as cp  # noqa: E402

FIXTURES = HERE / "pinmap_fixtures"


class PinmapCheckerTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(prefix="pinmap-test-")
        self.addCleanup(self.tmp.cleanup)
        self.repo = Path(self.tmp.name) / "repo"
        shutil.copytree(FIXTURES, self.repo)

    def read(self, rel):
        return (self.repo / rel).read_text(encoding="utf-8")

    def write(self, rel, text):
        path = self.repo / rel
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text, encoding="utf-8")

    def replace(self, rel, old, new):
        text = self.read(rel)
        self.assertIn(old, text, f"{rel} does not contain {old!r}")
        self.write(rel, text.replace(old, new, 1))

    def stage_replace(self, stage, old, new):
        text = self.read(cp.SSOT)
        start = text.index(f"namespace {stage} {{")
        end = text.index(f"}}  // namespace {stage}", start)
        body = text[start:end]
        self.assertIn(old, body)
        self.write(cp.SSOT, text[:start] + body.replace(old, new, 1) + text[end:])

    def run_checker(self, *extra):
        result = subprocess.run(
            [sys.executable, "-B", str(HERE / "check_pinmap.py"),
             "--repo", str(self.repo),
             "--constraints", str(HERE / "esp32s3_constraints.json"), *extra],
            text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        )
        self.output = result.stdout
        return result.returncode

    def assertResult(self, code, *messages, strict=False):
        actual = self.run_checker(*(["--strict-components"] if strict else []))
        self.assertEqual(actual, code, self.output)
        for message in messages:
            self.assertIn(message, self.output)

    def test_consistent_fixture_passes(self):
        self.assertResult(0, "RESULT: PASS")
        self.assertResult(0, "RESULT: PASS", strict=True)

    def test_same_pin_on_different_stages_is_allowed(self):
        parsed = cp.parse_esp32s3_pins_hpp(self.repo / cp.SSOT)
        self.assertEqual(parsed["DS"]["scalars"]["kTail1"], parsed["US"]["scalars"]["kUsChute"])
        self.assertResult(0, strict=True)

    def test_duplicate_pin(self):
        self.stage_replace("Ds", "constexpr int8_t kTail2 = 5;", "constexpr int8_t kTail2 = 4;")
        self.assertResult(1, "Duplicate GPIO 4 in kAssigned")

    def test_forbidden_pins(self):
        original = self.read(cp.SSOT)
        for pin in (0, 3, 19, 20, 26, 33, 35, 37, 43, 44, 45, 46):
            with self.subTest(pin=pin):
                self.write(cp.SSOT, original)
                self.stage_replace("Us", "constexpr int8_t kDht22 = 5;",
                                   f"constexpr int8_t kDht22 = {pin};")
                self.assertResult(1, f"[US] kAssigned: GPIO {pin} is FORBIDDEN")

    def test_nonexistent_pin(self):
        self.stage_replace("Ds", "constexpr int8_t kTail1 = 4;", "constexpr int8_t kTail1 = 25;")
        self.assertResult(1, "GPIO 25 does not exist")

    def test_spare_conflicts(self):
        self.stage_replace("Ds", "kSpare[] = {1, 2,", "kSpare[] = {4, 36,")
        self.assertResult(1, "Spare GPIO 4 overlaps", "kSpare: GPIO 36 is FORBIDDEN")

    def test_duplicate_spare(self):
        self.stage_replace("Ds", "kSpare[] = {1, 2,", "kSpare[] = {1, 1,")
        self.assertResult(1, "Duplicate GPIO 1 in kSpare")

    def test_named_pin_missing_from_assigned(self):
        self.stage_replace("Us", "kUsChute, kDht22, kI2cSda", "kUsChute, kI2cSda")
        self.assertResult(1, "Named pin constants")

    def test_adc_rules(self):
        original = self.read(cp.SSOT)
        cases = [
            ("constexpr int8_t kBattAdc = 10;", "constexpr int8_t kBattAdc = 11;", "is on ADC2"),
            ("constexpr uint8_t kBattAdcUnit = 1;", "constexpr uint8_t kBattAdcUnit = 2;", "must be ADC1"),
            ("constexpr uint8_t kBattAdcChannel = 9;", "constexpr uint8_t kBattAdcChannel = 8;", "channel mismatch"),
        ]
        for old, new, message in cases:
            with self.subTest(message=message):
                self.write(cp.SSOT, original)
                self.stage_replace("Ds", old, new)
                self.assertResult(1, message)

    def test_ledc_rules(self):
        original = self.read(cp.SSOT)
        for value, message in ((0, "Duplicate LEDC"), (8, "out of range")):
            with self.subTest(value=value):
                self.write(cp.SSOT, original)
                self.stage_replace("Ds", "kSepLedcCh[2] = {4, 5}", f"kSepLedcCh[2] = {{{value}, 5}}")
                self.assertResult(1, message)

    def test_pinmap_mismatch(self):
        self.replace(cp.PINMAP, "| 5 | DHT22 資料線", "| 6 | DHT22 資料線")
        self.assertResult(1, "[US] Esp32S3Pins.hpp vs PINMAP.md mismatch")
        self.assertResult(1, "[US] Esp32S3Pins.hpp vs PINMAP.md mismatch", strict=True)

    def test_pinmap_swapped_functions(self):
        text = self.read(cp.PINMAP)
        lines = text.splitlines(keepends=True)
        changed = 0
        for i, line in enumerate(lines):
            if line.startswith("| 8 |") and changed == 0:
                lines[i] = "| 9 |" + line[len("| 8 |"):]
                changed += 1
            elif line.startswith("| 9 |") and changed == 1:
                lines[i] = "| 8 |" + line[len("| 9 |"):]
                changed += 1
        self.write(cp.PINMAP, "".join(lines))
        self.assertResult(1, "kI2cSda documented as [9]", "kI2cScl documented as [8]")

    def test_pinmap_duplicate_row(self):
        text = self.read(cp.PINMAP)
        row = next(line for line in text.splitlines(keepends=True) if line.startswith("| 5 | DHT22"))
        self.write(cp.PINMAP, text.replace(row, row + row, 1))
        self.assertResult(1, "lists assigned GPIO 5 more than once")

    def test_pinmap_spare_reserved_and_peripheral_mismatch(self):
        original = self.read(cp.PINMAP)
        cases = [
            ("| 1、2、21、38～42 |", "| 1、2、21、38～41 |", "Spare pins in PINMAP.md"),
            ("| 19、20 | USB", "| 19、21 | USB", "Reserved pins in PINMAP.md"),
            ("LEDC ch 1 |", "LEDC ch 7 |", "LEDC differs"),
            ("ADC1_CH9", "ADC1_CH8", "battery ADC differs"),
        ]
        for old, new, message in cases:
            with self.subTest(message=message):
                self.write(cp.PINMAP, original)
                self.replace(cp.PINMAP, old, new)
                self.assertResult(1, message)

    def test_component_mismatch_default_and_strict(self):
        self.replace(cp.SERVO, "TAIL_GPIO[4] = {4, 5, 6, 7}", "TAIL_GPIO[4] = {25, 5, 6, 7}")
        self.assertResult(0, "[WARN] [COMP]", "TAIL_GPIO=[25, 5, 6, 7]", "GPIO25")
        self.assertNotIn("[ERROR]", self.output)
        self.assertResult(1, "[COMP-ERROR]", "TAIL_GPIO=[25, 5, 6, 7]", strict=True)

    def test_core_error_fails_in_both_modes(self):
        self.replace(cp.SERVO, "SEP_GPIO[2] = {15, 16}", "SEP_GPIO[2] = {16, 15}")
        self.stage_replace("Us", "constexpr int8_t kDht22 = 5;", "constexpr int8_t kDht22 = 0;")
        for strict in (False, True):
            with self.subTest(strict=strict):
                self.assertResult(1, "[ERROR]", "GPIO 0 is FORBIDDEN",
                                  strict=strict)

    def test_component_platform_aliases(self):
        self.replace(cp.SERVO, "TAIL_GPIO[4] = {4, 5, 6, 7}",
                     "TAIL_GPIO[4] = {Mcu::Esp32S3::Ds::kTail1, Ds::kTail2, "
                     "Ds::kTail3, Ds::kTail4}")
        self.assertResult(0, strict=True)

    def test_comments_are_ignored(self):
        text = self.read(cp.SERVO)
        self.write(cp.SERVO, "/* constexpr U8 TAIL_GPIO[1] = {25}; */\n"
                   "// constexpr U8 GIMBAL_GPIO[1] = {25};\n" + text)
        self.assertResult(0, strict=True)
        self.assertNotIn("obsolete GIMBAL_GPIO", self.output)

    def test_obsolete_gimbal_is_advisory(self):
        self.write(cp.SERVO, self.read(cp.SERVO) + "constexpr U8 GIMBAL_GPIO[2] = {25, 26};\n")
        self.assertResult(0, "obsolete GIMBAL_GPIO", strict=True)

    def test_camera_placeholders(self):
        self.replace(cp.CAM, "I2C_PIN_SDA: U8 default 5", "I2C_PIN_SDA: U8 default 255")
        self.replace(cp.CAM, "I2C_PIN_SCL: U8 default 6", "I2C_PIN_SCL: U8 default 0xFF")
        self.assertResult(0, "I2C_PIN_SDA is still 0xFF", "I2C_PIN_SCL is still 0xFF")
        self.assertResult(1, "I2C_PIN_SDA is still 0xFF", strict=True)

    def test_camera_is_separate_board(self):
        # Camera-side XIAO pins differ legitimately from flight-controller I2C pins.
        self.assertResult(0, strict=True)
        self.replace(cp.CAMLINK, "kFcPinSda = 8", "kFcPinSda = 7")
        self.assertResult(1, "kFcPinSda=7", strict=True)

    def test_camera_header_placeholder_and_mismatch(self):
        self.replace(cp.CAMLINK, "uint8_t pinSda = kXiaoPinSda;", "uint8_t pinSda = 0xFF;")
        self.assertResult(0, "[Component:ICamLink.hpp] pinSda is still 0xFF")
        self.assertResult(1, strict=True)

    def test_sd_logger(self):
        self.write(cp.SD, "constant SdDsMosi = 11\nconstant SdDsSck = 12\n"
                   "constant SdDsMiso = 13\nconstant SdDsCs = 14\nconstant SdUsCs = 10\n")
        self.assertResult(0, strict=True)
        self.replace(cp.SD, "SdDsCs = 14", "SdDsCs = 21")
        self.assertResult(0, "SdDsCs=21")
        self.assertResult(1, "SdDsCs=21", strict=True)
        self.replace(cp.SD, "constant SdUsCs = 10\n", "")
        self.assertResult(1, "SdUsCs not found", strict=True)

    def test_sd_logger_recorder_names(self):
        self.write(cp.SD, "constant SdSpiHostDefault = SdSpiHost.SPI2\n"
                   "constant SdSpiDsMosiGpio = 11\nconstant SdSpiDsSckGpio = 12\n"
                   "constant SdSpiDsMisoGpio = 13\nconstant SdSpiDsCsGpio = 14\n"
                   "constant SdSpiUsMosiGpio = 11\nconstant SdSpiUsSckGpio = 12\n"
                   "constant SdSpiUsMisoGpio = 13\nconstant SdSpiUsCsGpio = 10\n")
        self.write(cp.SD_HEADER, "namespace Components {\nnamespace SdSpiPins {\n\n//! 一級 MCU 的 SD SPI 接線\nstruct SdSpiPinSet {\n  SdSpiHost host;  //!< SPI 主機\n  U8 mosiGpio;     //!< MCU → SD CMD/MOSI\n  U8 sckGpio;      //!< SPI 時脈\n  U8 misoGpio;     //!< SD → MCU MISO\n  U8 csGpio;       //!< 晶片選擇\n};\n\nconst SdSpiPinSet kDsMcuSdSpi = {\n    SdSpiHostDefault, static_cast<U8>(SdSpiDsMosiGpio), static_cast<U8>(SdSpiDsSckGpio),\n    static_cast<U8>(SdSpiDsMisoGpio), static_cast<U8>(SdSpiDsCsGpio)};\n\nconst SdSpiPinSet kUsMcuSdSpi = {\n    SdSpiHostDefault, static_cast<U8>(SdSpiUsMosiGpio), static_cast<U8>(SdSpiUsSckGpio),\n    static_cast<U8>(SdSpiUsMisoGpio), static_cast<U8>(SdSpiUsCsGpio)};\n\n}  // namespace SdSpiPins\n}  // namespace Components\n\n#endif\n")
        self.assertResult(0, strict=True)
        self.replace(cp.SD, "SdSpiUsCsGpio = 10", "SdSpiUsCsGpio = 14")
        self.assertResult(0, "SdSpiUsCsGpio=14")
        self.assertResult(1, "SdSpiUsCsGpio=14", strict=True)
        self.replace(cp.SD, "SdSpiUsCsGpio = 14", "SdSpiUsCsGpio = 10")
        self.replace(cp.SD_HEADER, "static_cast<U8>(SdSpiUsCsGpio)", "static_cast<U8>(SdSpiDsCsGpio)")
        self.assertResult(1, "kUsMcuSdSpi does not reference", strict=True)
        self.replace(cp.SD, "constant SdSpiUsCsGpio = 10\n", "")
        self.assertResult(1, "SdSpiUsCsGpio not found", strict=True)

    def test_other_group_headers(self):
        cases = [
            (cp.ENV, "US_DHT22_GPIO = 5", "US_DHT22_GPIO = 6", "US_DHT22_GPIO=6"),
            (cp.GNSS, "{1, 17, 18,", "{1, 18, 17,", "txGpio=18"),
            (cp.SERVO, "CHUTE_GPIO = 4", "CHUTE_GPIO = 6", "CHUTE_GPIO=6"),
        ]
        for rel, old, new, message in cases:
            with self.subTest(rel=rel):
                original = self.read(rel)
                self.replace(rel, old, new)
                self.assertResult(0, message)
                self.assertResult(1, message, strict=True)
                self.write(rel, original)

    def test_optional_headers_may_be_absent(self):
        for rel in (cp.ENV, cp.GNSS, cp.CAMLINK):
            (self.repo / rel).unlink()
        self.assertResult(0, strict=True)

    def test_missing_or_unreadable_component_definition(self):
        self.replace(cp.SERVO, "TAIL_GPIO[4]", "RENAMED_GPIO[4]")
        self.assertResult(0, "TAIL_GPIO not found")
        self.assertResult(1, "TAIL_GPIO not found", strict=True)

    def test_unregistered_pin_header(self):
        self.write("Components/Power/PowerPins.hpp", "constexpr int X = 2;\n")
        self.assertResult(0, "Unregistered pin header")
        self.assertResult(1, "Unregistered pin header", strict=True)

    def test_missing_platform(self):
        (self.repo / cp.SSOT).unlink()
        self.assertResult(2, "Single source of truth not found")

    def test_unparseable_platform_is_not_silently_ignored(self):
        original = self.read(cp.SSOT)
        cases = [
            ("namespace Us {", "namespace Upper {"),
            ("constexpr int8_t kTail1 = 4;", "constexpr int8_t kTail1 = unknownValue;"),
            ("constexpr int8_t kSpare[]", "constexpr int8_t kRenamedSpare[]"),
        ]
        for old, new in cases:
            with self.subTest(old=old):
                self.write(cp.SSOT, original)
                self.replace(cp.SSOT, old, new)
                self.assertResult(2, "Cannot parse single source of truth")

    def test_missing_or_unparseable_pinmap(self):
        self.replace(cp.PINMAP, "## 4. UsMcu", "## 4. Other")
        self.assertResult(2, "PINMAP section for US not found")
        (self.repo / cp.PINMAP).unlink()
        self.assertResult(2, "Cannot read constraints or PINMAP")

    def test_advisory_warnings_do_not_fail(self):
        self.assertResult(0, "[WARN]", strict=True)

    def test_verification_entry_point_propagates_pin_errors(self):
        target = self.repo / "tools/verify"
        target.mkdir(parents=True)
        for name in ("fprime_verify.sh", "check_pinmap.py", "esp32s3_constraints.json"):
            shutil.copy2(HERE / name, target / name)
        # Stub only the Python test runner: the wrapper under test calls this suite,
        # so copying the suite itself would recurse.
        (target / "test_check_pinmap.py").write_text(
            "import unittest\n"
            "class Passing(unittest.TestCase):\n"
            "    def test_ok(self):\n"
            "        pass\n", encoding="utf-8")
        env = dict(os.environ)
        env.pop("REPO_ROOT", None)
        env["FPRIME_FRAMEWORK"] = str(Path(self.tmp.name) / "no-framework")
        env["WORK"] = str(Path(self.tmp.name) / "work")

        def verify():
            result = subprocess.run(
                ["bash", str(target / "fprime_verify.sh")], env=env, cwd=self.tmp.name,
                text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            )
            self.output = result.stdout
            return result.returncode

        # A component warning lets verification proceed to the framework prerequisite.
        self.replace(cp.SERVO, "SEP_GPIO[2] = {15, 16}", "SEP_GPIO[2] = {16, 15}")
        self.assertEqual(verify(), 2, self.output)
        self.assertIn("RESULT: PASS", self.output)
        self.assertIn("找不到 F´ 框架", self.output)

        self.stage_replace("Ds", "constexpr int8_t kTail2 = 5;", "constexpr int8_t kTail2 = 4;")
        self.assertEqual(verify(), 1, self.output)
        self.assertIn("Duplicate GPIO 4", self.output)
        self.assertNotIn("找不到 F´ 框架", self.output)

        shutil.copy2(FIXTURES / cp.SSOT, self.repo / cp.SSOT)
        (target / "test_check_pinmap.py").write_text(
            "import unittest\nclass Failing(unittest.TestCase):\n"
            "    def test_fail(self):\n        self.fail('fixture failure')\n",
            encoding="utf-8")
        self.assertEqual(verify(), 1, self.output)
        self.assertIn("fixture failure", self.output)


if __name__ == "__main__":
    unittest.main()
