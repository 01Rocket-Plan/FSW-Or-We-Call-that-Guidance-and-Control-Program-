#!/usr/bin/env python3
"""01RocketPlan ESP32-S3 static pin verification (Python 3 standard library only).

Single source of truth: Components/MCU/Platform/Esp32S3Pins.hpp.
See tools/verify/README.md.
"""
import argparse
import json
import os
import re
import sys
from collections import Counter

SSOT = "Components/MCU/Platform/Esp32S3Pins.hpp"
PINMAP = "docs/hardware/PINMAP.md"
SERVO = "Components/Servo/Pwm/ServoPwmPins.hpp"
SD = "Components/Recorder/SdLogger/SdLogger.fpp"
SD_HEADER = "Components/Recorder/SdLogger/SdSpiPins.hpp"
CAM = "Components/Camera/DsCam/Esp32Cam.fpp"
CAMLINK = "Components/Camera/DsCam/ICamLink.hpp"
ENV = "Components/EnvSensing/Bus/EnvSensingPins.hpp"
GNSS = "Components/Gnss/GnssDriver/GnssPins.hpp"

# PINMAP function text -> platform constant. Only names are stored here; pin values
# always come from the platform table.
FUNCTIONS = [
    (r"TAIL_1(?!\d)", "kTail1"),
    (r"TAIL_2(?!\d)", "kTail2"),
    (r"TAIL_3(?!\d)", "kTail3"),
    (r"TAIL_4(?!\d)", "kTail4"),
    (r"SEP_L", "kSepLeft"),
    (r"SEP_R", "kSepRight"),
    (r"^I2C[0-9]* +SDA", "kI2cSda"),
    (r"^I2C[0-9]* +SCL", "kI2cScl"),
    (r"^GNSS\s+(?:UART\d*\s+)?TX\b", "kGnssUartTx"),
    (r"^GNSS\s+(?:UART\d*\s+)?RX\b", "kGnssUartRx"),
    (r"^電池", "kBattAdc"),
    (r"^臍帶\s*(?:UART\d*\s*)?TX\b", "kUmbilicalUartTx"),
    (r"^臍帶\s*(?:UART\d*\s*)?RX\b", "kUmbilicalUartRx"),
    (r"^SD +.*MOSI", "kSdMosi"),
    (r"^SD +.*SCK", "kSdSck"),
    (r"^SD +.*MISO", "kSdMiso"),
    (r"^SD +.*CS$", "kSdCs"),
    (r"^上級開傘", "kUsChute"),
    (r"^上級分離斷線偵測", "kUsBreakwire"),
    (r"^上下級斷線點火互鎖與分離偵測", "kUsBreakwire"),  # 點火聯鎖分支的 PINMAP 寫法（UsMcu GPIO21）
    (r"^上下級斷線點火互鎖（", "kDsBreakwire"),  # DsMcu GPIO21
    (r"^DHT22", "kDht22"),
]
PIN_NAMES = [name for _, name in FUNCTIONS]
LEDC_FOR_PIN = {
    "kTail1": ("kTailLedcCh", 0),
    "kTail2": ("kTailLedcCh", 1),
    "kTail3": ("kTailLedcCh", 2),
    "kTail4": ("kTailLedcCh", 3),
    "kSepLeft": ("kSepLedcCh", 0),
    "kSepRight": ("kSepLedcCh", 1),
    "kUsChute": ("kUsChuteLedcCh", None),
}
RESERVED = {
    "UART0 主控台": ("kConsoleUart0Tx", "kConsoleUart0Rx"),
    "USB": ("kUsbDm", "kUsbDp"),
}

INT_TYPES = r"(?:std::)?(?:u?int(?:8|16|32|64)_t|int|U8|U16|U32|I8|I16|I32)"
DECL = re.compile(
    rf"\b(?:constexpr|const)\s+({INT_TYPES})\s+(\w+)\s*"
    r"(?:\[\s*(\d*)\s*\])?\s*=\s*([^;]+);"
)

def read_text(path):
    with open(path, "r", encoding="utf-8") as f:
        return f.read()


def strip_comments(text):
    pattern = re.compile(
        r'"(?:\\.|[^"\\\n])*"|/\*.*?\*/|//[^\n]*|^[ \t]*@[^\n]*', re.S | re.M
    )
    def repl(m):
        s = m.group(0)
        return s if s.startswith('"') else "\n" * s.count("\n") + " "
    return pattern.sub(repl, text)


def split_items(raw):
    items = [x.strip() for x in raw.split(",")]
    if items and items[-1] == "":
        items.pop()
    if any(x == "" for x in items):
        raise ValueError(f"empty element in list: {raw.strip()}")
    return items


def braces(text, open_index):
    depth = 0
    for i in range(open_index, len(text)):
        if text[i] == "{":
            depth += 1
        elif text[i] == "}":
            depth -= 1
            if depth == 0:
                return text[open_index + 1:i], i
    raise ValueError("unterminated brace")


def array_items(raw):
    raw = raw.strip()
    if not (raw.startswith("{") and raw.endswith("}")):
        raise ValueError(f"unsupported array initializer: {raw}")
    inner, end = braces(raw, 0)
    if end != len(raw) - 1:
        raise ValueError(f"unsupported array initializer: {raw}")
    return split_items(inner) if inner.strip() else []


class Scope:
    """Integer constants and arrays; resolves literals, local aliases and platform aliases."""

    def __init__(self, text, external=None, globals_=None):
        self.decls = {}
        self.external = external or {}
        self.globals = globals_ or {}
        for m in DECL.finditer(text):
            typ, name, size, raw = m.groups()
            if name in self.decls:
                raise ValueError(f"duplicate declaration: {name}")
            self.decls[name] = (typ, size is not None, size, raw.strip())

    def value(self, expr, trail=()):
        expr = expr.strip()
        if re.fullmatch(r"[+-]?(?:0[xX][0-9a-fA-F]+|\d+)", expr):
            sign = -1 if expr.startswith("-") else 1
            body = expr.lstrip("+-")
            return sign * int(body, 16 if body.lower().startswith("0x") else 10)
        if expr in self.decls:
            if expr in trail:
                raise ValueError(f"cyclic constant: {expr}")
            _, is_array, size, raw = self.decls[expr]
            if not is_array:
                return self.value(raw, trail + (expr,))
            items = array_items(raw)
            if size and int(size) != len(items):
                raise ValueError(
                    f"{expr}: declared size {size} but has {len(items)} elements"
                )
            out = []
            for item in items:
                v = self.value(item, trail + (expr,))
                if not isinstance(v, int):
                    raise ValueError(f"{expr}: non-integer array element {item}")
                out.append(v)
            return out
        if expr in self.globals:
            return self.globals[expr]
        if expr in self.external:
            return self.external[expr]
        raise ValueError(f"unsupported constant expression: {expr}")

    def integer(self, expr):
        v = self.value(expr)
        if not isinstance(v, int):
            raise ValueError(f"expected an integer: {expr}")
        return v


def extract_namespace(text, name):
    matches = list(re.finditer(rf"\bnamespace\s+{name}\s*\{{", text))
    if len(matches) != 1:
        raise ValueError(f"namespace {name}: expected one definition, found {len(matches)}")
    return braces(text, matches[0].end() - 1)[0]


def parse_esp32s3_pins_hpp(hpp_path):
    text = strip_comments(read_text(hpp_path))
    bodies = {ns: extract_namespace(text, ns) for ns in ("Ds", "Us")}
    # Reserved pins and kNoPin are shared by both stages.
    globals_ = {}
    outer = text
    for body in bodies.values():
        outer = outer.replace(body, "", 1)
    global_names = ["kNoPin"] + [n for names in RESERVED.values() for n in names]
    for name in global_names:
        matches = list(re.finditer(
            rf"\bconstexpr\s+{INT_TYPES}\s+{name}\s*=\s*(-?(?:0[xX][0-9a-fA-F]+|\d+))\s*;",
            outer,
        ))
        if len(matches) != 1:
            raise ValueError(f"{name}: expected one integer definition, found {len(matches)}")
        raw = matches[0].group(1)
        globals_[name] = -int(raw[1:], 0) if raw.startswith("-") else int(raw, 0)
    if globals_.get("kNoPin") != -1:
        raise ValueError("kNoPin must be defined as -1")

    result = {"globals": globals_}
    for stage, ns in (("DS", "Ds"), ("US", "Us")):
        scope = Scope(bodies[ns], globals_=globals_)
        scalars, arrays, types = {}, {}, {}
        for name, (typ, is_array, _, _) in scope.decls.items():
            (arrays if is_array else scalars)[name] = scope.value(name)
            types[name] = typ
        for req in ("kAssigned", "kSpare"):
            if req not in arrays:
                raise ValueError(f"{ns}::{req} not found")
        for req in PIN_NAMES + ["kBattAdcUnit", "kBattAdcChannel"]:
            if req not in scalars:
                raise ValueError(f"{ns}::{req} not found")
        for req in PIN_NAMES:
            if types[req] != "int8_t":
                raise ValueError(f"{ns}::{req} must be int8_t")
        result[stage] = {"scalars": scalars, "arrays": arrays, "types": types}
    return result


def parse_gpio_list(text):
    text = text.strip()
    out = []
    for part in re.split(r"[、,，]\s*", text):
        part = part.strip()
        m = re.fullmatch(r"(?:GPIO)?(\d+)(?:\s*[～~–-]\s*(?:GPIO)?(\d+))?", part)
        if not m:
            raise ValueError(f"unsupported GPIO list in PINMAP: {text}")
        lo = int(m.group(1))
        hi = int(m.group(2)) if m.group(2) is not None else lo
        if hi < lo or hi - lo > 100:
            raise ValueError(f"invalid GPIO range in PINMAP: {text}")
        out.extend(range(lo, hi + 1))
    return out


def identify_function(func):
    for pattern, name in FUNCTIONS:
        if re.search(pattern, func):
            return name
    return None


def parse_pinmap_md(md_path):
    tables = {s: {"assigned": [], "spare": [], "reserved": []} for s in ("DS", "US")}
    found = set()
    stage = None
    for lineno, line in enumerate(read_text(md_path).splitlines(), 1):
        if line.startswith("## "):
            stage = None
            if re.match(r"##\s+3\.\s+DsMcu\b", line):
                stage = "DS"
            elif re.match(r"##\s+4\.\s+UsMcu\b", line):
                stage = "US"
            if stage:
                if stage in found:
                    raise ValueError(f"duplicate PINMAP section for {stage}")
                found.add(stage)
            continue
        if not stage or not line.lstrip().startswith("|"):
            continue
        cols = [c.strip() for c in line.strip().strip("|").split("|")]
        if cols[0] == "GPIO" or all(re.fullmatch(r":?-+:?", c) for c in cols):
            continue
        if len(cols) < 5:
            raise ValueError(f"PINMAP line {lineno}: expected at least 5 columns")
        try:
            gpios = parse_gpio_list(cols[0])
        except ValueError as e:
            raise ValueError(f"PINMAP line {lineno}: {e}") from e
        row = {
            "gpios": gpios, "func": cols[1], "periph": cols[2],
            "status": cols[4].replace("*", "").strip(), "line": lineno,
        }
        status = row["status"]
        if status.startswith(("分配", "預留")):
            tables[stage]["assigned"].append(row)
        elif status.startswith("備用"):
            tables[stage]["spare"].append(row)
        elif status.startswith("保留"):
            tables[stage]["reserved"].append(row)
        else:
            raise ValueError(f"PINMAP line {lineno}: unknown status '{status}'")
    for stage in ("DS", "US"):
        if stage not in found:
            raise ValueError(f"PINMAP section for {stage} not found")
        if not tables[stage]["assigned"]:
            raise ValueError(f"PINMAP has no assigned pins for {stage}")
    return tables


def forbidden_pins(c):
    out = {}
    for cat, info in c["forbidden"].items():
        for g in info["gpios"]:
            out[g] = (cat, info["reason"], info["ref"])
    return out


def ledc_channel(data, name):
    channel_name, index = LEDC_FOR_PIN[name]
    try:
        if index is None:
            return data["scalars"][channel_name]
        return data["arrays"][channel_name][index]
    except (KeyError, IndexError):
        return None


def check_stage(stage, data, c):
    errors, warnings = [], []
    s, a = data["scalars"], data["arrays"]
    valid = set(c["valid_gpios"])
    forbidden = forbidden_pins(c)
    assigned, spare = a["kAssigned"], a["kSpare"]

    for label, pins in (("kAssigned", assigned), ("kSpare", spare)):
        for g, n in Counter(pins).items():
            if n > 1:
                errors.append(f"[{stage}] Duplicate GPIO {g} in {label}")
        for g in pins:
            if g not in valid:
                errors.append(f"[{stage}] {label}: GPIO {g} does not exist on {c['soc']}")
            elif g in forbidden:
                cat, reason, ref = forbidden[g]
                errors.append(
                    f"[{stage}] {label}: GPIO {g} is FORBIDDEN ({cat}: {reason}; {ref})"
                )
    for g in sorted(set(spare) & set(assigned)):
        errors.append(f"[{stage}] Spare GPIO {g} overlaps with kAssigned")

    # Every named pin must be represented exactly once in kAssigned.
    named = []
    for name, typ in data["types"].items():
        if typ == "int8_t" and name in s and s[name] != -1:
            named.append(s[name])
    if Counter(named) != Counter(assigned):
        errors.append(
            f"[{stage}] Named pin constants {sorted(named)} != kAssigned {sorted(assigned)}"
        )
    for name, members in (
        ("kTail", ["kTail1", "kTail2", "kTail3", "kTail4"]),
        ("kSep", ["kSepLeft", "kSepRight"]),
    ):
        if name in a:
            expected = [s[m] for m in members]
            if a[name] != expected:
                errors.append(f"[{stage}] {name}={a[name]} != named constants {expected}")
        elif any(s[m] != -1 for m in members):
            errors.append(f"[{stage}] {name} array not found")

    for g in assigned:
        for cat in ("devkit_rgb_led_v1_0", "devkit_rgb_led_v1_1", "jtag"):
            info = c["caution"][cat]
            if g in info["gpios"]:
                warnings.append(f"[{stage}] GPIO {g} caution ({cat}): {info['reason']}")

    adc_pin, adc_unit, adc_ch = s["kBattAdc"], s["kBattAdcUnit"], s["kBattAdcChannel"]
    adc1 = {int(k): v for k, v in c["adc"]["adc1_wifi_safe"].items()}
    adc2 = {int(k): v for k, v in c["adc"]["adc2_wifi_conflict"].items()}
    if adc_unit != 1:
        errors.append(
            f"[{stage}] Battery ADC GPIO{adc_pin} uses ADC{adc_unit}, must be ADC1 (WiFi active)"
        )
    if adc_pin in adc2:
        errors.append(f"[{stage}] Battery ADC GPIO{adc_pin} is on ADC2 (unusable with WiFi)")
    elif adc_pin not in adc1:
        errors.append(f"[{stage}] Battery ADC GPIO{adc_pin} is not an ADC1 pin")
    elif adc1[adc_pin] != adc_ch:
        errors.append(
            f"[{stage}] Battery ADC GPIO{adc_pin} channel mismatch: "
            f"declared CH{adc_ch}, datasheet CH{adc1[adc_pin]}"
        )

    for name in LEDC_FOR_PIN:
        if s[name] != -1 and ledc_channel(data, name) is None:
            errors.append(f"[{stage}] Missing LEDC channel for {name}")
    ledc_max = c["peripherals"]["ledc"]["max_channels"]
    ledc = []
    for k, v in a.items():
        if k.endswith("LedcCh"):
            ledc.extend(v)
    for k, v in s.items():
        if k.endswith("LedcCh"):
            ledc.append(v)
    if len(ledc) != len(set(ledc)):
        errors.append(f"[{stage}] Duplicate LEDC channel assignment: {ledc}")
    for ch in ledc:
        if ch < 0 or ch >= ledc_max:
            errors.append(f"[{stage}] LEDC channel {ch} out of range 0..{ledc_max - 1}")

    iomux = c["peripherals"]["spi2_fspi"]["iomux"]
    for role, key in (("mosi", "kSdMosi"), ("sck", "kSdSck"),
                      ("miso", "kSdMiso"), ("cs0", "kSdCs")):
        g = s[key]
        if g != -1 and g != iomux[role]:
            warnings.append(
                f"[{stage}] SPI2 {role.upper()} uses GPIO{g} instead of "
                f"IO-MUX fast-path GPIO{iomux[role]} (uses GPIO matrix)"
            )

    headers = c["devkitc1_v1_1_headers"]
    pin_to_hdr = {
        gpio: (hdr, int(pos))
        for hdr, mapping in headers.items()
        for pos, gpio in mapping.items()
    }
    j1 = sum(1 for g in assigned if pin_to_hdr.get(g, ("", 0))[0] == "J1")
    j3 = sum(1 for g in assigned if pin_to_hdr.get(g, ("", 0))[0] == "J3")
    if j1 >= 10 and j3 <= 2:
        warnings.append(f"[{stage}] DevKitC-1 header imbalance: {j1} assigned pins on J1 vs {j3} on J3")

    sda, scl = s["kI2cSda"], s["kI2cScl"]
    if sda in pin_to_hdr and scl in pin_to_hdr:
        h1, p1 = pin_to_hdr[sda]
        h2, p2 = pin_to_hdr[scl]
        if h1 == h2:
            between = [headers[h1].get(str(pos)) for pos in range(min(p1, p2) + 1, max(p1, p2))]
            straps = [g for g in between if g in c["forbidden"]["strapping"]["gpios"]]
            if straps:
                warnings.append(
                    f"[{stage}] I2C SDA(GPIO{sda},{h1}-{p1}) and SCL(GPIO{scl},{h2}-{p2}) "
                    f"are split by strapping pin(s) GPIO{straps}"
                )
    return errors, warnings


def cross_check_pinmap_md(parsed, tables):
    errors = []
    for stage in ("DS", "US"):
        data, table = parsed[stage], tables[stage]
        s, a = data["scalars"], data["arrays"]
        documented = [g for row in table["assigned"] for g in row["gpios"]]
        for g, n in Counter(documented).items():
            if n > 1:
                errors.append(f"[{stage}] PINMAP.md lists assigned GPIO {g} more than once")
        hpp_set, md_set = set(a["kAssigned"]), set(documented)
        if hpp_set != md_set:
            errors.append(
                f"[{stage}] Esp32S3Pins.hpp vs PINMAP.md mismatch: "
                f"only_in_hpp={sorted(hpp_set - md_set)}, only_in_md={sorted(md_set - hpp_set)}"
            )

        seen = set()
        for row in table["assigned"]:
            where = f"[{stage}] PINMAP.md line {row['line']}"
            name = identify_function(row["func"])
            if name is None:
                errors.append(f"{where}: unrecognized function '{row['func']}'")
                continue
            if name in seen:
                errors.append(f"{where}: duplicate function {name}")
            seen.add(name)
            if row["gpios"] != [s[name]]:
                errors.append(
                    f"{where}: {name} documented as {row['gpios']} != Esp32S3Pins {s[name]}"
                )
            if name in LEDC_FOR_PIN:
                m = re.search(r"\bLEDC\s+ch\s+(\d+)", row["periph"])
                expected = ledc_channel(data, name)
                if not m or int(m.group(1)) != expected:
                    errors.append(
                        f"{where}: {name} LEDC differs from Esp32S3Pins channel {expected}"
                    )
            if name == "kBattAdc":
                m = re.search(r"ADC(\d+)_CH(\d+)", row["func"])
                expected = (s["kBattAdcUnit"], s["kBattAdcChannel"])
                if not m or (int(m.group(1)), int(m.group(2))) != expected:
                    errors.append(
                        f"{where}: battery ADC differs from Esp32S3Pins "
                        f"ADC{expected[0]}_CH{expected[1]}"
                    )
                if row["periph"] != f"ADC{expected[0]}":
                    errors.append(
                        f"{where}: battery ADC peripheral '{row['periph']}' != ADC{expected[0]}"
                    )
        for name in PIN_NAMES:
            if s[name] != -1 and name not in seen:
                errors.append(f"[{stage}] Esp32S3Pins {name} is missing from PINMAP.md")

        spare = [g for row in table["spare"] for g in row["gpios"]]
        if Counter(spare) != Counter(a["kSpare"]):
            errors.append(
                f"[{stage}] Spare pins in PINMAP.md {sorted(spare)} != "
                f"Esp32S3Pins kSpare {sorted(a['kSpare'])}"
            )
        reserved = {row["func"]: row["gpios"] for row in table["reserved"]}
        if len(reserved) != len(table["reserved"]):
            errors.append(f"[{stage}] PINMAP.md has duplicate reserved functions")
        expected_reserved = {
            func: [parsed["globals"].get(n) for n in names]
            for func, names in RESERVED.items()
        }
        if reserved != expected_reserved:
            errors.append(
                f"[{stage}] Reserved pins in PINMAP.md {reserved} != "
                f"Esp32S3Pins {expected_reserved}"
            )
    return errors


def platform_aliases(parsed):
    aliases = {"kNoPin": parsed["globals"]["kNoPin"]}
    for stage, ns in (("DS", "Ds"), ("US", "Us")):
        for group in ("scalars", "arrays"):
            for name, value in parsed[stage][group].items():
                for prefix in (f"{ns}::", f"Esp32S3::{ns}::", f"Mcu::Esp32S3::{ns}::"):
                    aliases[prefix + name] = value
    return aliases


def fpp_value(text, kind, name):
    if kind == "constant":
        pattern = rf"\bconstant\s+{name}\s*(?::\s*\w+)?\s*=\s*([^\n]+)"
    else:
        pattern = rf"\bparam\s+{name}\s*:\s*\w+\s+default\s+([^\n]+)"
    matches = re.findall(pattern, text)
    if len(matches) > 1:
        raise ValueError(f"duplicate {kind} {name}")
    if not matches:
        return None
    raw = matches[0].strip()
    seen = {name}
    while re.fullmatch(r"[A-Za-z_]\w*", raw):
        if raw in seen:
            raise ValueError(f"cyclic FPP constant {raw}")
        seen.add(raw)
        m = re.search(rf"\bconstant\s+{raw}\s*(?::\s*\w+)?\s*=\s*([^\n]+)", text)
        if not m:
            raise ValueError(f"unsupported FPP value for {name}: {raw}")
        raw = m.group(1).strip()
    return Scope("").integer(raw)


def cross_check_component_headers(repo, parsed, c):
    errors, warnings = [], []
    valid = set(c["valid_gpios"])
    forbidden = forbidden_pins(c)
    aliases = platform_aliases(parsed)

    def load(rel, required=False):
        path = os.path.join(repo, rel)
        if not os.path.exists(path):
            if required:
                errors.append(f"[Component:{os.path.basename(rel)}] File not found: {rel}")
            return None
        return strip_comments(read_text(path))

    def compare(rel, label, values, expected, tag, valid_check=True):
        prefix = f"[Component:{os.path.basename(rel)}] {label}"
        if values != expected:
            errors.append(f"{prefix}={values} != Esp32S3Pins {tag}={expected}")
        if valid_check:
            for g in values if isinstance(values, list) else [values]:
                if g not in valid or g in forbidden:
                    errors.append(f"{prefix} uses invalid/forbidden ESP32-S3 GPIO{g}")

    def servo():
        text = load(SERVO, required=True)
        if text is None:
            return
        scope = Scope(text, external=aliases)
        ds = parsed["DS"]["scalars"]
        us = parsed["US"]["scalars"]
        for label, members in (
            ("TAIL_GPIO", ["kTail1", "kTail2", "kTail3", "kTail4"]),
            ("SEP_GPIO", ["kSepLeft", "kSepRight"]),
        ):
            try:
                if label not in scope.decls:
                    raise ValueError(f"{label} not found")
                if not scope.decls[label][1]:
                    raise ValueError(f"{label} must be an array")
                compare(SERVO, label, scope.value(label), [ds[m] for m in members], "Ds")
            except ValueError as e:
                errors.append(f"[Component:ServoPwmPins.hpp] {e}")
        if "CHUTE_GPIO" in scope.decls:
            compare(SERVO, "CHUTE_GPIO", scope.integer("CHUTE_GPIO"), us["kUsChute"], "Us::kUsChute")
        if re.search(r"\bGIMBAL_GPIO\b", text):
            warnings.append(
                "[Component:ServoPwmPins.hpp] Still contains obsolete GIMBAL_GPIO "
                "(upper gimbal cancelled in PINMAP)"
            )

    def camera():
        text = load(CAM, required=True)
        defaults = {}
        if text is not None:
            for pname in ("I2C_PIN_SDA", "I2C_PIN_SCL"):
                try:
                    val = fpp_value(text, "param", pname)
                    if val is None:
                        raise ValueError(f"{pname} not found")
                    defaults[pname] = val
                    prefix = f"[Component:Esp32Cam.fpp] {pname}"
                    if val == 0xFF:
                        errors.append(f"{prefix} is still 0xFF placeholder (pending PR #104)")
                    elif val not in valid:
                        errors.append(f"{prefix} uses nonexistent ESP32-S3 GPIO{val}")
                except ValueError as e:
                    errors.append(f"[Component:Esp32Cam.fpp] {e}")
            if len(defaults) == 2 and defaults["I2C_PIN_SDA"] == defaults["I2C_PIN_SCL"] \
                    and defaults["I2C_PIN_SDA"] != 0xFF:
                errors.append("[Component:Esp32Cam.fpp] I2C_PIN_SDA and I2C_PIN_SCL use the same GPIO")

        link = load(CAMLINK)
        if link is None:
            return
        scope = Scope(link, external=aliases)

        def member(name):
            matches = re.findall(rf"\b(?:{INT_TYPES})\s+{name}\s*=\s*([^;]+);", link)
            if len(matches) > 1:
                raise ValueError(f"duplicate declaration: {name}")
            return scope.integer(matches[0]) if matches else None

        # Camera-side pins belong to a separate XIAO board. Only the flight-controller
        # side is compared numerically with the platform I2C pins.
        for name, key, camera_name, fc_name, pname in (
            ("pinSda", "kI2cSda", "kXiaoPinSda", "kFcPinSda", "I2C_PIN_SDA"),
            ("pinScl", "kI2cScl", "kXiaoPinScl", "kFcPinScl", "I2C_PIN_SCL"),
        ):
            if fc_name in scope.decls:
                for stage, ns in (("DS", "Ds"), ("US", "Us")):
                    compare(CAMLINK, fc_name, scope.integer(fc_name),
                            parsed[stage]["scalars"][key], f"{ns}::{key}")
            val = member(name)
            if val is None:
                errors.append(f"[Component:ICamLink.hpp] {name} not found")
            elif val == 0xFF:
                errors.append(f"[Component:ICamLink.hpp] {name} is still 0xFF placeholder (pending PR #104)")
            elif val not in valid:
                errors.append(f"[Component:ICamLink.hpp] {name} uses nonexistent ESP32-S3 GPIO{val}")
            elif pname in defaults and defaults[pname] != 0xFF and val != defaults[pname]:
                errors.append(
                    f"[Component:ICamLink.hpp] {name}={val} != Esp32Cam.fpp {pname}={defaults[pname]}"
                )
            if camera_name in scope.decls:
                xiao = scope.integer(camera_name)
                if val is not None and xiao != val:
                    errors.append(f"[Component:ICamLink.hpp] {camera_name}={xiao} != {name}={val}")

    def sd():
        text = load(SD)
        if text is None:
            return
        mapping = []
        for stage, prefix in (("DS", "SdDs"), ("US", "SdUs")):
            for suffix, key in (("Mosi", "kSdMosi"), ("Sck", "kSdSck"),
                                ("Miso", "kSdMiso"), ("Cs", "kSdCs")):
                mapping.append((prefix + suffix, stage, key))
        present = {sym for sym, _, _ in mapping if re.search(rf"\bconstant\s+{sym}\b", text)}
        # Current SdLogger has no pin constants. Once any are declared, require the
        # five baseline constants from the specification.
        if present:
            for sym in ("SdDsMosi", "SdDsSck", "SdDsMiso", "SdDsCs", "SdUsCs"):
                if sym not in present:
                    errors.append(f"[Component:SdLogger.fpp] {sym} not found")
        for sym, stage, key in mapping:
            if sym not in present:
                continue
            try:
                val = fpp_value(text, "constant", sym)
                if val is None:
                    raise ValueError(f"cannot parse {sym}")
                ns = "Ds" if stage == "DS" else "Us"
                compare(SD, sym, val, parsed[stage]["scalars"][key], f"{ns}::{key}")
            except ValueError as e:
                errors.append(f"[Component:SdLogger.fpp] {e}")

    def sd_recorder():
        # 紀錄組實際使用的常數名稱：SdSpiDsMosiGpio 等。
        text = load(SD)
        if text is None:
            return
        expected_header = {}
        entries = []
        for stage, prefix in (("DS", "SdSpiDs"), ("US", "SdSpiUs")):
            for suffix, key in (("Mosi", "kSdMosi"), ("Sck", "kSdSck"),
                                ("Miso", "kSdMiso"), ("Cs", "kSdCs")):
                entries.append((prefix + suffix + "Gpio", stage, key))
            expected_header[stage] = [prefix + suffix + "Gpio"
                                      for suffix in ("Mosi", "Sck", "Miso", "Cs")]
        present = [sym for sym, _, _ in entries
                   if re.search(rf"\bconstant\s+{sym}\b", text)]
        header_path = os.path.join(repo, SD_HEADER)
        if present or os.path.exists(header_path):
            for sym, stage, key in entries:
                if sym not in present:
                    errors.append(f"[Component:SdLogger.fpp] {sym} not found")
                    continue
                try:
                    val = fpp_value(text, "constant", sym)
                    if val is None:
                        raise ValueError(f"cannot parse {sym}")
                    ns = "Ds" if stage == "DS" else "Us"
                    compare(SD, sym, val, parsed[stage]["scalars"][key], f"{ns}::{key}")
                except ValueError as e:
                    errors.append(f"[Component:SdLogger.fpp] {e}")
        header = load(SD_HEADER)
        if header is not None:
            for stage, name in (("DS", "kDsMcuSdSpi"), ("US", "kUsMcuSdSpi")):
                m = re.search(rf"\bSdSpiPinSet\s+{name}\s*=\s*\{{([^{{}}]*)\}}\s*;", header)
                if not m:
                    errors.append(f"[Component:SdSpiPins.hpp] {name} not found or unsupported")
                    continue
                items = split_items(m.group(1))
                refs = re.findall(r"\bSdSpi(?:Ds|Us)(?:Mosi|Sck|Miso|Cs)Gpio\b",
                                  ",".join(items[1:]))
                valid_items = len(items) == 5 and items[0] == "SdSpiHostDefault"
                if valid_items:
                    for item, expected in zip(items[1:], expected_header[stage]):
                        compact = re.sub(r"\s+", "", item)
                        if compact not in (expected, f"static_cast<U8>({expected})"):
                            valid_items = False
                if not valid_items or refs != expected_header[stage]:
                    errors.append(
                        f"[Component:SdSpiPins.hpp] {name} does not reference the expected SdLogger.fpp constants"
                    )

    def environment():
        text = load(ENV)
        if text is None:
            return
        scope = Scope(text, external=aliases)
        for sym, stage, key, is_pin in (
            ("DS_I2C_PORT", "DS", "kI2cPort", False),
            ("DS_I2C_SDA", "DS", "kI2cSda", True),
            ("DS_I2C_SCL", "DS", "kI2cScl", True),
            ("US_I2C_PORT", "US", "kI2cPort", False),
            ("US_I2C_SDA", "US", "kI2cSda", True),
            ("US_I2C_SCL", "US", "kI2cScl", True),
            ("US_DHT22_GPIO", "US", "kDht22", True),
        ):
            try:
                if sym not in scope.decls:
                    raise ValueError(f"{sym} not found")
                ns = "Ds" if stage == "DS" else "Us"
                compare(ENV, sym, scope.integer(sym), parsed[stage]["scalars"].get(key),
                        f"{ns}::{key}", valid_check=is_pin)
            except ValueError as e:
                errors.append(f"[Component:EnvSensingPins.hpp] {e}")

    def gnss():
        text = load(GNSS)
        if text is None:
            return
        m = re.search(r"\bstruct\s+UartConfig\s*\{", text)
        if not m:
            raise ValueError("struct UartConfig not found")
        body = braces(text, m.end() - 1)[0]
        fields = []
        for declaration in body.split(";"):
            if declaration.strip():
                f = re.search(r"(\w+)\s*$", declaration.strip())
                if not f:
                    raise ValueError("unsupported UartConfig field")
                fields.append(f.group(1))
        scope = Scope(text, external=aliases)
        for sym, stage, ns in (("kDsMcuUart", "DS", "Ds"), ("kUsMcuUart", "US", "Us")):
            try:
                d = re.search(rf"\bUartConfig\s+{sym}\s*=\s*\{{([^}}]*)\}}\s*;", text)
                if not d:
                    raise ValueError(f"{sym} not found")
                values = split_items(d.group(1))
                if len(values) != len(fields):
                    raise ValueError(f"{sym} initializer does not match UartConfig fields")
                config = dict(zip(fields, values))
                for field, key, is_pin in (
                    ("uartNum", "kGnssUartPort", False),
                    ("txGpio", "kGnssUartTx", True),
                    ("rxGpio", "kGnssUartRx", True),
                ):
                    if field not in config:
                        raise ValueError(f"UartConfig field {field} not found")
                    compare(GNSS, f"{sym}.{field}", scope.integer(config[field]),
                            parsed[stage]["scalars"].get(key), f"{ns}::{key}", valid_check=is_pin)
            except ValueError as e:
                errors.append(f"[Component:GnssPins.hpp] {e}")

    for rel, fn in ((SERVO, servo), (CAM, camera), (SD, sd), (SD, sd_recorder), (ENV, environment), (GNSS, gnss)):
        try:
            fn()
        except (OSError, UnicodeError, ValueError) as e:
            errors.append(f"[Component:{os.path.basename(rel)}] {e}")

    # A newly added *Pins.hpp must not silently escape the cross-check.
    known = {SSOT, SERVO, ENV, GNSS, SD_HEADER}
    for top in ("Components", "Deployments"):
        for root, dirs, files in os.walk(os.path.join(repo, top)):
            dirs[:] = sorted(d for d in dirs if d not in ("test", "tests", "host_test"))
            for filename in sorted(files):
                if filename.endswith("Pins.hpp"):
                    rel = os.path.relpath(os.path.join(root, filename), repo).replace(os.sep, "/")
                    if rel not in known:
                        errors.append(f"[Component:{filename}] Unregistered pin header: {rel}")
    return errors, warnings


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser(description="01RocketPlan ESP32-S3 static pinmap verifier")
    ap.add_argument("--repo", default=os.path.dirname(os.path.dirname(here)),
                    help="Repository root (default: repository containing this script)")
    ap.add_argument("--constraints", default=os.path.join(here, "esp32s3_constraints.json"),
                    help="Hardware constraints JSON (default: next to this script)")
    ap.add_argument("--strict-components", action="store_true",
                    help="Treat component-header mismatches as errors instead of warnings")
    args = ap.parse_args()

    hpp_path = os.path.join(args.repo, SSOT)
    if not os.path.isfile(hpp_path):
        print(f"ERROR: Single source of truth not found: {hpp_path}")
        return 2
    try:
        parsed = parse_esp32s3_pins_hpp(hpp_path)
    except (OSError, UnicodeError, ValueError) as e:
        print(f"ERROR: Cannot parse single source of truth {SSOT}: {e}")
        return 2
    try:
        constraints = json.loads(read_text(args.constraints))
        tables = parse_pinmap_md(os.path.join(args.repo, PINMAP))
    except (OSError, UnicodeError, ValueError) as e:
        print(f"ERROR: Cannot read constraints or PINMAP: {e}")
        return 2

    try:
        core_errors, warnings = [], []
        for stage in ("DS", "US"):
            errs, warns = check_stage(stage, parsed[stage], constraints)
            core_errors.extend(errs)
            warnings.extend(warns)
        core_errors.extend(cross_check_pinmap_md(parsed, tables))
        comp_errors, comp_warnings = cross_check_component_headers(args.repo, parsed, constraints)
    except (KeyError, TypeError, ValueError, AttributeError) as e:
        print(f"ERROR: Invalid checker input: {e}")
        return 2

    print("=== ESP32-S3 Pinmap Verification ===")
    print(f"Platform SSoT: {SSOT}")
    for stage in ("DS", "US"):
        pins = parsed[stage]["arrays"]["kAssigned"]
        print(f"  {stage} assigned ({len(pins)}): {pins}")
    print(f"Core Platform + PINMAP.md errors: {len(core_errors)}")
    for e in core_errors:
        print(f"  [ERROR] {e}")
    component_warnings = []
    if args.strict_components:
        print(f"Component cross-check errors (--strict-components): {len(comp_errors)}")
        for e in comp_errors:
            print(f"  [COMP-ERROR] {e}")
    else:
        print(f"Component cross-check warnings (use --strict-components to fail): {len(comp_errors)}")
        component_warnings = comp_errors
    print(f"Advisories / Warnings: {len(component_warnings) + len(comp_warnings) + len(warnings)}")
    for w in component_warnings:
        print(f"  [WARN] [COMP] {w}")
    for w in comp_warnings + warnings:
        print(f"  [WARN]  {w}")

    if core_errors or (args.strict_components and comp_errors):
        print("RESULT: FAIL")
        return 1
    print("RESULT: PASS (core platform + PINMAP.md consistent)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
