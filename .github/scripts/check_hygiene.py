#!/usr/bin/env python3
"""C source/header hygiene, UTF-8, leak check, header guard, and gcc syntax audit."""
from __future__ import annotations

import re
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]

TEXT_EXTS = {
    ".c", ".h", ".s", ".md", ".txt", ".yml", ".yaml", ".json",
    ".py", ".sh", ".ps1", ".html", ".xsd", ".gitattributes",
}

PURE_C_SOURCES = [
    "stm32/ALG/alg_competition.c",
    "stm32/ALG/alg_kalman.c",
    "stm32/ALG/alg_pid.c",
    "stm32/SPI总线/bsp_spi.c",
    "stm32/W25QXX/bsp_w25qxx.c",
    "stm32/总线sw_i2c/bsp_sw_i2c.c",
    "stm32/步进电机/bsp_stepper.c",
    "stm32/舵机/bsp_servo.c",
    "stm32/霍尔电机/bsp_encoder_motor.c",
    "stm32/mpu6050/bsp_mpu6050.c",
    "mspm0g3507/ALG/alg_competition.c",
    "mspm0g3507/ALG/alg_kalman.c",
    "mspm0g3507/ALG/alg_pid.c",
    "mspm0g3507/LED/bsp_led.c",
    "mspm0g3507/按键/bsp_key.c",
    "mspm0g3507/串口/bsp_uart.c",
    "mspm0g3507/SPI总线/bsp_spi.c",
    "mspm0g3507/W25QXX/bsp_w25qxx.c",
    "mspm0g3507/总线sw_i2c/bsp_sw_i2c.c",
    "mspm0g3507/步进电机/bsp_stepper.c",
    "mspm0g3507/舵机/bsp_servo.c",
    "mspm0g3507/霍尔电机/bsp_encoder_motor.c",
    "mspm0g3507/mpu6050/bsp_mpu6050.c",
    "common/bsp_foc_math.c",
    "common/bsp_pid_ctrl.c",
    "common/bsp_cobs_tlv.c",
]

STRICT_C11_SOURCES = {
    "common/bsp_foc_math.c",
    "common/bsp_pid_ctrl.c",
    "common/bsp_cobs_tlv.c",
}


def _forbidden_patterns() -> list[tuple[str, re.Pattern[str]]]:
    # Build patterns dynamically so this audit script never matches itself.
    return [
        ("company_cn", re.compile("\u9ad8" + "\u660c")),
        ("company_en", re.compile("gao" + "chang", re.IGNORECASE)),
        ("gc_prefix", re.compile("Gc_" + "Iot")),
        ("gc_lifts", re.compile("GcCar" + "Lifts")),
        ("user_win", re.compile("junc" + "heng.liu", re.IGNORECASE)),
        ("user_id", re.compile("30" + "817")),
        ("win_users", re.compile(re.escape("C:\\" + "Users\\"), re.IGNORECASE)),
        ("win_proj", re.compile(re.escape("D:\\" + "\u9879\u76ee\\"))),
        ("mcu_local", re.compile(re.escape("E:\\" + "MCU\\"), re.IGNORECASE)),
        ("private_key", re.compile("BEGIN " + "RSA PRIVATE KEY")),
        ("openssh_key", re.compile("BEGIN " + "OPENSSH PRIVATE KEY")),
        ("github_pat", re.compile("ghp_" + "[A-Za-z0-9]{20,}")),
    ]


def check_utf8_and_leaks() -> list[str]:
    errors: list[str] = []
    patterns = _forbidden_patterns()
    checked = 0

    for path in sorted(ROOT.rglob("*")):
        if path.is_dir():
            continue
        rel = path.relative_to(ROOT)
        if any(part in {".git", "__pycache__", ".pytest_cache"} for part in rel.parts):
            continue
        if path.suffix.lower() not in TEXT_EXTS and path.name not in {"LICENSE", ".gitattributes"}:
            continue

        checked += 1
        raw = path.read_bytes()
        if raw.startswith(b"\xef\xbb\xbf") and path.suffix.lower() != ".xsd":
            errors.append(f"BOM found: {rel}")
        try:
            text = raw.decode("utf-8")
        except UnicodeDecodeError as exc:
            errors.append(f"Invalid UTF-8: {rel} ({exc})")
            continue

        for line_no, line in enumerate(text.splitlines(), start=1):
            for label, rx in patterns:
                if rx.search(line):
                    errors.append(f"Sensitive pattern [{label}] in {rel}:{line_no}")

    print(f"[hygiene] UTF-8 & leak scan checked {checked} files.")
    return errors


def check_header_guards() -> list[str]:
    errors: list[str] = []
    headers = sorted(
        list((ROOT / "stm32").rglob("*.h"))
        + list((ROOT / "mspm0g3507").rglob("*.h"))
        + (list((ROOT / "common").rglob("*.h")) if (ROOT / "common").is_dir() else [])
        + (list((ROOT / "tests").rglob("*.h")) if (ROOT / "tests").is_dir() else [])
    )
    for hdr in headers:
        text = hdr.read_text(encoding="utf-8")
        has_pragma = bool(re.search(r"^\s*#\s*pragma\s+once\b", text, re.MULTILINE))
        has_ifndef = bool(
            re.search(r"^\s*#\s*ifndef\s+\w+", text, re.MULTILINE)
            and re.search(r"^\s*#\s*define\s+\w+", text, re.MULTILINE)
            and re.search(r"^\s*#\s*endif\b", text, re.MULTILINE)
        )
        if not (has_pragma or has_ifndef):
            errors.append(f"Missing header guard: {hdr.relative_to(ROOT)}")

    print(f"[hygiene] Header guard audit checked {len(headers)} header files.")
    return errors


def check_c_syntax() -> list[str]:
    gcc = shutil.which("gcc")
    if not gcc:
        return ["gcc not found in PATH for -fsyntax-only check"]

    errors: list[str] = []
    for rel_src in PURE_C_SOURCES:
        src = ROOT / rel_src
        if not src.is_file():
            errors.append(f"Missing pure-C file: {rel_src}")
            continue
        incs = [f"-I{src.parent}"]
        if src.name == "bsp_w25qxx.c":
            incs.append(f"-I{src.parent.parent / 'SPI总线'}")
        elif src.name == "bsp_mpu6050.c":
            incs.append(f"-I{src.parent.parent / '总线sw_i2c'}")
        flags = (
            ["-std=c11", "-Wall", "-Wextra", "-Werror", "-Wpedantic"]
            if rel_src in STRICT_C11_SOURCES
            else ["-Wall"]
        )
        proc = subprocess.run(
            [gcc, "-fsyntax-only", *flags, *incs, str(src)],
            capture_output=True,
            text=True,
        )
        if proc.returncode != 0:
            errors.append(f"gcc failed on {rel_src}: {proc.stderr.strip()}")

    print(f"[hygiene] gcc -fsyntax-only checked {len(PURE_C_SOURCES)} pure-C modules.")
    return errors


def check_host_c_tests() -> list[str]:
    runner = ROOT / "scripts" / "run_host_tests.py"
    if not runner.is_file():
        return []
    proc = subprocess.run([sys.executable, str(runner)], capture_output=True, text=True)
    if proc.stdout.strip():
        print(proc.stdout.strip())
    if proc.returncode != 0:
        err_msg = proc.stderr.strip() or proc.stdout.strip() or f"exit code {proc.returncode}"
        return [f"Host C11 unit tests failed: {err_msg}"]
    return []


def main() -> int:
    errors = []
    errors.extend(check_utf8_and_leaks())
    errors.extend(check_header_guards())
    errors.extend(check_c_syntax())
    errors.extend(check_host_c_tests())

    if errors:
        print("HYGIENE CHECK FAILED:", file=sys.stderr)
        for err in errors:
            print(f"  - {err}", file=sys.stderr)
        return 1

    print("ALL C HYGIENE, SYNTAX & HOST C11 UNIT TEST CHECKS PASSED.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
