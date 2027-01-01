#!/usr/bin/env python3
"""Portable pure-C11 host unit test runner for Mcu_Bsp_Toolkit (STM32 + TI MSPM0G3507)."""
from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
HOST_C_DIR = ROOT / "tests" / "host_c"
_SUITE_RE = re.compile(r"^SUITE\s+\S+:\s+(\d+)/(\d+)\s+passed", re.MULTILINE)


@dataclass(frozen=True)
class SuiteSpec:
    name: str
    platform: str
    sources: tuple[str, ...]
    includes: tuple[str, ...]
    defines: tuple[str, ...] = ()
    extra_flags: tuple[str, ...] = ()


SUITES: tuple[SuiteSpec, ...] = (
    SuiteSpec(
        name="stm32_alg",
        platform="stm32",
        sources=(
            "tests/host_c/test_alg_suite.c",
            "stm32/ALG/alg_pid.c",
            "stm32/ALG/alg_kalman.c",
            "stm32/ALG/alg_competition.c",
        ),
        includes=("tests/host_c", "stm32/ALG"),
    ),
    SuiteSpec(
        name="stm32_actuators",
        platform="stm32",
        sources=(
            "tests/host_c/test_bsp_actuators.c",
            "stm32/舵机/bsp_servo.c",
            "stm32/步进电机/bsp_stepper.c",
            "stm32/霍尔电机/bsp_encoder_motor.c",
        ),
        includes=("tests/host_c", "stm32/舵机", "stm32/步进电机", "stm32/霍尔电机"),
    ),
    SuiteSpec(
        name="stm32_spi_w25qxx",
        platform="stm32",
        sources=(
            "tests/host_c/test_bsp_spi_w25qxx.c",
            "stm32/SPI总线/bsp_spi.c",
            "stm32/W25QXX/bsp_w25qxx.c",
        ),
        includes=("tests/host_c", "stm32/SPI总线", "stm32/W25QXX"),
    ),
    SuiteSpec(
        name="stm32_i2c_mpu6050",
        platform="stm32",
        sources=(
            "tests/host_c/test_bsp_i2c_mpu6050.c",
            "stm32/总线sw_i2c/bsp_sw_i2c.c",
            "stm32/mpu6050/bsp_mpu6050.c",
        ),
        includes=("tests/host_c", "stm32/总线sw_i2c", "stm32/mpu6050"),
    ),
    SuiteSpec(
        name="mspm0_alg",
        platform="mspm0g3507",
        sources=(
            "tests/host_c/test_alg_suite.c",
            "mspm0g3507/ALG/alg_pid.c",
            "mspm0g3507/ALG/alg_kalman.c",
            "mspm0g3507/ALG/alg_competition.c",
        ),
        includes=("tests/host_c", "mspm0g3507/ALG"),
    ),
    SuiteSpec(
        name="mspm0_key_led_uart",
        platform="mspm0g3507",
        sources=(
            "tests/host_c/test_bsp_key_led_uart.c",
            "mspm0g3507/按键/bsp_key.c",
            "mspm0g3507/LED/bsp_led.c",
            "mspm0g3507/串口/bsp_uart.c",
        ),
        includes=("tests/host_c", "mspm0g3507/按键", "mspm0g3507/LED", "mspm0g3507/串口"),
    ),
    SuiteSpec(
        name="mspm0_actuators",
        platform="mspm0g3507",
        sources=(
            "tests/host_c/test_bsp_actuators.c",
            "mspm0g3507/舵机/bsp_servo.c",
            "mspm0g3507/步进电机/bsp_stepper.c",
            "mspm0g3507/霍尔电机/bsp_encoder_motor.c",
        ),
        includes=("tests/host_c", "mspm0g3507/舵机", "mspm0g3507/步进电机", "mspm0g3507/霍尔电机"),
        defines=("TARGET_MSPM0",),
    ),
    SuiteSpec(
        name="mspm0_spi_w25qxx",
        platform="mspm0g3507",
        sources=(
            "tests/host_c/test_bsp_spi_w25qxx.c",
            "mspm0g3507/SPI总线/bsp_spi.c",
            "mspm0g3507/W25QXX/bsp_w25qxx.c",
        ),
        includes=("tests/host_c", "mspm0g3507/SPI总线", "mspm0g3507/W25QXX"),
    ),
    SuiteSpec(
        name="mspm0_i2c_mpu6050",
        platform="mspm0g3507",
        sources=(
            "tests/host_c/test_bsp_i2c_mpu6050.c",
            "mspm0g3507/总线sw_i2c/bsp_sw_i2c.c",
            "mspm0g3507/mpu6050/bsp_mpu6050.c",
        ),
        includes=("tests/host_c", "mspm0g3507/总线sw_i2c", "mspm0g3507/mpu6050"),
    ),
    SuiteSpec(
        name="common_foc_math",
        platform="common",
        sources=(
            "tests/host_c/test_bsp_foc_math.c",
            "common/bsp_foc_math.c",
        ),
        includes=("tests/host_c", "common"),
        extra_flags=("-Werror", "-Wpedantic"),
    ),
    SuiteSpec(
        name="common_pid_ctrl",
        platform="common",
        sources=(
            "tests/host_c/test_bsp_pid_ctrl.c",
            "common/bsp_pid_ctrl.c",
        ),
        includes=("tests/host_c", "common"),
        extra_flags=("-Werror", "-Wpedantic"),
    ),
    SuiteSpec(
        name="common_cobs_tlv",
        platform="common",
        sources=(
            "tests/host_c/test_bsp_cobs_tlv.c",
            "common/bsp_cobs_tlv.c",
        ),
        includes=("tests/host_c", "common"),
        extra_flags=("-Werror", "-Wpedantic"),
    ),
)


def detect_c_compiler(explicit: str | None = None) -> str:
    if explicit:
        found = shutil.which(explicit)
        if found:
            return found
        if Path(explicit).is_file():
            return str(Path(explicit).resolve())
        raise FileNotFoundError(f"Requested C compiler not found: {explicit}")
    for candidate in ("gcc", "clang", "cc"):
        found = shutil.which(candidate)
        if found:
            return found
    raise FileNotFoundError("No C11 host compiler found in PATH (tried gcc, clang, cc)")


def run_all_host_tests(
    *,
    compiler: str | None = None,
    name_filter: str | None = None,
    verbose: bool = False,
) -> dict[str, Any]:
    cc = detect_c_compiler(compiler)
    selected = [s for s in SUITES if not name_filter or name_filter.lower() in s.name.lower()]
    if not selected:
        raise ValueError(f"No host test suites matched filter '{name_filter}'")

    results: list[dict[str, Any]] = []
    total_cases = 0
    passed_cases = 0
    failed_suites = 0
    exe_suffix = ".exe" if os.name == "nt" else ""

    with tempfile.TemporaryDirectory(prefix="mcu_bsp_host_c_") as tmp_str:
        tmp_dir = Path(tmp_str)
        for suite in selected:
            out_bin = tmp_dir / f"test_{suite.name}{exe_suffix}"
            cmd = [cc, "-std=c11", "-Wall", "-Wextra", *suite.extra_flags, "-O2"]
            for d in suite.defines:
                cmd.append(f"-D{d}")
            for inc in suite.includes:
                cmd.append(f"-I{ROOT / inc}")
            for src in suite.sources:
                cmd.append(str(ROOT / src))
            cmd.extend(["-o", str(out_bin), "-lm"])

            comp = subprocess.run(cmd, capture_output=True, text=True)
            if comp.returncode != 0:
                failed_suites += 1
                results.append({
                    "suite": suite.name,
                    "platform": suite.platform,
                    "compiled": False,
                    "passed": False,
                    "tests_passed": 0,
                    "tests_total": 0,
                    "stderr": comp.stderr.strip(),
                })
                continue

            run = subprocess.run([str(out_bin)], capture_output=True, text=True)
            m = _SUITE_RE.search(run.stdout)
            s_pass = int(m.group(1)) if m else 0
            s_tot = int(m.group(2)) if m else 0
            ok = run.returncode == 0 and s_tot > 0 and s_pass == s_tot
            if not ok:
                failed_suites += 1
            total_cases += s_tot
            passed_cases += s_pass

            entry: dict[str, Any] = {
                "suite": suite.name,
                "platform": suite.platform,
                "compiled": True,
                "passed": ok,
                "tests_passed": s_pass,
                "tests_total": s_tot,
            }
            if verbose or not ok:
                entry["stdout"] = run.stdout.strip()
                if run.stderr.strip():
                    entry["stderr"] = run.stderr.strip()
            results.append(entry)

    covered_modules = sorted({
        src for suite in selected for src in suite.sources if not src.startswith("tests/")
    })
    return {
        "passed": failed_suites == 0,
        "compiler": Path(cc).name,
        "suites_total": len(selected),
        "suites_passed": len(selected) - failed_suites,
        "tests_passed": passed_cases,
        "tests_total": total_cases,
        "covered_module_count": len(covered_modules),
        "covered_modules": covered_modules,
        "results": results,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Compile and run pure-C11 host unit tests for Mcu_Bsp_Toolkit")
    parser.add_argument("--compiler", help="Explicit C compiler executable (default: auto-detect gcc/clang/cc)")
    parser.add_argument("--filter", help="Run only suites whose name contains this substring")
    parser.add_argument("--json", action="store_true", help="Emit JSON report")
    parser.add_argument("-v", "--verbose", action="store_true", help="Print per-test output")
    args = parser.parse_args(argv)

    try:
        report = run_all_host_tests(
            compiler=args.compiler,
            name_filter=args.filter,
            verbose=args.verbose,
        )
    except Exception as exc:
        if args.json:
            print(json.dumps({"passed": False, "error": str(exc)}, indent=2))
        else:
            print(f"[ERROR] {exc}", file=sys.stderr)
        return 1

    if args.json:
        print(json.dumps(report, ensure_ascii=False, indent=2))
    else:
        print(
            f"[host-c] Compiler: {report['compiler']} | "
            f"Suites: {report['suites_passed']}/{report['suites_total']} | "
            f"Tests: {report['tests_passed']}/{report['tests_total']} | "
            f"Modules covered: {report['covered_module_count']}"
        )
        for r in report["results"]:
            status = "PASS" if r["passed"] else "FAIL"
            print(f"  [{status}] {r['suite']} ({r['platform']}): {r['tests_passed']}/{r['tests_total']}")
            if args.verbose and r.get("stdout"):
                for ln in r["stdout"].splitlines():
                    print(f"    {ln}")
            if not r["passed"] and r.get("stderr"):
                for ln in r["stderr"].splitlines():
                    print(f"    ERR: {ln}", file=sys.stderr)
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
