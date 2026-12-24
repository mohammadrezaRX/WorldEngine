#!/usr/bin/env python3
"""Configure, build, test and optionally run the Your World application."""

from __future__ import annotations

import argparse
import json
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BUILD_DIR = ROOT / "Build"
TARGET = "YourWorldGame"


def run(command: list[str]) -> int:
    print("\n[YourWorld]", subprocess.list2cmdline(command), flush=True)
    try:
        return subprocess.run(command, cwd=ROOT, check=False).returncode
    except FileNotFoundError as exc:
        print(f"Required tool not found: {exc.filename}", file=sys.stderr)
        return 127


def require_cmake() -> bool:
    if shutil.which("cmake") is None:
        print("CMake 3.26+ is required and must be available in PATH.", file=sys.stderr)
        return False
    return True


def generator() -> str | None:
    try:
        result = subprocess.run(
            ["cmake", "-E", "capabilities"],
            cwd=ROOT, capture_output=True, text=True, check=True,
        )
        names = [entry["name"] for entry in json.loads(result.stdout)["generators"]]
    except (OSError, subprocess.CalledProcessError, ValueError, KeyError) as exc:
        print(f"Could not inspect CMake generators: {exc}", file=sys.stderr)
        return None
    for candidate in ("Visual Studio 18 2026", "Visual Studio 17 2022"):
        if candidate in names:
            return candidate
    print("Visual Studio 2022 or newer with the C++ workload is required.", file=sys.stderr)
    return None


def configure() -> int:
    if not require_cmake():
        return 127
    selected = generator()
    if not selected:
        return 2
    return run([
        "cmake", "-S", str(ROOT), "-B", str(BUILD_DIR),
        "-G", selected, "-A", "x64",
        "-DBUILD_TESTING=ON", "-DWORLDENGINE_BUILD_TESTS=ON",
    ])


def build(config: str) -> int:
    if not require_cmake():
        return 127
    if not (BUILD_DIR / "CMakeCache.txt").exists():
        result = configure()
        if result:
            return result
    return run([
        "cmake", "--build", str(BUILD_DIR), "--config", config,
        "--target", TARGET, "--parallel", "2",
    ])


def test(config: str) -> int:
    if not require_cmake():
        return 127
    if not (BUILD_DIR / "CTestTestfile.cmake").exists():
        result = configure()
        if result:
            return result
    return run([
        "ctest", "--test-dir", str(BUILD_DIR), "-C", config,
        "--output-on-failure",
    ])


def run_game(config: str) -> int:
    executable = BUILD_DIR / "bin" / config / f"{TARGET}.exe"
    if not executable.exists():
        result = build(config)
        if result:
            return result
    if not executable.exists():
        print(f"Executable was not produced: {executable}", file=sys.stderr)
        return 2
    try:
        return subprocess.run([str(executable)], cwd=ROOT, check=False).returncode
    except OSError as exc:
        print(f"Could not start Your World: {exc}", file=sys.stderr)
        return 1


def main() -> int:
    parser = argparse.ArgumentParser(prog="yourworld")
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("configure")
    for name in ("build", "test", "run"):
        item = sub.add_parser(name)
        item.add_argument("--config", choices=("Debug", "Release"), default="Release")
    args = parser.parse_args()
    if args.command == "configure":
        return configure()
    if args.command == "build":
        return build(args.config)
    if args.command == "test":
        return test(args.config)
    if args.command == "run":
        return run_game(args.config)
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
