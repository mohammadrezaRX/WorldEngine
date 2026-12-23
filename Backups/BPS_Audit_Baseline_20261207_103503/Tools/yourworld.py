#!/usr/bin/env python3
"""Small command-line helper for configuring, building, and running Your World."""

from __future__ import annotations

import argparse
import os
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BUILD_DIR = ROOT / "Build"
GENERATOR = "Visual Studio 18 2026"
TARGET = "YourWorldSandbox"


def run_command(command: list[str]) -> int:
    print("\n[YourWorld]", subprocess.list2cmdline(command), flush=True)
    try:
        completed = subprocess.run(command, cwd=ROOT, check=False)
    except FileNotFoundError as exc:
        print(f"[YourWorld] Required program was not found: {exc.filename}", file=sys.stderr)
        return 127
    return completed.returncode


def require_cmake() -> bool:
    if shutil.which("cmake") is None:
        print("CMake was not found in PATH. Add your CMake bin directory to PATH.", file=sys.stderr)
        return False
    return True


def configure() -> int:
    if not require_cmake():
        return 127
    command = [
        "cmake", "-S", str(ROOT), "-B", str(BUILD_DIR),
        "-G", GENERATOR, "-A", "x64",
    ]
    return run_command(command)


def build(config: str) -> int:
    if not require_cmake():
        return 127

    cache = BUILD_DIR / "CMakeCache.txt"
    if not cache.exists():
        result = configure()
        if result != 0:
            return result

    return run_command([
        "cmake", "--build", str(BUILD_DIR),
        "--config", config,
        "--target", TARGET,
        "--parallel",
    ])


def executable_path(config: str) -> Path:
    return BUILD_DIR / "bin" / config / f"{TARGET}.exe"


def run_game(config: str, debug: bool = False) -> int:
    exe = executable_path(config)
    if not exe.exists():
        print(f"[YourWorld] {config} executable not found; building first.")
        result = build(config)
        if result != 0:
            return result

    if not exe.exists():
        print(f"[YourWorld] Expected executable was not created: {exe}", file=sys.stderr)
        return 2

    print("[YourWorld] Starting", exe)
    if debug:
        print("[YourWorld] Debug configuration selected. Use a native debugger for breakpoints.")
    try:
        return subprocess.run([str(exe)], cwd=ROOT, check=False).returncode
    except OSError as exc:
        print(f"[YourWorld] Could not launch the game: {exc}", file=sys.stderr)
        return 1


def doctor() -> int:
    print("===== YOUR WORLD ENVIRONMENT =====")
    print("Project:", ROOT)
    print("Python:", sys.version.split()[0])

    cmake = shutil.which("cmake")
    print("CMake:", cmake or "NOT FOUND")
    if cmake:
        run_command(["cmake", "--version"])

    git = shutil.which("git")
    print("Git:", git or "NOT FOUND")
    if git:
        run_command(["git", "--version"])

    vswhere = Path(os.environ.get("ProgramFiles(x86)", r"C:\Program Files (x86)")) / "Microsoft Visual Studio" / "Installer" / "vswhere.exe"
    if vswhere.exists():
        try:
            found = subprocess.run(
                [str(vswhere), "-all", "-products", "*", "-requires",
                 "Microsoft.VisualStudio.Component.VC.Tools.x86.x64", "-property", "installationPath"],
                cwd=ROOT, capture_output=True, text=True, check=False,
            )
            paths = [line.strip() for line in found.stdout.splitlines() if line.strip()]
            print("MSVC installations:")
            for path_text in paths:
                tool_root = Path(path_text) / "VC" / "Tools" / "MSVC"
                cl_files = list(tool_root.glob("*/bin/Hostx64/x64/cl.exe")) if tool_root.exists() else []
                for compiler in cl_files:
                    print(" ", compiler)
            if not paths:
                print("  No MSVC installation was reported by vswhere.")
        except OSError as exc:
            print("Could not query vswhere:", exc)
    else:
        print("vswhere: not found at the standard installer path")

    print("Generator:", GENERATOR)
    print("SDL3:", "Fetched automatically by CMake at first configure")
    return 0


def clean() -> int:
    if not BUILD_DIR.exists():
        print("[YourWorld] Build directory does not exist; nothing to clean.")
        return 0
    if BUILD_DIR.resolve().parent != ROOT.resolve():
        print("Refusing to delete a build directory outside the project root.", file=sys.stderr)
        return 2
    shutil.rmtree(BUILD_DIR)
    print("[YourWorld] Removed:", BUILD_DIR)
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(
        prog="yourworld",
        description="Build and run the Your World Engine starter project.",
    )
    subparsers = parser.add_subparsers(dest="command", required=True)

    subparsers.add_parser("doctor", help="Show detected development tools")
    subparsers.add_parser("configure", help="Configure the Visual Studio 2026 project")

    build_parser = subparsers.add_parser("build", help="Build the engine and sandbox")
    build_parser.add_argument("--config", choices=("Debug", "Release"), default="Debug")

    run_parser = subparsers.add_parser("run", help="Build if needed and launch the sandbox")
    run_parser.add_argument("--config", choices=("Debug", "Release"), default="Debug")

    debug_parser = subparsers.add_parser("debug", help="Build and run the Debug configuration")
    debug_parser.add_argument("--config", choices=("Debug",), default="Debug")

    test_parser = subparsers.add_parser("test", help="Run CTest for the selected configuration")
    test_parser.add_argument("--config", choices=("Debug", "Release"), default="Debug")

    subparsers.add_parser("clean", help="Delete only the project's Build directory")

    args = parser.parse_args()

    if args.command == "doctor":
        return doctor()
    if args.command == "configure":
        return configure()
    if args.command == "build":
        return build(args.config)
    if args.command == "run":
        return run_game(args.config)
    if args.command == "debug":
        return run_game(args.config, debug=True)
    if args.command == "test":
        if not require_cmake():
            return 127
        if not (BUILD_DIR / "CTestTestfile.cmake").exists():
            result = configure()
            if result != 0:
                return result
        return run_command(["ctest", "--test-dir", str(BUILD_DIR), "-C", args.config, "--output-on-failure"])
    if args.command == "clean":
        return clean()

    parser.error("Unknown command")
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
