"""The C++ checks over software/ros (the user's choices, plan.md step 4.2), run from software/ros in the ros
environment:

    python scripts/cpp_tools.py build           colcon build --symlink-install, then compdb; a package that fails has
                                                the end of its build log printed (Ninja writes a compiler's errors to
                                                its output, which colcon keeps in that log - CI showed none)
    python scripts/cpp_tools.py format          clang-format rewrites every C++ file to .clang-format (ROS 2's style)
    python scripts/cpp_tools.py check-format    the same, rewriting nothing: names each file it would change, exit 1
    python scripts/cpp_tools.py tidy            clang-tidy (.clang-tidy) on every C++ source, exit 1 on a finding
    python scripts/cpp_tools.py compdb          joins the packages' build/<package>/compile_commands.json into
                                                build/compile_commands.json, where clang-tidy and clangd look
    python scripts/cpp_tools.py test            the C++ packages' tests (gtest), by colcon test, on the build
    python scripts/cpp_tools.py sanitize        the C++ packages built again with the sanitizers (build-sanitize/,
                                                install-sanitize/), and their tests run there

`pixi run build` / `format` / `tidy` / `sanitize`; `pixi run check-all` runs check-format,
tidy, test and sanitize. The C++ files are git's under src/ - tracked, or new and not ignored - or, after `--`, the
ones given (the hooks' way). The sanitizers: AddressSanitizer and UndefinedBehaviorSanitizer on Linux; on macOS
UndefinedBehaviorSanitizer alone - conda-forge's LLVM 21 AddressSanitizer deadlocks as it starts there (its runtime
predates this macOS's dyld), so memory errors are Linux's to catch: the Fedora PC and CI.
"""

from __future__ import annotations

import json
import os
import re
import subprocess
import sys
from pathlib import Path

ROS = Path(__file__).resolve().parents[1]
CPP_PACKAGES = ("arm_hardware", "arm_mujoco", "mks_servo")   # the packages with C++ and tests of their own: a new one joins here
SOURCES = (".cpp", ".cc")
HEADERS = (".hpp", ".h")
DATABASE = ROS / "build" / "compile_commands.json"
SANITIZERS = "undefined" if sys.platform == "darwin" else "address,undefined"


def cpp_files(given: list[str]) -> list[Path]:
    if given:
        return [Path(f).resolve() for f in given if f.endswith(SOURCES + HEADERS)]
    listed = subprocess.run(["git", "ls-files", "--cached", "--others", "--exclude-standard", "-z", "--", "src"],
                            cwd=ROS, capture_output=True, text=True, check=True).stdout.split("\0")
    return sorted(ROS / f for f in listed if f.endswith(SOURCES + HEADERS) and (ROS / f).is_file())


def compdb() -> int:
    """build/compile_commands.json: every C++ package's entries, so one file covers the workspace."""
    entries = []
    for database in sorted((ROS / "build").glob("*/compile_commands.json")):
        entries += json.loads(database.read_text())
    DATABASE.write_text(json.dumps(entries, indent=1) + "\n")
    return 0


def build() -> int:
    """colcon build, its output as it comes; then the end of each failed package's log, or on success compdb."""
    process = subprocess.Popen(["colcon", "build", "--symlink-install"], cwd=ROS, stdout=subprocess.PIPE,
                               stderr=subprocess.STDOUT, text=True)
    assert process.stdout is not None
    failed = []
    for line in process.stdout:
        print(line, end="", flush=True)
        if match := re.match(r"Failed\s+<<<\s+(\S+)", line):
            failed.append(match.group(1))
    code = process.wait()
    for package in failed:
        log = ROS / "log" / "latest_build" / package / "stdout_stderr.log"
        if log.is_file():
            print(f"--- the end of {package}'s build log ({log.relative_to(ROS)}):", file=sys.stderr)
            print("\n".join(log.read_text(errors="replace").splitlines()[-80:]), file=sys.stderr, flush=True)
    return code or compdb()


def colcon(args: list[str], log: Path, overlay: str = "") -> int:
    """colcon with `args`, its output in `log`, shown only when it fails; with `overlay` (an install folder) sourced
    first, as a launch sources its build: the tests then see this workspace's packages as ROS will (each gtest also
    adds its own install to AMENT_PREFIX_PATH, so pluginlib finds its plugin however it is run)."""
    command = ["colcon", *args]
    if overlay:
        command = ["bash", "-c", f'. "{ROS / overlay}/setup.bash" && exec "$@"', "colcon", *command]
    with log.open("w") as out:
        code = subprocess.run(command, cwd=ROS, stdout=out, stderr=subprocess.STDOUT, check=False).returncode
    if code:
        print(log.read_text(), file=sys.stderr)
    return code


def test(sanitized: bool) -> int:
    where = ["--build-base", "build-sanitize", "--install-base", "install-sanitize"] if sanitized else []
    logs = ["--log-base", "log-sanitize"] if sanitized else []
    if sanitized:
        print(f"sanitizers: {SANITIZERS}" + (" (macOS: AddressSanitizer runs on Linux)" if "address" not in SANITIZERS
                                             else ""))
        built = colcon([*logs, "build", "--packages-up-to", *CPP_PACKAGES, *where, "--cmake-args",
                        f"-DARM_SANITIZE={SANITIZERS}", "-DCMAKE_BUILD_TYPE=Debug"], ROS / "log-sanitize.txt")
        if built:
            return 1
    return 1 if colcon([*logs, "test", "--packages-select", *CPP_PACKAGES, *where, "--return-code-on-test-failure",
                        "--event-handlers", "console_cohesion+"],
                       ROS / ("log-sanitize.txt" if sanitized else "log/colcon_test.txt"),
                       overlay="install-sanitize" if sanitized else "install") else 0


def main(argv: list[str]) -> int:
    commands = ("build", "format", "check-format", "tidy", "compdb", "test", "sanitize")
    if not argv or argv[0] not in commands:
        print(__doc__, file=sys.stderr)
        return 2
    command, given = argv[0], argv[2:] if argv[1:2] == ["--"] else argv[1:]
    if command == "compdb":
        return compdb()
    if command == "build":
        return build()
    if command in ("test", "sanitize"):
        return test(sanitized=command == "sanitize")
    files = cpp_files(given)
    if not files:
        return 0
    paths = [str(f) for f in files]
    if command == "format":
        return subprocess.run(["clang-format", "-i", *paths], check=False).returncode
    if command == "check-format":
        return 1 if subprocess.run(["clang-format", "--dry-run", "--Werror", *paths], check=False).returncode else 0
    sources = [p for p in paths if p.endswith(SOURCES)]   # a header is checked where a source includes it
    if not DATABASE.is_file():
        print(f"no {DATABASE.relative_to(ROS)}: `pixi run build` first", file=sys.stderr)
        return 1
    # On Linux gcc compiles, and clang-tidy reads gcc's commands: told the environment's headers (GoogleTest's among
    # them) and to pass over the flags only gcc knows
    prefix = os.environ.get("CONDA_PREFIX", "")
    extra = [f"--extra-arg=-isystem{prefix}/include"] if prefix else []
    extra += ["--extra-arg=-Wno-unknown-warning-option", "--extra-arg=-Wno-unused-command-line-argument"]
    return 1 if subprocess.run(["clang-tidy", "-p", str(DATABASE.parent), "--quiet", *extra, *sources],
                               check=False).returncode else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
