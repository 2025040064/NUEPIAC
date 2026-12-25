"""Run the existing CMake presets in-place, even with a non-ASCII Windows path."""
import argparse
from pathlib import Path
import os
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parent
LOGS = ROOT / "build" / "logs"


def run(cwd, log, *cmd):
    print(">", *cmd, flush=True)
    result = subprocess.run(cmd, cwd=cwd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    log.write(("> " + " ".join(cmd) + "\n").encode())
    log.write(result.stdout)
    log.flush()
    report = result.stdout.decode("utf-8", "replace")
    if result.returncode:
        print(report[-3500:], file=sys.stderr)
        raise SystemExit(result.returncode)
    for line in report.splitlines():
        if any(key in line for key in ("FLASH:", "RAM:", "warning:", "Warning", "tests passed", "PASS ")):
            print(line)


def main():
    cli = argparse.ArgumentParser()
    cli.add_argument("--config", choices=["Debug", "Release", "Both"], default="Both")
    cli.add_argument("--test", action="store_true", help="also build and run native tests")
    args = cli.parse_args()
    LOGS.mkdir(parents=True, exist_ok=True)
    for mode in (["Debug", "Release"] if args.config == "Both" else [args.config]):
        with (LOGS / (mode + ".log")).open("wb") as log:
            # Keep CLion's preset cache and Ninja log independent from CLI builds.
            output = Path("build") / "cli" / mode
            run(ROOT, log, "cmake", "--fresh", "--preset", mode, "-B", str(output))
            run(ROOT, log, "cmake", "--build", str(output), "--parallel", "6")
            for ext in ("elf", "hex", "bin", "map"):
                if not (ROOT / output / ("NUEPIACi." + ext)).stat().st_size:
                    raise RuntimeError("Missing output " + ext)
    if args.test:
        compiler = shutil.which("gcc")
        if not compiler and os.name == "nt":
            candidates = sorted(Path("D:/tools").glob("CLion*/bin/mingw/bin"), reverse=True)
            for mingw in candidates:
                if (mingw / "gcc.exe").is_file():
                    os.environ["PATH"] = str(mingw) + os.pathsep + os.environ["PATH"]
                    compiler = shutil.which("gcc")
                    break
        if not compiler:
            raise SystemExit("Put a native GCC in PATH to run tests")
        with (LOGS / "native.log").open("wb") as log:
            run(ROOT, log, "cmake", "--fresh", "-S", ".", "-DRESCUE_HOST_TESTS=ON", "-B", "build/native",
                "-G", "Ninja", "-DCMAKE_C_COMPILER=" + Path(compiler).as_posix())
            run(ROOT, log, "cmake", "--build", "build/native")
            run(ROOT, log, "ctest", "--test-dir", "build/native", "-V")


if __name__ == "__main__":
    main()
