"""Run the production A830 allocation callbacks against instrumented host stubs."""

import argparse
from pathlib import Path
import subprocess
import tempfile


def main():
    here = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cc", default="gcc", help="GCC-compatible host C compiler")
    parser.add_argument("--source", type=Path, default=here.parent / "wddm" / "memory.c")
    args = parser.parse_args()
    source = args.source.read_text(encoding="utf-8")
    start = source.index("NTSTATUS APIENTRY A830CreateAllocation(")
    end = source.index("NTSTATUS APIENTRY A830Escape(", start)
    with tempfile.TemporaryDirectory(prefix="a830-allocation-") as directory:
        temp = Path(directory)
        (temp / "allocation_callbacks.inc").write_text(source[start:end], encoding="utf-8")
        executable = temp / "create_allocation_test.exe"
        subprocess.run(
            [args.cc, "-std=c17", "-Wall", "-Wextra", "-Werror",
             "-Wno-unused-parameter", "-I", str(temp),
             str(here / "create_allocation_test.c"), "-o", str(executable)],
            check=True,
        )
        subprocess.run([str(executable)], check=True)


if __name__ == "__main__":
    main()
