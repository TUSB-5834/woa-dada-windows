# SPDX-License-Identifier: GPL-3.0-or-later
"""Run production queue handlers against a small WDF ownership/cancellation model.

Usage: python src/dada-nfc/tests/km_queue_test.py [--cc gcc]
This host test complements, and does not replace, KMDF Driver Verifier.
"""

import argparse
from pathlib import Path
import re
import subprocess
import tempfile


def function(source, name):
    start = re.search(r"^static [^\n]+ " + name + r"\([^;]*?\) \{", source, re.M)
    if start is None:
        raise ValueError(f"Missing production function: {name}")
    # Driver function braces are balanced, including the comments/strings here.
    depth = 0
    for pos in range(source.index("{", start.start()), len(source)):
        depth += (source[pos] == "{") - (source[pos] == "}")
        if depth == 0:
            return source[start.start():pos + 1]
    raise ValueError(f"Unbalanced function: {name}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cc", default="gcc")
    args = parser.parse_args()
    tests = Path(__file__).resolve().parent
    driver = tests.parent
    source = (driver / "km_driver.c").read_text(encoding="utf-8")
    create = function(source, "CreateControlDevice")
    assert create.count("WdfIoQueueCreate(ctrl,") == 2, "Both queues must belong to ctrl"
    assert "WdfIoQueueCreate(device," not in source
    functions = ["MapCoreErr", "DnReadCanceledOnQueue", "TryDeliverRxFrames",
                 "PurgePendingReads", "DnControlIoctl", "StopPollThread",
                 "DestroyControlDevice", "DnKmStart", "DnKmStop"]
    with tempfile.TemporaryDirectory(prefix="dada-nfc-queue-") as temp:
        temp = Path(temp)
        (temp / "km_queue_handlers.h").write_text(
            "\n\n".join(function(source, name) for name in functions), encoding="utf-8")
        binary = temp / "km_queue_test.exe"
        subprocess.run([args.cc, "-std=c17", "-Wall", "-Wextra", "-Werror",
                        "-I", str(temp), str(tests / "km_queue_test.c"),
                        str(driver / "core.c"), str(driver / "compat.c"),
                        "-o", str(binary)], check=True)
        subprocess.run([str(binary)], check=True)


if __name__ == "__main__":
    main()
