"""Compile actual SC8585, fast-charge policy and driver shutdown paths with host stubs."""
import argparse
from pathlib import Path
import subprocess
import tempfile


def between(source, start, end):
    first = source.index(start)
    return source[first:source.index(end, first)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cc", default="gcc")
    args = parser.parse_args()
    here = Path(__file__).resolve().parent
    driver = (here.parent / "driver.c").read_text(encoding="utf-8")
    fragments = {
        "cp_stop_helpers.inc": between(driver, "static BOOLEAN sc8585_stop_cp(", "static VOID on_pmic_notify("),
        "cp_stop_ready.inc": between(driver, "    /* A remote link failure must never gate", "    if (ready) {"),
        "cp_policy_enabled.inc": between(driver, "    fcin.Enabled       =", "    fcin.UsbOnline"),
        "cp_stop_action.inc": between(driver, "    if (fcact.DisableCp) {", "    /* Phase 2: Safe JEITA"),
    }
    # Ensure the tested helpers remain wired to actual shutdown and restart paths.
    thread = between(driver, "static VOID DpWorkerThread(", "static void run_probe(")
    assert "sc8585_shutdown_cp(c);" in thread
    exit_path = between(driver, "static NTSTATUS EvtD0Exit(", "static NTSTATUS EvtDeviceAdd(")
    assert exit_path.index("sc8585_shutdown_cp(c);") < exit_path.index("unmap_io(&c->I2c5")
    assert "fcact.PrepareCpRatio != 0u && c->Sc8585Present && !c->CpStopPending" in driver
    assert "fcact.EnableCp && c->Sc8585Present && c->CpPrepared && !c->CpStopPending" in driver
    with tempfile.TemporaryDirectory(prefix="cp-shutdown-") as directory:
        temp = Path(directory)
        for name, source in fragments.items():
            (temp / name).write_text(source, encoding="utf-8")
        executable = temp / "cp_shutdown_test.exe"
        subprocess.run([args.cc, "-std=c17", "-Wall", "-Wextra", "-Werror",
                        "-I", str(temp), str(here / "cp_shutdown_test.c"),
                        str(here.parent / "fastchg.c"), "-o", str(executable)], check=True)
        subprocess.run([str(executable)], check=True)


if __name__ == "__main__":
    main()
