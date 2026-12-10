#!/usr/bin/env python3
# Export the FPGA top to Verilog (flip_core.v).
#
# verilog.convert is broken here (its bundled yosys chokes on the piped RTLIL
# line endings under Windows), so we dump RTLIL and run the OSS CAD yosys on it.

import argparse
import os
import shutil
import subprocess
import tempfile
from pathlib import Path

from amaranth import ClockDomain, Elaboratable, Module, Signal, signed
from amaranth.back import rtlil

from fpga_top import FpgaFlipTop

OSS_CAD_SUITE = Path("C:/oss-cad-suite")


def find_yosys():
    yosys = shutil.which("yosys")
    if yosys:
        return yosys
    candidate = OSS_CAD_SUITE / "bin" / "yosys.exe"
    if candidate.exists():
        return str(candidate)
    raise RuntimeError("yosys not found")


def yosys_env():
    env = os.environ.copy()
    env["PATH"] = f"{OSS_CAD_SUITE / 'bin'}{os.pathsep}{OSS_CAD_SUITE / 'lib'}{os.pathsep}{env['PATH']}"
    return env


def export(build_dir: Path):
    build_dir = Path(build_dir)
    build_dir.mkdir(parents=True, exist_ok=True)

    class ExportTop(Elaboratable):
        def __init__(self):
            self.sync = ClockDomain("sync")
            self.gravity_x = Signal(signed(8), name="gravity_x")
            self.gravity_y = Signal(signed(8), name="gravity_y")
            self.led_write_enable = Signal(name="led_write_enable")
            self.led_write_address = Signal(8, name="led_write_address")
            self.led_write_data = Signal(8, name="led_write_data")
            self.busy = Signal(name="busy")
            self.frame_done = Signal(name="frame_done")
            # 25 MHz = the IcePi pixel clock the core actually runs on
            self.core = FpgaFlipTop(sys_clk_hz=25_000_000)

        def elaborate(self, platform):
            m = Module()
            m.domains.sync = self.sync
            m.submodules.core = self.core
            m.d.comb += [
                self.core.gravity_x.eq(self.gravity_x),
                self.core.gravity_y.eq(self.gravity_y),
                self.led_write_enable.eq(self.core.led_write_enable),
                self.led_write_address.eq(self.core.led_write_address),
                self.led_write_data.eq(self.core.led_write_data),
                self.busy.eq(self.core.busy),
                self.frame_done.eq(self.core.frame_done),
            ]
            return m

    top = ExportTop()
    ports = [
        top.sync.clk,
        top.sync.rst,
        top.gravity_x,
        top.gravity_y,
        top.led_write_enable,
        top.led_write_address,
        top.led_write_data,
        top.busy,
        top.frame_done,
    ]

    il = rtlil.convert(top, name="flip_fpga_core", ports=ports)

    with tempfile.TemporaryDirectory() as tmp:
        il_path = Path(tmp) / "flip_core.il"
        v_path = Path(tmp) / "flip_core.v"
        il_path.write_text(il)
        cmd = [find_yosys(), "-q", "-p", f"read_rtlil {il_path}; write_verilog {v_path}"]
        result = subprocess.run(cmd, env=yosys_env(), capture_output=True, text=True)
        if result.returncode != 0:
            raise RuntimeError(f"yosys failed:\n{result.stderr}")

        out_path = build_dir / "flip_core.v"
        out_path.write_text(v_path.read_text())
        print(f"Exported {out_path.resolve()} ({out_path.stat().st_size:,} bytes)")
        return out_path


def main():
    parser = argparse.ArgumentParser(description="Export PENDENT FPGA top to Verilog")
    parser.add_argument("--build-dir", type=Path, default=Path("../../pendent_fpga_led_panel/hdl"))
    args = parser.parse_args()
    export(args.build_dir)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
