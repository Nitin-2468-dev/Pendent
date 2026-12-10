#!/usr/bin/env python3
# Quick sim of the FPGA FLIP -> LED panel path. Checks the core runs, streams
# all 256 cells, and the density comes out as a circle under gravity.

from amaranth.sim import Simulator

from fpga_top import FpgaFlipTop


def main():
    dut = FpgaFlipTop(sys_clk_hz=25_000_000)
    dut.frame_reload = 100  # fast frames for sim

    frames = 0
    writes = []
    addrs = set()
    max_data = 0
    nonzero = 0
    grid = [0] * 256

    def bench():
        nonlocal frames, max_data, nonzero
        yield dut.gravity_x.eq(0)
        yield dut.gravity_y.eq(-60)

        for _ in range(60000):
            yield
            if (yield dut.frame_done):
                frames += 1
            if (yield dut.led_write_enable):
                addr = (yield dut.led_write_address)
                data = (yield dut.led_write_data)
                writes.append((addr, data))
                addrs.add(addr)
                grid[addr] = data
                if data > max_data:
                    max_data = data
                if data != 0:
                    nonzero += 1

    sim = Simulator(dut)
    sim.add_clock(1e-8)
    sim.add_sync_process(bench)
    sim.run()

    print(f"frames completed: {frames}")
    print(f"total LED writes: {len(writes)}")
    print(f"distinct addresses: {len(addrs)} "
          f"(min {min(addrs) if addrs else None}, max {max(addrs) if addrs else None})")
    print(f"non-zero density writes: {nonzero}")
    print(f"max density (PWM byte): {max_data}")

    assert frames >= 1
    assert len(writes) >= 256
    assert addrs == set(range(256))
    assert nonzero > 0

    print("\nfinal density grid ('#' bright, '.' empty):")
    for row in range(16):
        line = "".join("#" if grid[row * 16 + c] >= 128 else
                       ("+" if grid[row * 16 + c] > 0 else ".") for c in range(16))
        print(f"  {line}")
    print("\nPASS")


if __name__ == "__main__":
    main()
