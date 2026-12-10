# test_psram.py - drive the asic.py PsramController against the ESP-PSRAM64H
# pin-level model. Catches init/protocol/timing bugs before silicon.

import sys
from pathlib import Path

from amaranth.sim import Simulator

from asic import PsramController

sys.path.insert(0, str(Path(__file__).parent / "asic_amaranth_port"))
from psram64h_burst_model import EspPsram64HBurstModel


async def wait_for(ctx, cond, cycles=20000, what="condition"):
    for _ in range(cycles):
        if cond(ctx):
            return
        await ctx.tick()
    raise AssertionError(f"timeout waiting for {what}")


def run_roundtrip():
    dut = PsramController(sys_clk_hz=25_000_000, qpi_clk_hz=12_500_000)
    model = EspPsram64HBurstModel(dut, strict=True)
    sim = Simulator(dut)
    sim.add_clock(1 / 25_000_000)
    sim.add_testbench(model.run, background=True)

    words = {0x000: 0xDEADBEEF, 0x001: 0x12345678, 0x1FF: 0xA5A5A5A5}

    async def host(ctx):
        await wait_for(ctx, lambda c: c.get(dut.init_done), what="init_done")

        assert ctx.get(dut.ready)
        assert model.spi_commands == [0x66, 0x99, 0x35], model.spi_commands
        assert model.qpi_mode

        # write
        for addr, val in words.items():
            ctx.set(dut.addr, addr)
            ctx.set(dut.wdata, val)
            ctx.set(dut.we, 1)
            ctx.set(dut.req, 1)
            await ctx.tick()
            ctx.set(dut.req, 0)
            await wait_for(ctx, lambda c: c.get(dut.done), what=f"write {addr:#x}")

        # read back
        for addr, val in words.items():
            ctx.set(dut.addr, addr)
            ctx.set(dut.we, 0)
            ctx.set(dut.req, 1)
            await ctx.tick()
            ctx.set(dut.req, 0)
            await wait_for(ctx, lambda c: c.get(dut.rvalid), what=f"read {addr:#x}")
            got = ctx.get(dut.rdata)
            await wait_for(ctx, lambda c: c.get(dut.done), what=f"read done {addr:#x}")
            assert got == val, f"addr {addr:#x}: got {got:#010x} want {val:#010x}"

    sim.add_testbench(host)
    sim.run()

    # the model's view of the memory must match, byte order MSB-first
    for addr, val in words.items():
        base = addr * 4
        got = 0
        for i in range(4):
            got = (got << 8) | model.memory.get(base + i, 0)
        assert got == val, f"model mem @ {addr:#x}: {got:#010x} != {val:#010x}"

    assert model.protocol_errors == [], model.protocol_errors
    # host does 3 writes then 3 reads
    assert model.qpi_commands == [0x02] * 3 + [0xEB] * 3, model.qpi_commands
    assert [t["address"] for t in model.transactions] == [a * 4 for a in words] * 2

    print("init  :", [hex(c) for c in model.spi_commands])
    print("qpi   :", [hex(c) for c in model.qpi_commands])
    print("txn   :", [(t["mode"], hex(t["address"])) for t in model.transactions])
    print("errors:", model.protocol_errors)
    print("PASS")


if __name__ == "__main__":
    run_roundtrip()
