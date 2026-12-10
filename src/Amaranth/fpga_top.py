# FPGA top for the PENDENT FLIP sim. The FLIP core (PsramStreamFlipCore) runs
# unchanged; only the stuff around it is swapped for the FPGA build:
#   - QPI PSRAM -> on-chip BRAM (same handshake)
#   - I2C HT16D33B -> framebuffer write port for the HDMI panel
#   - accelerometer -> UART gravity

from amaranth import Cat, Const, Elaboratable, Module, Memory, Mux, Signal, signed

from asic import NX, NY, PsramStreamFlipCore

CELL_COUNT = NX * NY


class BramController(Elaboratable):
    """Drop-in for PsramController, backed by block RAM instead of QPI PSRAM.

    Same req/we/addr/wdata -> ready/done/rvalid/rdata contract. Reads take one
    cycle (rvalid pulses with rdata valid); writes commit on the request cycle
    (done pulses next cycle). The QPI pins are exposed but held inactive.
    """

    def __init__(self, depth=8192):
        self.depth = depth
        self.req = Signal()
        self.we = Signal()
        self.addr = Signal(13)
        self.wdata = Signal(32)
        self.rdata = Signal(32)
        self.ready = Signal()
        self.done = Signal()
        self.rvalid = Signal()
        self.init_done = Signal()
        self.busy = Signal()
        self.error = Signal()
        self.sclk = Signal()
        self.ce_n = Signal(init=1)
        self.dq_i = Signal(4)
        self.dq_o = Signal(4)
        self.dq_oe = Signal(4)
        self.translator_dir = Signal()
        self.translator_oe_n = Signal(4, init=0b1111)

    def elaborate(self, platform):
        m = Module()
        mem = Memory(width=32, depth=self.depth)
        m.submodules.mem = mem
        rd = mem.read_port()
        wr = mem.write_port()

        state = Signal()  # 0 idle, 1 one-cycle done/rvalid pulse

        m.d.comb += [
            rd.addr.eq(self.addr),
            self.rdata.eq(rd.data),
            wr.addr.eq(self.addr),
            wr.data.eq(self.wdata),
            wr.en.eq(0),
            self.ready.eq((state == 0) & self.init_done),
            self.busy.eq(state != 0),
            self.error.eq(0),
            self.sclk.eq(0),
            self.ce_n.eq(1),
            self.dq_o.eq(0),
            self.dq_oe.eq(0),
            self.translator_dir.eq(0),
            self.translator_oe_n.eq(0b1111),
        ]

        m.d.sync += [
            self.done.eq(0),
            self.rvalid.eq(0),
            self.init_done.eq(1),
        ]

        with m.If(state == 0):
            with m.If(self.req & self.init_done):
                with m.If(self.we):
                    m.d.comb += wr.en.eq(1)
                    m.d.sync += [self.done.eq(1), state.eq(1)]
                with m.Else():
                    m.d.sync += [self.rvalid.eq(1), state.eq(1)]
        with m.Else():
            m.d.sync += state.eq(0)

        return m


class FpgaFlipCore(PsramStreamFlipCore):
    """FLIP core with BRAM. Particles come from the core's own boot seed."""

    def __init__(self, sys_clk_hz=25_000_000, qpi_clk_hz=12_500_000):
        super().__init__(
            sys_clk_hz=sys_clk_hz,
            qpi_clk_hz=qpi_clk_hz,
            psram=BramController(),
        )


class FpgaLedSink(Elaboratable):
    """HT16D33B-style density->PWM, but written to the panel framebuffer.

    Same scaling as the ASIC: density >> 5, clamped to 255.
    """

    S_IDLE = 0
    S_READ = 1
    S_WRITE = 2
    S_END = 3

    def __init__(self, count=CELL_COUNT):
        self.count = count
        self.frame_req = Signal()
        self.busy = Signal()
        self.done = Signal()
        self.dens_rd_req = Signal()
        self.dens_rd_addr = Signal(8)
        self.dens_rd_valid = Signal()
        self.dens_rd_data = Signal(32)
        self.led_write_enable = Signal()
        self.led_write_address = Signal(8)
        self.led_write_data = Signal(8)

    def elaborate(self, platform):
        m = Module()
        state = Signal(2, init=self.S_IDLE)
        cell = Signal(8)
        pwm_byte = Signal(8)

        # write bus is held stable through S_WRITE; the renderer samples it on
        # write_clk
        m.d.comb += [
            self.busy.eq(state != self.S_IDLE),
            self.led_write_enable.eq(state == self.S_WRITE),
            self.led_write_address.eq(cell),
            self.led_write_data.eq(pwm_byte),
        ]
        m.d.sync += self.done.eq(0)

        with m.Switch(state):
            with m.Case(self.S_IDLE):
                with m.If(self.frame_req):
                    m.d.sync += [cell.eq(0), state.eq(self.S_READ)]
            with m.Case(self.S_READ):
                m.d.comb += [self.dens_rd_req.eq(1), self.dens_rd_addr.eq(cell)]
                with m.If(self.dens_rd_valid):
                    scaled = self.dens_rd_data >> 5
                    m.d.sync += [
                        pwm_byte.eq(Mux(scaled > 255, 255, scaled[:8])),
                        state.eq(self.S_WRITE),
                    ]
            with m.Case(self.S_WRITE):
                with m.If(cell == self.count - 1):
                    m.d.sync += state.eq(self.S_END)
                with m.Else():
                    m.d.sync += [cell.eq(cell + 1), state.eq(self.S_READ)]
            with m.Case(self.S_END):
                m.d.sync += [self.done.eq(1), state.eq(self.S_IDLE)]

        return m


class FpgaFlipTop(Elaboratable):
    """Coordinator: frame tick -> step core -> stream density -> repeat."""

    ST_IDLE = 0
    ST_RUN_FLIP = 1
    ST_WAIT_FLIP = 2
    ST_STREAM = 3
    ST_WAIT_STREAM = 4

    def __init__(self, sys_clk_hz=25_000_000):
        self.frame_reload = max(1, sys_clk_hz // 60)
        self.core = FpgaFlipCore()
        self.sink = FpgaLedSink()
        self.gravity_x = Signal(signed(8))
        self.gravity_y = Signal(signed(8))
        self.led_write_enable = Signal()
        self.led_write_address = Signal(8)
        self.led_write_data = Signal(8)
        self.busy = Signal()
        self.frame_done = Signal()

    def elaborate(self, platform):
        m = Module()
        m.submodules.core = core = self.core
        m.submodules.sink = sink = self.sink

        state = Signal(3, init=self.ST_IDLE)
        frame_timer = Signal(range(self.frame_reload + 1))
        tick = Signal()

        with m.If(frame_timer == self.frame_reload - 1):
            m.d.sync += [frame_timer.eq(0), tick.eq(1)]
        with m.Else():
            m.d.sync += [frame_timer.eq(frame_timer + 1), tick.eq(0)]

        m.d.comb += [
            core.dens_rd_req.eq(sink.dens_rd_req),
            core.dens_rd_addr.eq(sink.dens_rd_addr),
            sink.dens_rd_valid.eq(core.dens_rd_valid),
            sink.dens_rd_data.eq(core.dens_rd_data),
            core.gx.eq(self.gravity_x),
            core.gy.eq(self.gravity_y),
            core.start.eq(state == self.ST_RUN_FLIP),
            sink.frame_req.eq(state == self.ST_STREAM),
            self.led_write_enable.eq(sink.led_write_enable),
            self.led_write_address.eq(sink.led_write_address),
            self.led_write_data.eq(sink.led_write_data),
            self.busy.eq(state != self.ST_IDLE),
        ]

        m.d.sync += self.frame_done.eq(0)

        with m.Switch(state):
            with m.Case(self.ST_IDLE):
                with m.If(tick):
                    m.d.sync += state.eq(self.ST_RUN_FLIP)
            with m.Case(self.ST_RUN_FLIP):
                m.d.sync += state.eq(self.ST_WAIT_FLIP)
            with m.Case(self.ST_WAIT_FLIP):
                with m.If(core.done):
                    m.d.sync += state.eq(self.ST_STREAM)
            with m.Case(self.ST_STREAM):
                m.d.sync += state.eq(self.ST_WAIT_STREAM)
            with m.Case(self.ST_WAIT_STREAM):
                with m.If(sink.done):
                    m.d.sync += [self.frame_done.eq(1), state.eq(self.ST_IDLE)]

        return m
