# SPDX-FileCopyrightText: © 2024 Tiny Tapeout
# SPDX-License-Identifier: Apache-2.0
# Modified 2026-12-07 by Yuxuan Huo for tt_um_hyx_MUA_Stimulator

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles


@cocotb.test()
async def test_project(dut):
    dut._log.info("Start")

    # Set the clock period to 954 ns (sclk = 2^20 Hz)
    clock = Clock(dut.clk, 954, unit="ns")
    cocotb.start_soon(clock.start())

    # Reset (rst_n not used by the design, kept for the template)
    dut._log.info("Reset")
    dut.ena.value = 1
    dut.ui_in.value = 0b0000_0001   # ui_in[0] = CS_n = 1 (bus idle)
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1

    dut._log.info("Test project behavior")

    # Bus idle for 64 sclk (4 frames)
    await ClockCycles(dut.clk, 64)

    # Unused outputs must be 0.
    # uo_out[0] = MISO_PID is not checked: no reset, value unknown before frames.
    assert str(dut.uo_out.value)[0:7] == "0000000"
    assert int(dut.uio_oe.value) == 0