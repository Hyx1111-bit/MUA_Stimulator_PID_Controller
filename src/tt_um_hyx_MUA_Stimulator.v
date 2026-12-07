/*
 * Copyright (c) 2026 Yuxuan Huo
 * SPDX-License-Identifier: Apache-2.0
 */
//------------------------------------------------------------------------------
// File        : tt_um_hyx_MUA_Stimulator.v
// Author      : Yuxuan Huo
// Date        : 2026-12-07
// Description : Tiny Tapeout top of the MUA stimulator PID chip.
//               8-channel time-multiplexed PID controller, pure SPI slave.
//               The master board sends Bs / Ds frames on MOSI_PID and the
//               AI block sends gain frames on MISO_AI; the chip returns
//               Ss / Es frames (with channel tag) on MISO_PID.
//               All logic runs on clk = sclk from the master (2^20 Hz),
//               16-bit frames, CS_n high for 1 sclk per frame.
//               No reset: the AI writes all gains after power up.
//
//   Pin map
//     clk       : sclk from the master (2^20 Hz)
//     ui_in[0]  : CS_n      frame sync, active low
//     ui_in[1]  : MOSI_PID  Bs / Ds frames from the master
//     ui_in[2]  : MISO_AI   gain frames from the AI block
//     uo_out[0] : MISO_PID  Ss / Es frames to the master and AI block
//     ena, rst_n: not connected to logic
//     others    : unused, outputs tied to 0
//------------------------------------------------------------------------------

`default_nettype none

module tt_um_hyx_MUA_Stimulator (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered, so you can ignore it
    input  wire       clk,      // clock = sclk from the master (2^20 Hz)
    input  wire       rst_n     // reset_n - low to reset (not used)
);

  // MISO_PID from the PID chip core
  wire MISO_PID_w;

  // ================================================================
  // PID chip core: SPI slave interface + 8-channel PID algorithm
  // ================================================================
  MUA_Controller_PID u_mua_controller_pid (
      .SYS_EN   (ena),        // not connected inside
      .SYS_RST  (rst_n),      // not connected inside
      .CS_n     (ui_in[0]),   // frame sync, active low
      .sclk     (clk),        // sclk from the master
      .MOSI_PID (ui_in[1]),   // Bs / Ds frames
      .MISO_PID (MISO_PID_w), // Ss / Es frames
      .MISO_AI  (ui_in[2])    // gain frames
  );

  // ================================================================
  // Outputs: all output pins must be assigned, unused tied to 0
  // ================================================================
  assign uo_out  = {7'b0, MISO_PID_w};  // uo_out[0] = MISO_PID
  assign uio_out = 8'b0;                // bidirectional IOs not used
  assign uio_oe  = 8'b0;                // all uio as inputs

  // List all unused inputs to prevent warnings
  wire _unused = &{ui_in[7:3], uio_in, 1'b0};

endmodule