//------------------------------------------------------------------------------
// File        : MUA_Controller_PID.v
// Author      : Yuxuan Huo
// Date        : 2026-12-07
// Description : Top level of the PID chip (FPGA test version).
//               PID_SPI_Slave_Interface : MOSI_PID -> Bs / Ds / Ch,
//                                         MISO_AI  -> gains (Ch, code, shift, En),
//                                         Ss / Es / Ch -> MISO_PID
//               PID_Algorithm           : 8-channel time-multiplexed PID
//                                         Ss = sat8(Vp + Vi + Vd), Es = sat8(Ds - Bs)
//               SYS_EN / SYS_RST: for Tiny Tapeout only, not connected.
//------------------------------------------------------------------------------
module MUA_Controller_PID (
    // Control Signal --
    input  wire SYS_EN,     // Tiny Tapeout only, not connected
    input  wire SYS_RST,    // Tiny Tapeout only, not connected

    // SPI Master Bus --
    input  wire CS_n,
    input  wire sclk,
    input  wire MOSI_PID,
    output wire MISO_PID,   // MISO to Master board and AI block
    input  wire MISO_AI     // gains from AI block
);

    wire [7:0] Bs_PID_Controller;
    wire       Bs_En_PID_Controller;
    wire [7:0] Ds_PID_Controller;
    wire       Ds_En_PID_Controller;
    wire [2:0] Ch_PID_Controller;
    wire [2:0] Gain_Ch_PID_Controller;
    wire [4:0] Gain_PID_Controller;
    wire [2:0] Gain_sr_PID_Controller;
    wire       Kp_En_PID_Controller;
    wire       Ki_En_PID_Controller;
    wire       Kd_En_PID_Controller;
    wire [7:0] Ss_PID_Controller;
    wire       Ss_En_PID_Controller;
    wire [7:0] Es_PID_Controller;
    wire       Es_En_PID_Controller;
    wire [2:0] Ch_sel_out_PID_Controller;

    // ================================================================
    // SPI slave: MOSI_PID / MISO_AI decode, MISO_PID encode
    // ================================================================
    PID_SPI_Slave_Interface u_spi_slave (
        .cs_n        (CS_n),
        .sclk        (sclk),
        .MOSI_PID    (MOSI_PID),
        .MISO_PID    (MISO_PID),
        .MISO_AI     (MISO_AI),
        .Bs_out      (Bs_PID_Controller),
        .Bs_En_out   (Bs_En_PID_Controller),
        .Ds_out      (Ds_PID_Controller),
        .Ds_En_out   (Ds_En_PID_Controller),
        .Ch_out      (Ch_PID_Controller),
        .Gain_Ch_out (Gain_Ch_PID_Controller),
        .Gain_out    (Gain_PID_Controller),
        .Gain_sr_out (Gain_sr_PID_Controller),
        .Kp_En_out   (Kp_En_PID_Controller),
        .Ki_En_out   (Ki_En_PID_Controller),
        .Kd_En_out   (Kd_En_PID_Controller),
        .Ss_in       (Ss_PID_Controller),
        .Ss_En_in    (Ss_En_PID_Controller),
        .Es_in       (Es_PID_Controller),
        .Es_En_in    (Es_En_PID_Controller),
        .Ch_in       (Ch_sel_out_PID_Controller)
    );

    // ================================================================
    // Algorithm: 8-channel PID
    // ================================================================
    PID_Algorithm u_algorithm (
        .sclk          (sclk),
        .Ds_in         (Ds_PID_Controller),
        .Ds_En_in      (Ds_En_PID_Controller),
        .Bs_in         (Bs_PID_Controller),
        .Bs_En_in      (Bs_En_PID_Controller),
        .Ch_select_in  (Ch_PID_Controller),
        .Gain_Ch_in    (Gain_Ch_PID_Controller),
        .Kp_in         (Gain_PID_Controller),
        .Kp_sr_in      (Gain_sr_PID_Controller),
        .Kp_En_in      (Kp_En_PID_Controller),
        .Ki_in         (Gain_PID_Controller),
        .Ki_sr_in      (Gain_sr_PID_Controller),
        .Ki_En_in      (Ki_En_PID_Controller),
        .Kd_in         (Gain_PID_Controller),
        .Kd_sr_in      (Gain_sr_PID_Controller),
        .Kd_En_in      (Kd_En_PID_Controller),
        .Es_out        (Es_PID_Controller),
        .Es_En_out     (Es_En_PID_Controller),
        .Ss_out        (Ss_PID_Controller),
        .Ss_En_out     (Ss_En_PID_Controller),
        .Ch_select_out (Ch_sel_out_PID_Controller)
    );

endmodule