//------------------------------------------------------------------------------
// File        : PID_SPI_Slave_Interface.v
// Author      : Yuxuan Huo
// Date        : 2026-12-07
// Description : SPI slave (mode 0, MSB first) of the PID chip.
//               Step 1: MOSI_PID S2P and decode.
//               Step 2: MISO_PID encode and P2S.
//               Step 3: MISO_AI S2P and decode (gains).
//
//   Clocking
//     sclk from the master is the only clock. cs_n, MOSI_PID and MISO_AI
//     change on sclk falling edges and are sampled on sclk rising edges.
//     MISO_PID changes on sclk falling edges and is sampled by the master
//     on sclk rising edges.
//
//   MOSI_PID frame (16 bit)
//     D15..D14 type 00 = Bs, 01 = Ds | D13..D11 channel | D10 valid
//     D9..D8 reserved | D7..D0 data, 8-bit signed
//
//   MISO_PID frame (16 bit)
//     D15..D14 type 00 = Ss, 01 = Es | D13..D11 Ch_in (latched with Ss_in)
//     D10 '1' | D9..D8 00 | D7..D0 Ss_in (even frames) / Es_in (odd frames)
//
//   MISO_AI frame (16 bit)
//     D15..D14 select 00 none, 01 kp, 10 ki, 11 kd | D13..D11 channel
//     D10..D6 gain code | D5..D3 shift | D2..D0 none
//
//   Reset
//     none. On the ASIC registers power up unknown; the AI writes all
//     gains after power up (usage rule).
//------------------------------------------------------------------------------
module PID_SPI_Slave_Interface (
    // SPI Slave Bus --
    input  wire       cs_n,        // frame sync from the master, active low
    input  wire       sclk,        // serial clock from the master
    input  wire       MOSI_PID,    // Bs / Ds frames from the master
    output wire       MISO_PID,    // Ss / Es frames to the master and AI
    input  wire       MISO_AI,     // gain frames from the AI

    // Parallel Data: decoded --
    output wire [7:0] Bs_out,
    output wire       Bs_En_out,
    output wire [7:0] Ds_out,
    output wire       Ds_En_out,
    output wire [2:0] Ch_out,

    // Parallel Data: gains decoded --
    output wire [2:0] Gain_Ch_out,
    output wire [4:0] Gain_out,    // unsigned code
    output wire [2:0] Gain_sr_out, // unsigned shift
    output wire       Kp_En_out,
    output wire       Ki_En_out,
    output wire       Kd_En_out,

    // Parallel Data: to encode --
    input  wire [7:0] Ss_in,       // signed
    input  wire       Ss_En_in,
    input  wire [7:0] Es_in,       // signed
    input  wire       Es_En_in,
    input  wire [2:0] Ch_in        // channel of Ss / Es
);

    localparam [1:0] TYPE_BS_PID_SPI_Slave = 2'b00;
    localparam [1:0] TYPE_DS_PID_SPI_Slave = 2'b01;

    // MISO_PID type: D15..D14
    localparam [1:0] TYPE_SS_PID_SPI_Slave = 2'b00;
    localparam [1:0] TYPE_ES_PID_SPI_Slave = 2'b01;

    // MISO_AI select: D15..D14
    localparam [1:0] SEL_KP_PID_SPI_Slave  = 2'b01;
    localparam [1:0] SEL_KI_PID_SPI_Slave  = 2'b10;
    localparam [1:0] SEL_KD_PID_SPI_Slave  = 2'b11;

    // S2P
    reg [15:0] shift_rx_PID_SPI_Slave;
    reg [7:0]  Bs_r_PID_SPI_Slave;
    reg        Bs_en_r_PID_SPI_Slave;
    reg [7:0]  Ds_r_PID_SPI_Slave;
    reg        Ds_en_r_PID_SPI_Slave;
    reg [2:0]  Ch_r_PID_SPI_Slave;
    reg        frame_done_PID_SPI_Slave;   // frame end seen at this rising edge

    // MISO_AI S2P
    reg [15:0] shift_ai_PID_SPI_Slave;
    reg [2:0]  Gain_Ch_r_PID_SPI_Slave;
    reg [4:0]  Gain_r_PID_SPI_Slave;
    reg [2:0]  Gain_sr_r_PID_SPI_Slave;
    reg        Kp_en_r_PID_SPI_Slave;
    reg        Ki_en_r_PID_SPI_Slave;
    reg        Kd_en_r_PID_SPI_Slave;

    // P2S
    reg [7:0]  Ss_hold_PID_SPI_Slave;
    reg [7:0]  Es_hold_PID_SPI_Slave;
    reg [2:0]  Ch_hold_PID_SPI_Slave;
    reg        odd_PID_SPI_Slave;          // 0 Ss frame, 1 Es frame
    reg [15:0] shift_tx_PID_SPI_Slave;
    reg        miso_r_PID_SPI_Slave;

    wire [15:0] frame_v = {shift_rx_PID_SPI_Slave[14:0], MOSI_PID};
    wire [15:0] ai_v    = {shift_ai_PID_SPI_Slave[14:0], MISO_AI};

    // ================================================================
    // MOSI_PID S2P and decode (sclk rising edge)
    // ================================================================
    always @(posedge sclk) begin
        Bs_en_r_PID_SPI_Slave  <= 1'b0;
        Ds_en_r_PID_SPI_Slave  <= 1'b0;
        shift_rx_PID_SPI_Slave <= frame_v;

        if (cs_n == 1'b1) begin                 // D0 sampled: frame complete
            frame_done_PID_SPI_Slave <= 1'b1;
            if (frame_v[10] == 1'b1) begin      // valid
                Ch_r_PID_SPI_Slave <= frame_v[13:11];
                if (frame_v[15:14] == TYPE_BS_PID_SPI_Slave) begin
                    Bs_r_PID_SPI_Slave    <= frame_v[7:0];
                    Bs_en_r_PID_SPI_Slave <= 1'b1;
                end else if (frame_v[15:14] == TYPE_DS_PID_SPI_Slave) begin
                    Ds_r_PID_SPI_Slave    <= frame_v[7:0];
                    Ds_en_r_PID_SPI_Slave <= 1'b1;
                end
            end
        end else begin
            frame_done_PID_SPI_Slave <= 1'b0;
        end
    end

    // ================================================================
    // MISO_AI S2P and decode (sclk rising edge)
    // ================================================================
    always @(posedge sclk) begin
        Kp_en_r_PID_SPI_Slave  <= 1'b0;
        Ki_en_r_PID_SPI_Slave  <= 1'b0;
        Kd_en_r_PID_SPI_Slave  <= 1'b0;
        shift_ai_PID_SPI_Slave <= ai_v;

        if (cs_n == 1'b1) begin                 // D0 sampled: frame complete
            if (ai_v[15:14] != 2'b00) begin     // select /= none
                Gain_Ch_r_PID_SPI_Slave <= ai_v[13:11];
                Gain_r_PID_SPI_Slave    <= ai_v[10:6];
                Gain_sr_r_PID_SPI_Slave <= ai_v[5:3];
                if (ai_v[15:14] == SEL_KP_PID_SPI_Slave)
                    Kp_en_r_PID_SPI_Slave <= 1'b1;
                else if (ai_v[15:14] == SEL_KI_PID_SPI_Slave)
                    Ki_en_r_PID_SPI_Slave <= 1'b1;
                else if (ai_v[15:14] == SEL_KD_PID_SPI_Slave)
                    Kd_en_r_PID_SPI_Slave <= 1'b1;
            end
        end
    end

    // ================================================================
    // MISO_PID encode and P2S (sclk falling edge)
    // ================================================================
    wire [15:0] tx_word_v = (odd_PID_SPI_Slave == 1'b0) ?
        {TYPE_SS_PID_SPI_Slave, Ch_hold_PID_SPI_Slave, 1'b1, 2'b00, Ss_hold_PID_SPI_Slave} :
        {TYPE_ES_PID_SPI_Slave, Ch_hold_PID_SPI_Slave, 1'b1, 2'b00, Es_hold_PID_SPI_Slave};

    always @(negedge sclk) begin
        // latest Ss / Es / Ch
        if (Ss_En_in == 1'b1) begin
            Ss_hold_PID_SPI_Slave <= Ss_in;
            Ch_hold_PID_SPI_Slave <= Ch_in;
        end
        if (Es_En_in == 1'b1)
            Es_hold_PID_SPI_Slave <= Es_in;

        if (frame_done_PID_SPI_Slave == 1'b1) begin   // master cs_n falls: load
            odd_PID_SPI_Slave      <= ~odd_PID_SPI_Slave;
            miso_r_PID_SPI_Slave   <= tx_word_v[15];
            shift_tx_PID_SPI_Slave <= {tx_word_v[14:0], 1'b0};
        end else begin
            miso_r_PID_SPI_Slave   <= shift_tx_PID_SPI_Slave[15];
            shift_tx_PID_SPI_Slave <= {shift_tx_PID_SPI_Slave[14:0], 1'b0};
        end
    end

    // ================================================================
    // Outputs
    // ================================================================
    assign MISO_PID    = miso_r_PID_SPI_Slave;

    assign Bs_out      = Bs_r_PID_SPI_Slave;
    assign Bs_En_out   = Bs_en_r_PID_SPI_Slave;
    assign Ds_out      = Ds_r_PID_SPI_Slave;
    assign Ds_En_out   = Ds_en_r_PID_SPI_Slave;
    assign Ch_out      = Ch_r_PID_SPI_Slave;

    assign Gain_Ch_out = Gain_Ch_r_PID_SPI_Slave;
    assign Gain_out    = Gain_r_PID_SPI_Slave;
    assign Gain_sr_out = Gain_sr_r_PID_SPI_Slave;
    assign Kp_En_out   = Kp_en_r_PID_SPI_Slave;
    assign Ki_En_out   = Ki_en_r_PID_SPI_Slave;
    assign Kd_En_out   = Kd_en_r_PID_SPI_Slave;

endmodule