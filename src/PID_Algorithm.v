//------------------------------------------------------------------------------
// PID_Algorithm (4-channel, time-multiplexed, En version)
// Clock  : sclk (2^20 Hz)
// Rising : latch Bs / Ds / Ch / gains on En (1-sclk pulse, used directly)
// Falling: compute on Ds_En (Bs/Ds overlap), register Ss/Es/Ch + state
// State  : i, d, e_prev per channel (4 x 8 bit each)
// Gains  : kp/ki/kd code (5 bit) + shift (3 bit) per channel, from MISO_AI
// Ch     : ports stay 3 bit (frame format), only bits [1:0] used, Ch 0..3
// Ss = sat8(Vp + Vi + Vd), Es = sat8(Ds - Bs), all signed
//------------------------------------------------------------------------------
module PID_Algorithm #(
    parameter CI_SHIFT   = 6,
    parameter CD_SHIFT   = 2,
    parameter KP_INIT    = 4,
    parameter KP_SR_INIT = 2,
    parameter KI_INIT    = 0,
    parameter KI_SR_INIT = 6,
    parameter KD_INIT    = 0,
    parameter KD_SR_INIT = 5
)(
    input  wire              sclk,
    // Inputs
    input  wire signed [7:0] Ds_in,
    input  wire              Ds_En_in,
    input  wire signed [7:0] Bs_in,
    input  wire              Bs_En_in,
    input  wire        [2:0] Ch_select_in,
    // Gains (MISO_AI)
    input  wire        [2:0] Gain_Ch_in,
    input  wire        [4:0] Kp_in,
    input  wire        [2:0] Kp_sr_in,
    input  wire              Kp_En_in,
    input  wire        [4:0] Ki_in,
    input  wire        [2:0] Ki_sr_in,
    input  wire              Ki_En_in,
    input  wire        [4:0] Kd_in,
    input  wire        [2:0] Kd_sr_in,
    input  wire              Kd_En_in,
    // Outputs
    output wire signed [7:0] Es_out,
    output wire              Es_En_out,
    output wire signed [7:0] Ss_out,
    output wire              Ss_En_out,
    output wire        [2:0] Ch_select_out
);

    // ------------------------------------------------------------ functions
    // sat8 : saturate to [-128, 127]
    function signed [7:0] sat8;
        input signed [15:0] x;
        begin
            if (x > 127)       sat8 = 8'sh7F;
            else if (x < -128) sat8 = 8'sh80;
            else               sat8 = x[7:0];
        end
    endfunction

    // sat10 : saturate to [-512, 511]
    function signed [9:0] sat10;
        input signed [15:0] x;
        begin
            if (x > 511)       sat10 = 10'sh1FF;
            else if (x < -512) sat10 = 10'sh200;
            else               sat10 = x[9:0];
        end
    endfunction

    // rshift_rnd : (x + 2^(n-1)) >>> n, n = 0 -> x
    function signed [15:0] rshift_rnd;
        input signed [15:0] x;
        input        [2:0]  n;
        reg   signed [16:0] t;
        begin
            if (n == 3'd0) begin
                rshift_rnd = x;
            end else begin
                t = {x[15], x} + (17'sd1 <<< (n - 3'd1));
                rshift_rnd = t >>> n;
            end
        end
    endfunction

    // ------------------------------------------------------------ arrays (4 ch)
    reg signed [7:0] i_arr      [0:3];
    reg signed [7:0] d_arr      [0:3];
    reg signed [7:0] e_prev_arr [0:3];

    reg [4:0] kp_arr    [0:3];
    reg [2:0] kp_sr_arr [0:3];
    reg [4:0] ki_arr    [0:3];
    reg [2:0] ki_sr_arr [0:3];
    reg [4:0] kd_arr    [0:3];
    reg [2:0] kd_sr_arr [0:3];

    // latched inputs
    reg signed [7:0] Bs_reg;
    reg signed [7:0] Ds_reg;
    reg        [1:0] ch_reg;
    reg              calc_en;

    // output registers
    reg signed [7:0] Ss_reg;
    reg signed [7:0] Es_reg;
    reg        [2:0] Ch_out_reg;
    reg              Ss_En;
    reg              Es_En;

    // initial values (FPGA / simulation, same as VHDL)
    integer k;
    initial begin
        for (k = 0; k < 4; k = k + 1) begin
            i_arr[k]      = 8'sd0;
            d_arr[k]      = 8'sd0;
            e_prev_arr[k] = 8'sd0;
            kp_arr[k]     = KP_INIT;
            kp_sr_arr[k]  = KP_SR_INIT;
            ki_arr[k]     = KI_INIT;
            ki_sr_arr[k]  = KI_SR_INIT;
            kd_arr[k]     = KD_INIT;
            kd_sr_arr[k]  = KD_SR_INIT;
        end
        Bs_reg     = 8'sd0;
        Ds_reg     = 8'sd0;
        ch_reg     = 2'd0;
        calc_en    = 1'b0;
        Ss_reg     = 8'sd0;
        Es_reg     = 8'sd0;
        Ch_out_reg = 3'd0;
        Ss_En      = 1'b0;
        Es_En      = 1'b0;
    end

    // ------------------------------------------------------------ rising edge
    always @(posedge sclk) begin
        calc_en <= 1'b0;

        if (Bs_En_in == 1'b1)
            Bs_reg <= Bs_in;

        if (Ds_En_in == 1'b1) begin
            Ds_reg  <= Ds_in;
            ch_reg  <= Ch_select_in[1:0];
            calc_en <= 1'b1;
        end

        if (Kp_En_in == 1'b1) begin
            kp_arr[Gain_Ch_in[1:0]]    <= Kp_in;
            kp_sr_arr[Gain_Ch_in[1:0]] <= Kp_sr_in;
        end
        if (Ki_En_in == 1'b1) begin
            ki_arr[Gain_Ch_in[1:0]]    <= Ki_in;
            ki_sr_arr[Gain_Ch_in[1:0]] <= Ki_sr_in;
        end
        if (Kd_En_in == 1'b1) begin
            kd_arr[Gain_Ch_in[1:0]]    <= Kd_in;
            kd_sr_arr[Gain_Ch_in[1:0]] <= Kd_sr_in;
        end
    end

    // ------------------------------------------------------------ channel select
    wire        [4:0] kp     = kp_arr[ch_reg];
    wire        [2:0] kp_sr  = kp_sr_arr[ch_reg];
    wire        [4:0] ki     = ki_arr[ch_reg];
    wire        [2:0] ki_sr  = ki_sr_arr[ch_reg];
    wire        [4:0] kd     = kd_arr[ch_reg];
    wire        [2:0] kd_sr  = kd_sr_arr[ch_reg];
    wire signed [7:0] i_reg  = i_arr[ch_reg];
    wire signed [7:0] d_reg  = d_arr[ch_reg];
    wire signed [7:0] e_prev = e_prev_arr[ch_reg];

    // ------------------------------------------------------------ datapath
    // e = sat8(Ds - Bs), 9 bit
    wire signed [8:0]  e_diff = {Ds_reg[7], Ds_reg} - {Bs_reg[7], Bs_reg};
    wire signed [7:0]  e_n    = sat8({{7{e_diff[8]}}, e_diff});

    // P
    wire signed [13:0] prod_p = $signed({1'b0, kp}) * e_n;
    wire signed [15:0] p_sh   = rshift_rnd({{2{prod_p[13]}}, prod_p}, kp_sr);
    wire signed [9:0]  Vp     = sat10(p_sh);

    // I : i[n] = ki*e + ci*i[n-1], leak only when |i| >= 32
    wire signed [13:0] prod_i = $signed({1'b0, ki}) * e_n;
    wire signed [15:0] i_sh   = rshift_rnd({{2{prod_i[13]}}, prod_i}, ki_sr);
    wire signed [9:0]  i_in   = sat10(i_sh);
    wire signed [15:0] il_sh  = rshift_rnd({{8{i_reg[7]}}, i_reg}, CI_SHIFT);
    wire signed [7:0]  i_leak = ((i_reg >= 32) || (i_reg <= -32)) ? il_sh[7:0] : 8'sd0;
    wire signed [10:0] vi_sum = {{3{i_reg[7]}}, i_reg} - {{3{i_leak[7]}}, i_leak}
                              + {i_in[9], i_in};
    wire signed [7:0]  Vi     = sat8({{5{vi_sum[10]}}, vi_sum});

    // D : d[n] = kd*(e - e_prev) + cd*d[n-1]
    wire signed [8:0]  de     = {e_n[7], e_n} - {e_prev[7], e_prev};
    wire signed [14:0] prod_d = $signed({1'b0, kd}) * de;
    wire signed [15:0] d_sh   = rshift_rnd({prod_d[14], prod_d}, kd_sr);
    wire signed [9:0]  d_in   = sat10(d_sh);
    wire signed [15:0] dl_sh  = rshift_rnd({{8{d_reg[7]}}, d_reg}, CD_SHIFT);
    wire signed [7:0]  d_leak = dl_sh[7:0];
    wire signed [10:0] vd_sum = {{3{d_reg[7]}}, d_reg} - {{3{d_leak[7]}}, d_leak}
                              + {d_in[9], d_in};
    wire signed [7:0]  Vd     = sat8({{5{vd_sum[10]}}, vd_sum});

    // sum, 12 bit -> sat10
    wire signed [11:0] sum_w  = {{2{Vp[9]}}, Vp} + {{4{Vi[7]}}, Vi} + {{4{Vd[7]}}, Vd};
    wire signed [9:0]  sum_v  = sat10({{4{sum_w[11]}}, sum_w});

    // ------------------------------------------------------------ falling edge
    always @(negedge sclk) begin
        Es_En <= 1'b0;
        Ss_En <= 1'b0;
        if (calc_en == 1'b1) begin
            Ss_reg             <= sat8({{6{sum_v[9]}}, sum_v});
            Es_reg             <= e_n;
            Ch_out_reg         <= {1'b0, ch_reg};
            i_arr[ch_reg]      <= Vi;
            d_arr[ch_reg]      <= Vd;
            e_prev_arr[ch_reg] <= e_n;
            Es_En              <= 1'b1;
            Ss_En              <= 1'b1;
        end
    end

    // ------------------------------------------------------------ outputs
    assign Es_out        = Es_reg;
    assign Es_En_out     = Es_En;
    assign Ss_out        = Ss_reg;
    assign Ss_En_out     = Ss_En;
    assign Ch_select_out = Ch_out_reg;

endmodule