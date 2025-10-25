`timescale 1ns/1ps

//-----------------------------------------------------------------------------
// isp_awb_ctrl
// 自动白平衡控制器：
// - 使用 isp_stat_awb 做每帧 R/G/B 统计（带阈值过滤）
// - 在帧边界计算增益：gain_r ≈ G/R，gain_b ≈ G/B （Q8.8）
// - IIR 平滑避免闪烁；输出 Q8.8 增益用于乘以 8bit 像素
//-----------------------------------------------------------------------------
module isp_awb_ctrl #(
    parameter BITS       = 8,
    parameter WIDTH      = 1280,
    parameter HEIGHT     = 720,
    parameter OUT_BITS   = 32,
    parameter HIST_BITS  = BITS,
    parameter THR_MIN    = 8'd8,
    parameter THR_MAX    = 8'd240,
    parameter SMOOTH_SHIFT = 3,
    parameter FAST_SHIFT   = 1,        // 大偏差时的更快平滑（步进更大）
    parameter [OUT_BITS-1:0] MIN_VALID_CNT = 32'd4096, // 最小有效样本数
    parameter [15:0] DELTA_FAST_THR = 16'd64 // Q8.8下约0.25的偏差阈值
)(
    input                   pclk,
    input                   rst_n,

    input                   in_vsync,   // H=数据有效帧
    input                   in_href,    // 行内有效
    input      [BITS-1:0]   in_r,
    input      [BITS-1:0]   in_g,
    input      [BITS-1:0]   in_b,

    output reg [15:0]       gain_r_q8_8, // 1.0=256
    output reg [15:0]       gain_b_q8_8
);

    // ---------------------------
    // 统计模块
    // ---------------------------
    wire                    stat_done;
    wire [OUT_BITS-1:0]     stat_cnt;
    wire [OUT_BITS-1:0]     stat_sum_r;
    wire [OUT_BITS-1:0]     stat_sum_g;
    wire [OUT_BITS-1:0]     stat_sum_b;

    isp_stat_awb #(
        .BITS     (BITS),
        .WIDTH    (WIDTH),
        .HEIGHT   (HEIGHT),
        .OUT_BITS (OUT_BITS),
        .HIST_BITS(HIST_BITS)
    ) u_isp_stat_awb (
        .pclk       (pclk),
        .rst_n      (rst_n),
        .min        (THR_MIN[ BITS-1:0]),
        .max        (THR_MAX[ BITS-1:0]),
        .in_href    (in_href),
        .in_vsync   (in_vsync),
        .in_r       (in_r),
        .in_g       (in_g),
        .in_b       (in_b),
        .out_done   (stat_done),
        .out_cnt    (stat_cnt),
        .out_sum_r  (stat_sum_r),
        .out_sum_g  (stat_sum_g),
        .out_sum_b  (stat_sum_b),
        // 直方图未使用
        .hist_clk   (pclk),
        .hist_out   (1'b0),
        .hist_addr  ({(HIST_BITS+2){1'b0}}),
        .hist_data  ()
    );


    // ---------------------------
    // 增益计算与IIR平滑（帧级）
    // ---------------------------
    // 将初值设为接近你原手动白平衡系数，缩短收敛时间
    localparam [15:0] UNITY_Q8_8 = 16'd256; // 1.0
    localparam [15:0] GAIN_MIN   = 16'd128; // 0.5x
    localparam [15:0] GAIN_MAX   = 16'd1024;// 4.0x

    reg [15:0] new_gain_r_q8_8;
    reg [15:0] new_gain_b_q8_8;

    // 宽位中间寄存器（避免在 always 块内声明触发 VERI-1380）
    // 组合计算以避免同拍读旧值导致一帧延迟
    wire [47:0] num_r_w = {stat_sum_g, 8'd0};
    wire [47:0] num_b_w = {stat_sum_g, 8'd0};
    wire [31:0] quo_r_w = (stat_sum_r != 0) ? (num_r_w / stat_sum_r) : 32'd256;
    wire [31:0] quo_b_w = (stat_sum_b != 0) ? (num_b_w / stat_sum_b) : 32'd256;
    // 临时变量在时序块内使用，避免在块内声明 wire 触发语法错误
    reg  [15:0] diff_r, step_r, diff_b, step_b;
    reg  [3:0]  shift_r, shift_b;
    

    function [15:0] clamp_q8_8;
        input [31:0] val;
        begin
            if (val[31:16] != 16'd0) begin
                clamp_q8_8 = GAIN_MAX;
            end else if (val[15:0] < GAIN_MIN) begin
                clamp_q8_8 = GAIN_MIN;
            end else if (val[15:0] > GAIN_MAX) begin
                clamp_q8_8 = GAIN_MAX;
            end else begin
                clamp_q8_8 = val[15:0];
            end
        end
    endfunction

    always @(posedge pclk or negedge rst_n) begin
        if (!rst_n) begin
            new_gain_r_q8_8 <= 16'd409; // 原固定R系数≈1.597
            new_gain_b_q8_8 <= 16'd384; // 原固定B系数=1.5
        end else if (stat_done) begin
            if (stat_cnt >= MIN_VALID_CNT && stat_sum_r != 0 && stat_sum_b != 0 && stat_sum_g != 0) begin
                new_gain_r_q8_8 <= clamp_q8_8(quo_r_w);
                new_gain_b_q8_8 <= clamp_q8_8(quo_b_w);
            end else if (stat_sum_r == 0 || stat_sum_b == 0 || stat_sum_g == 0) begin
                // 极端情况下回退到1.0，避免除零
                new_gain_r_q8_8 <= UNITY_Q8_8;
                new_gain_b_q8_8 <= UNITY_Q8_8;
            end
            // 若样本不足则保持上一帧 new_gain_*，避免噪声驱动
        end
    end

    // IIR 平滑：在 stat_done 脉冲时更新
    always @(posedge pclk or negedge rst_n) begin
        if (!rst_n) begin
            gain_r_q8_8 <= 16'd409;
            gain_b_q8_8 <= 16'd384;
        end else if (stat_done) begin
            // 自适应平滑：大偏差更快
            // R通道
            if (new_gain_r_q8_8 != gain_r_q8_8) begin
                // 计算绝对差值
                diff_r = (new_gain_r_q8_8 > gain_r_q8_8) ? (new_gain_r_q8_8 - gain_r_q8_8) : (gain_r_q8_8 - new_gain_r_q8_8);
                shift_r = (diff_r > DELTA_FAST_THR) ? FAST_SHIFT : SMOOTH_SHIFT;
                // 至少步进1 LSB，避免被右移削为0
                step_r = (diff_r >> shift_r);
                if (step_r == 16'd0) step_r = 16'd1;
                if (new_gain_r_q8_8 > gain_r_q8_8)
                    gain_r_q8_8 <= gain_r_q8_8 + step_r;
                else
                    gain_r_q8_8 <= gain_r_q8_8 - step_r;
            end
            // B通道
            if (new_gain_b_q8_8 != gain_b_q8_8) begin
                diff_b = (new_gain_b_q8_8 > gain_b_q8_8) ? (new_gain_b_q8_8 - gain_b_q8_8) : (gain_b_q8_8 - new_gain_b_q8_8);
                shift_b = (diff_b > DELTA_FAST_THR) ? FAST_SHIFT : SMOOTH_SHIFT;
                step_b = (diff_b >> shift_b);
                if (step_b == 16'd0) step_b = 16'd1;
                if (new_gain_b_q8_8 > gain_b_q8_8)
                    gain_b_q8_8 <= gain_b_q8_8 + step_b;
                else
                    gain_b_q8_8 <= gain_b_q8_8 - step_b;
            end
        end
    end

endmodule


