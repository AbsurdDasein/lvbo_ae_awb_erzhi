//****************************************Copyright (c)***********************************//
//----------------------------------------------------------------------------------------
// File name:          otsu_threshold.v
// Last modified Date:  2025/01/XX
// Last Version:        V1.0
// Descriptions:        自适应二值化（Otsu大津法）
//----------------------------------------------------------------------------------------
// Created by:          AI Assistant
// Created date:        2025/01/XX
// Version:             V1.0
// Descriptions:        基于直方图的自适应阈值二值化
//----------------------------------------------------------------------------------------
//****************************************************************************************//

module otsu_threshold
#(
    parameter WIDTH  = 1280,
    parameter HEIGHT = 720,
    parameter [31:0] MIN_VALID_CNT = 32'd1024, // 最小有效像素数门限（避免空帧/弱纹理误判）
    parameter [7:0]  MAX_DELTA     = 8'd8      // 每帧阈值最大步进，限制阈值抖动
)
(
    input               clk,
    input               rst_n,
    
    input               pre_frame_vsync,
    input               pre_frame_hsync,
    input               pre_frame_de,
    input       [7:0]   img_gray,
    
    output reg          post_frame_vsync,
    output reg          post_frame_hsync,
    output reg          post_frame_de,
    output reg  [7:0]   img_binary,
    
    output reg  [7:0]   otsu_threshold_out  // 当前帧使用的阈值
);

    // =========================================================================
    // 帧同步检测
    // =========================================================================
    reg [1:0] vsync_d;
    wire frame_start = (vsync_d == 2'b01);  // 上升沿
    wire frame_end   = (vsync_d == 2'b10);  // 下降沿
    
    always @(posedge clk or negedge rst_n) begin
        if(!rst_n)
            vsync_d <= 2'b00;
        else
            vsync_d <= {vsync_d[0], pre_frame_vsync};
    end

    // =========================================================================
    // 直方图统计（256级）
    // =========================================================================
    reg [31:0] histogram [0:255];
    integer i;
    
    always @(posedge clk or negedge rst_n) begin
        if(!rst_n) begin
            for(i = 0; i < 256; i = i + 1)
                histogram[i] <= 32'd0;
        end
        else if(frame_start) begin
            // 帧开始清零
            for(i = 0; i < 256; i = i + 1)
                histogram[i] <= 32'd0;
        end
        else if(pre_frame_de && pre_frame_hsync) begin
            // 有效数据累加
            histogram[img_gray] <= histogram[img_gray] + 1'b1;
        end
    end

    // =========================================================================
    // Otsu阈值计算（帧末触发）
    // =========================================================================
    reg [7:0] threshold_reg = 8'd128;  // 当前使用的阈值（初值128）
    reg [7:0] calc_index;              // 遍历索引
    reg [3:0] calc_state;
    
    localparam IDLE         = 4'd0;
    localparam CALC_TOTAL   = 4'd1;
    localparam CALC_MEAN    = 4'd2;
    localparam CALC_VAR     = 4'd3;
    localparam UPDATE_THR   = 4'd4;
    
    reg [31:0] total_pixels;           // 总像素数
    reg [31:0] valid_pixels_in_frame;  // 本帧统计到的有效像素
    reg [39:0] sum_all;                // 总灰度和
    reg [39:0] sum_bg, sum_fg;         // 背景/前景灰度和
    reg [31:0] cnt_bg, cnt_fg;         // 背景/前景像素数
    reg [39:0] sum_bg_next;            // CALC_VAR阶段的增量更新值
    reg [31:0] cnt_bg_next;            // CALC_VAR阶段的增量更新值
    reg [63:0] var_between;            // 类间方差
    reg [63:0] max_var;                // 最大类间方差
    reg [7:0]  best_threshold;         // 最佳阈值
    
    always @(posedge clk or negedge rst_n) begin
        if(!rst_n) begin
            calc_state         <= IDLE;
            threshold_reg      <= 8'd128;
            otsu_threshold_out <= 8'd128;
            calc_index         <= 8'd0;
            total_pixels       <= 32'd0;
            valid_pixels_in_frame <= 32'd0;
            sum_all            <= 40'd0;
            max_var            <= 64'd0;
            best_threshold     <= 8'd128;
        end
        else begin
            case(calc_state)
                IDLE: begin
                    if(frame_end) begin
                        calc_state   <= CALC_TOTAL;
                        calc_index   <= 8'd0;
                        total_pixels <= 32'd0;
                        sum_all      <= 40'd0;
                        valid_pixels_in_frame <= valid_pixels_in_frame; // 保持上帧统计值，用于门限判断
                    end
                end
                
                CALC_TOTAL: begin
                    // 计算总像素数和总灰度和（逐bin累加）
                    if(calc_index < 8'd255) begin
                        total_pixels <= total_pixels + histogram[calc_index];
                        sum_all      <= sum_all + (histogram[calc_index] * calc_index);
                        calc_index   <= calc_index + 1'b1;
                    end else begin
                        // 转入阈值遍历阶段，初始化前缀和累加器
                        calc_state     <= CALC_VAR;
                        calc_index     <= 8'd0;
                        max_var        <= 64'd0;
                        best_threshold <= 8'd128;
                        cnt_bg         <= 32'd0;
                        sum_bg         <= 40'd0;
                        valid_pixels_in_frame <= total_pixels; // 保存本帧有效像素数
                    end
                end
                
                CALC_VAR: begin
                    // 遍历所有可能阈值：使用前缀和增量更新避免可变次数for循环
                    if(calc_index < 8'd255) begin
                        // 前缀累加到当前bin
                        cnt_bg_next = cnt_bg + histogram[calc_index];
                        sum_bg_next = sum_bg + (histogram[calc_index] * calc_index);
                        
                        // 前景类 = 全部 - 背景前缀
                        cnt_fg = total_pixels - cnt_bg_next;
                        sum_fg = sum_all - sum_bg_next;
                        
                        // 类间方差的分子（未除以 w0*w1，比较相对大小即可）
                        if(cnt_bg_next > 0 && cnt_fg > 0) begin
                            if (sum_bg_next * cnt_fg > sum_fg * cnt_bg_next)
                                var_between = (sum_bg_next * cnt_fg - sum_fg * cnt_bg_next) * (sum_bg_next * cnt_fg - sum_fg * cnt_bg_next);
                            else
                                var_between = (sum_fg * cnt_bg_next - sum_bg_next * cnt_fg) * (sum_fg * cnt_bg_next - sum_bg_next * cnt_fg);
                            
                            if(var_between > max_var) begin
                                max_var        <= var_between;
                                best_threshold <= calc_index;
                            end
                        end
                        
                        // 提交到寄存器，并推进索引
                        cnt_bg   <= cnt_bg_next;
                        sum_bg   <= sum_bg_next;
                        calc_index <= calc_index + 1'b1;
                    end else begin
                        calc_state <= UPDATE_THR;
                    end
                end
                
                UPDATE_THR: begin
                    // 门限：仅当有效像素数足够时更新；并限制每帧阈值最大步进
                    if (valid_pixels_in_frame >= MIN_VALID_CNT) begin
                        // 计算步进并钳位
                        if (best_threshold >= threshold_reg) begin
                            if ((best_threshold - threshold_reg) > MAX_DELTA)
                                threshold_reg <= threshold_reg + MAX_DELTA;
                            else
                                threshold_reg <= best_threshold;
                        end else begin
                            if ((threshold_reg - best_threshold) > MAX_DELTA)
                                threshold_reg <= threshold_reg - MAX_DELTA;
                            else
                                threshold_reg <= best_threshold;
                        end
                    end
                    // 输出值与内部阈值保持一致
                    otsu_threshold_out <= threshold_reg;
                    calc_state         <= IDLE;
                end
                
                default: calc_state <= IDLE;
            endcase
        end
    end
    
    // 输出阈值：在状态机更新时同步到寄存器端口

    // =========================================================================
    // 二值化输出（使用上一帧计算的阈值）
    // =========================================================================
    always @(posedge clk or negedge rst_n) begin
        if(!rst_n) begin
            post_frame_vsync <= 1'b0;
            post_frame_hsync <= 1'b0;
            post_frame_de    <= 1'b0;
            img_binary       <= 8'd0;
        end else begin
            post_frame_vsync <= pre_frame_vsync;
            post_frame_hsync <= pre_frame_hsync;
            post_frame_de    <= pre_frame_de;
            img_binary       <= (img_gray >= threshold_reg) ? 8'd255 : 8'd0;
        end
    end

endmodule

