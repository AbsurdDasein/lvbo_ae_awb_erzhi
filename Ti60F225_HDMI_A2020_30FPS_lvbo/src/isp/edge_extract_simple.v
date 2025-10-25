//****************************************************************************************//
// File name:          edge_extract_simple.v
// Last modified Date: 2025/01/XX
// Version:            V1.0
// Description:        简单边缘提取（基于二值图像）
//                     原理：检测与左邻/上邻的变化，edge = (curr^left) | (curr^up)
//****************************************************************************************//

module edge_extract_simple
#(
    parameter IMG_WIDTH = 1280
)
(
    input               clk,
    input               rst_n,

    input               pre_frame_vsync,
    input               pre_frame_hsync,
    input               pre_frame_de,
    input       [7:0]   img_binary,

    output reg          post_frame_vsync,
    output reg          post_frame_hsync,
    output reg          post_frame_de,
    output reg  [7:0]   img_edge
);

    // 列计数（用于索引上一行像素）
    reg [15:0] col_idx;
    always @(posedge clk or negedge rst_n) begin
        if(!rst_n) begin
            col_idx <= 16'd0;
        end else if(!pre_frame_de) begin
            col_idx <= 16'd0;
        end else begin
            col_idx <= col_idx + 1'b1;
        end
    end

    // 上一行像素行缓冲（1bit/像素）
    reg prev_line [0:IMG_WIDTH-1];
    integer i;
    always @(posedge clk or negedge rst_n) begin
        if(!rst_n) begin
            for(i = 0; i < IMG_WIDTH; i = i + 1)
                prev_line[i] <= 1'b0;
        end else if(pre_frame_vsync) begin
            // 帧同步时可选择清零，防止跨帧残留
            for(i = 0; i < IMG_WIDTH; i = i + 1)
                prev_line[i] <= prev_line[i];
        end else if(pre_frame_de) begin
            prev_line[col_idx] <= img_binary[7];
        end
    end

    // 行内左邻像素（1bit）
    reg left_bit;
    always @(posedge clk or negedge rst_n) begin
        if(!rst_n) begin
            left_bit <= 1'b0;
        end else if(!pre_frame_de) begin
            left_bit <= 1'b0; // 行起始复位
        end else begin
            left_bit <= img_binary[7];
        end
    end

    // 输出同步与边缘计算（同拍输出）
    wire curr_bit = img_binary[7];
    wire up_bit   = pre_frame_de ? prev_line[col_idx] : 1'b0;
    wire edge_bit = (pre_frame_de ? ((curr_bit ^ left_bit) | (curr_bit ^ up_bit)) : 1'b0);

    always @(posedge clk or negedge rst_n) begin
        if(!rst_n) begin
            post_frame_vsync <= 1'b0;
            post_frame_hsync <= 1'b0;
            post_frame_de    <= 1'b0;
            img_edge         <= 8'd0;
        end else begin
            post_frame_vsync <= pre_frame_vsync;
            post_frame_hsync <= pre_frame_hsync;
            post_frame_de    <= pre_frame_de;
            img_edge         <= edge_bit ? 8'hFF : 8'h00;
        end
    end

endmodule


