//****************************************Copyright (c)***********************************//
//----------------------------------------------------------------------------------------
// File name:          threshold_binary.v
// Last modified Date:  2025/01/XX
// Last Version:        V1.0
// Descriptions:        固定阈值二值化模块
//----------------------------------------------------------------------------------------
// Created by:          AI Assistant
// Created date:        2025/01/XX
// Version:             V1.0
// Descriptions:        将灰度图像转换为二值图像
//----------------------------------------------------------------------------------------
//****************************************************************************************//

module threshold_binary
#(
    parameter THRESHOLD = 8'd50  // 默认阈值50（可通过参数调整）
)
(
    //module clock
    input               clk,
    input               rst_n,
    
    //图像处理前的数据接口
    input               pre_frame_vsync,
    input               pre_frame_hsync,
    input               pre_frame_de,
    input       [7:0]   img_gray,        // 灰度输入 0-255
    
    //图像处理后的数据接口
    output reg          post_frame_vsync,
    output reg          post_frame_hsync,
    output reg          post_frame_de,
    output reg  [7:0]   img_binary       // 二值输出：0或255
);

//*****************************************************
//**                    main code
//*****************************************************

// 二值化处理：延迟1拍
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        post_frame_vsync <= 1'b0;
        post_frame_hsync <= 1'b0;
        post_frame_de    <= 1'b0;
        img_binary       <= 8'd0;
    end
    else begin
        // 同步控制信号
        post_frame_vsync <= pre_frame_vsync;
        post_frame_hsync <= pre_frame_hsync;
        post_frame_de    <= pre_frame_de;
        
        // 二值化：大于等于阈值输出255（白），否则输出0（黑）
        img_binary <= (img_gray >= THRESHOLD) ? 8'd255 : 8'd0;
    end
end

endmodule

