//****************************************Copyright (c)***********************************//                            
//----------------------------------------------------------------------------------------
// File name:          rgb888_to_gray
// Last modified Date:  2024/12/19
// Last Version:        V1.0
// Descriptions:        RGB888转灰度图像模块
//----------------------------------------------------------------------------------------
// Created by:          AI Assistant
// Created date:        2024/12/19
// Version:             V1.0
// Descriptions:        RGB888到灰度图像转换模块
//
//----------------------------------------------------------------------------------------
//****************************************************************************************//

module rgb888_to_gray
(
    //module clock
    input               clk             ,   // 模块驱动时钟
    input               rst_n           ,   // 复位信号

    //图像处理前的数据接口
    input               pre_frame_vsync ,   // vsync信号
    input               pre_frame_hsync ,   // hsync信号
    input               pre_frame_de    ,   // data enable信号
    input       [7:0]   img_red         ,   // 输入图像数据R
    input       [7:0]   img_green       ,   // 输入图像数据G
    input       [7:0]   img_blue        ,   // 输入图像数据B
    
    //图像处理后的数据接口
    output              post_frame_vsync,   // vsync信号
    output              post_frame_hsync,   // hsync信号
    output              post_frame_de   ,   // data enable信号
    output      [7:0]   img_gray            // 输出灰度图像数据
);

//reg define
reg  [15:0]   gray_calc_0, gray_calc_1, gray_calc_2;
reg  [15:0]   gray_result;
reg  [ 7:0]   gray_output;
reg  [ 2:0]   pre_frame_vsync_d;
reg  [ 2:0]   pre_frame_hsync_d;
reg  [ 2:0]   pre_frame_de_d   ;

//*****************************************************
//**                    main code
//*****************************************************

//同步输出数据接口信号
assign post_frame_vsync = pre_frame_vsync_d[2];
assign post_frame_hsync = pre_frame_hsync_d[2];
assign post_frame_de    = pre_frame_de_d[2];
assign img_gray         = post_frame_hsync ? gray_output : 8'd0;

/********************************************************
            RGB888 to Grayscale Conversion
    标准灰度转换公式：
    Gray = 0.299*R + 0.587*G + 0.114*B
    
    为了在FPGA中高效实现，使用定点数运算：
    Gray = (77*R + 150*G + 29*B) >> 8
    
    其中：
    - 77 ≈ 0.299 * 256
    - 150 ≈ 0.587 * 256  
    - 29 ≈ 0.114 * 256
*********************************************************/

//step1 计算各乘法项
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        gray_calc_0 <= 16'd0;
        gray_calc_1 <= 16'd0;
        gray_calc_2 <= 16'd0;
    end
    else begin
        gray_calc_0 <= img_red   * 8'd77;   // 77*R
        gray_calc_1 <= img_green * 8'd150;  // 150*G
        gray_calc_2 <= img_blue  * 8'd29;   // 29*B
    end
end

//step2 累加计算
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        gray_result <= 16'd0;
    end
    else begin
        gray_result <= gray_calc_0 + gray_calc_1 + gray_calc_2;
    end
end

//step3 右移8位得到最终灰度值
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        gray_output <= 8'd0;
    end
    else begin
        gray_output <= gray_result[15:8];  // 取高8位，相当于右移8位
    end
end

//延时3拍以同步数据信号
always@(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        pre_frame_vsync_d <= 3'd0;
        pre_frame_hsync_d <= 3'd0;
        pre_frame_de_d    <= 3'd0;
    end
    else begin
        pre_frame_vsync_d <= {pre_frame_vsync_d[1:0], pre_frame_vsync};
        pre_frame_hsync_d <= {pre_frame_hsync_d[1:0], pre_frame_hsync};
        pre_frame_de_d    <= {pre_frame_de_d[1:0]   , pre_frame_de   };
    end
end

endmodule
