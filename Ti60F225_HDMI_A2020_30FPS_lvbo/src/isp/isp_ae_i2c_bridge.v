/*************************************************************************
    > File Name: isp_ae_i2c_bridge.v
    > Author: Auto Exposure System
    > Mail: 
    > Created Time: 2025
    > Description: AE参数到I2C写入的桥接模块
    >              将自动曝光参数转换为I2C写入序列
 ************************************************************************/
`timescale 1 ns / 1 ps

/*
 * AE to I2C Bridge Module
 * 功能：
 * 1. 接收AE模块输出的曝光时间和增益参数
 * 2. 将20位曝光值拆分为3个8位寄存器写入序列
 * 3. 通过config_data接口发送到I2C控制器
 * 
 * AD2020寄存器地址：
 * - 0x304A: SHUTTER0[19:16]
 * - 0x3049: SHUTTER0[15:8]
 * - 0x3048: SHUTTER0[7:0]
 * - 0x3110: Digital Gain
 */

module isp_ae_i2c_bridge
(
	input clk,                                // 系统时钟
	input rst_n,                              // 复位信号
	
	// AE参数输入接口
	input ae_param_update,                    // AE参数更新触发（脉冲信号）
	input [19:0] ae_exposure_time,            // 20位曝光时间值
	input [7:0] ae_gain_value,                // 8位增益值
	
	// I2C写入接口（连接到i2c_timing_ctrl_16bit的config接口）
	output reg config_data_valid,             // 数据有效信号
	output reg [23:0] config_data,            // 配置数据 {addr_h, addr_l, data}
	
	// 状态输出
	output reg i2c_busy                       // I2C写入忙标志
);

	// =========================================================================
	// 状态机定义
	// =========================================================================
	localparam IDLE        = 3'd0;            // 空闲状态
	localparam WRITE_3048  = 3'd1;            // 写入0x3048（SHUTTER0低8位）
	localparam WRITE_3049  = 3'd2;            // 写入0x3049（SHUTTER0中8位）
	localparam WRITE_304A  = 3'd3;            // 写入0x304A（SHUTTER0高4位）
	localparam WRITE_3110  = 3'd4;            // 写入0x3110（增益）
	localparam WAIT_DONE   = 3'd5;            // 等待写入完成
	
	reg [2:0] state, next_state;
	
	// =========================================================================
	// 参数寄存器
	// =========================================================================
	reg [19:0] exposure_reg;                  // 曝光值寄存器
	reg [7:0] gain_reg;                       // 增益值寄存器
	
	// 拆分曝光值为3个字节
	wire [7:0] shutter0_low  = exposure_reg[7:0];
	wire [7:0] shutter0_mid  = exposure_reg[15:8];
	wire [7:0] shutter0_high = {4'b0, exposure_reg[19:16]};
	
	// =========================================================================
	// 写入延迟计数器（每次写入之间插入延迟）
	// =========================================================================
	reg [3:0] delay_cnt;
	parameter WRITE_DELAY = 4'd10;            // 写入间隔（时钟周期）
	
	// =========================================================================
	// 参数捕获
	// =========================================================================
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			exposure_reg <= 20'd8;
			gain_reg <= 8'd32;
		end
		else if (ae_param_update && (state == IDLE)) begin
			exposure_reg <= ae_exposure_time;
			gain_reg <= ae_gain_value;
		end
	end
	
	// =========================================================================
	// 状态机：状态转移
	// =========================================================================
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			state <= IDLE;
		else
			state <= next_state;
	end
	
	// =========================================================================
	// 状态机：下一状态逻辑
	// =========================================================================
	always @(*) begin
		case (state)
			IDLE: begin
				if (ae_param_update)
					next_state = WRITE_304A;  // 先写高位
				else
					next_state = IDLE;
			end
			
			WRITE_304A: begin
				if (delay_cnt >= WRITE_DELAY)
					next_state = WRITE_3049;
				else
					next_state = WRITE_304A;
			end
			
			WRITE_3049: begin
				if (delay_cnt >= WRITE_DELAY)
					next_state = WRITE_3048;
				else
					next_state = WRITE_3049;
			end
			
			WRITE_3048: begin
				if (delay_cnt >= WRITE_DELAY)
					next_state = WRITE_3110;
				else
					next_state = WRITE_3048;
			end
			
			WRITE_3110: begin
				if (delay_cnt >= WRITE_DELAY)
					next_state = WAIT_DONE;
				else
					next_state = WRITE_3110;
			end
			
			WAIT_DONE: begin
				if (delay_cnt >= WRITE_DELAY)
					next_state = IDLE;
				else
					next_state = WAIT_DONE;
			end
			
			default: next_state = IDLE;
		endcase
	end
	
	// =========================================================================
	// 状态机：输出逻辑
	// =========================================================================
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			config_data_valid <= 0;
			config_data <= 24'h0;
			delay_cnt <= 0;
			i2c_busy <= 0;
		end
		else begin
			case (state)
				IDLE: begin
					config_data_valid <= 0;
					config_data <= 24'h0;
					delay_cnt <= 0;
					i2c_busy <= 0;
				end
				
				WRITE_304A: begin
					i2c_busy <= 1;
					if (delay_cnt == 0) begin
						// 发送写入命令：0x304A = shutter0_high
						config_data_valid <= 1;
						config_data <= {16'h304A, shutter0_high};
						delay_cnt <= delay_cnt + 1;
					end
					else if (delay_cnt < WRITE_DELAY) begin
						config_data_valid <= 0;
						delay_cnt <= delay_cnt + 1;
					end
					else begin
						delay_cnt <= 0;
					end
				end
				
				WRITE_3049: begin
					if (delay_cnt == 0) begin
						// 发送写入命令：0x3049 = shutter0_mid
						config_data_valid <= 1;
						config_data <= {16'h3049, shutter0_mid};
						delay_cnt <= delay_cnt + 1;
					end
					else if (delay_cnt < WRITE_DELAY) begin
						config_data_valid <= 0;
						delay_cnt <= delay_cnt + 1;
					end
					else begin
						delay_cnt <= 0;
					end
				end
				
				WRITE_3048: begin
					if (delay_cnt == 0) begin
						// 发送写入命令：0x3048 = shutter0_low（触发更新）
						config_data_valid <= 1;
						config_data <= {16'h3048, shutter0_low};
						delay_cnt <= delay_cnt + 1;
					end
					else if (delay_cnt < WRITE_DELAY) begin
						config_data_valid <= 0;
						delay_cnt <= delay_cnt + 1;
					end
					else begin
						delay_cnt <= 0;
					end
				end
				
				WRITE_3110: begin
					if (delay_cnt == 0) begin
						// 发送写入命令：0x3110 = gain_reg
						config_data_valid <= 1;
						config_data <= {16'h3110, gain_reg};
						delay_cnt <= delay_cnt + 1;
					end
					else if (delay_cnt < WRITE_DELAY) begin
						config_data_valid <= 0;
						delay_cnt <= delay_cnt + 1;
					end
					else begin
						delay_cnt <= 0;
					end
				end
				
				WAIT_DONE: begin
					config_data_valid <= 0;
					if (delay_cnt < WRITE_DELAY)
						delay_cnt <= delay_cnt + 1;
					else
						delay_cnt <= 0;
				end
				
				default: begin
					config_data_valid <= 0;
					config_data <= 24'h0;
					delay_cnt <= 0;
					i2c_busy <= 0;
				end
			endcase
		end
	end

endmodule

