/*************************************************************************
    > File Name: isp_ae_controller.v
    > Author: AE Control System
    > Created Time: 2025
    > Description: 自动曝光控制器 - 快速收敛与快速响应
    >              采用分段式PID控制算法
 ************************************************************************/
`timescale 1 ns / 1 ps

/*
 * ISP - Auto Exposure Controller
 * 特性：
 * 1. 分段式控制：大误差快速响应，小误差精细调节
 * 2. 曝光优先策略：先调曝光时间，后调增益（降低噪声）
 * 3. 防震荡机制：引入死区和阻尼
 * 4. 快速收敛：自适应步长
 */

module isp_ae_controller
#(
	parameter TARGET_LUM = 120,           // 目标亮度 (0-255)
	parameter LUM_TOLERANCE = 8,          // 亮度容忍度（死区）
	parameter MIN_EXPOSURE = 20'd8,       // 最小曝光时间
	parameter MAX_EXPOSURE = 20'd2000,    // 最大曝光时间
	parameter MIN_GAIN = 8'd16,           // 最小增益 (1.0x)
	parameter MAX_GAIN = 8'd128,          // 最大增益 (8.0x)
	parameter FAST_STEP_THR = 40,         // 快速调节阈值
	parameter INIT_EXPOSURE = 20'd500,    // 初始曝光时间
	parameter INIT_GAIN = 8'd32           // 初始增益 (2.0x)
)
(
	input clk,
	input rst_n,
	
	// 来自统计模块的输入
	input stat_done,                      // 统计完成标志（1 cycle脉冲）
	input [31:0] stat_cnt,                // 统计像素数量
	input [31:0] stat_sum,                // 统计像素和
	
	// AE使能控制
	input ae_enable,                      // AE使能开关
	input [7:0] target_lum_in,            // 外部目标亮度输入（可选）
	
	// 输出到I2C桥接模块
	output reg ae_param_update,           // 参数更新脉冲
	output reg [19:0] ae_exposure_time,   // 曝光时间
	output reg [7:0] ae_gain_value,       // 增益值
	
	// 调试输出
	output reg [7:0] current_lum,         // 当前平均亮度
	output reg [7:0] ae_state             // AE状态（调试用）
);

	// =========================================================================
	// 状态定义
	// =========================================================================
	localparam IDLE          = 8'd0;
	localparam CALC_LUM      = 8'd1;      // 计算平均亮度
	localparam CHECK_ERROR   = 8'd2;      // 检查误差
	localparam ADJUST_FAST   = 8'd3;      // 快速调节（大误差）
	localparam ADJUST_FINE   = 8'd4;      // 精细调节（小误差）
	localparam UPDATE_PARAM  = 8'd5;      // 更新参数
	localparam WAIT_SETTLE   = 8'd6;      // 等待稳定
	
	reg [7:0] state, next_state;
	
	// =========================================================================
	// 内部寄存器
	// =========================================================================
	reg [7:0] avg_lum;                    // 平均亮度
	reg signed [9:0] lum_error;           // 亮度误差（带符号）
	reg [19:0] exposure_temp;             // 临时曝光值
	reg [7:0] gain_temp;                  // 临时增益值
	reg [7:0] target_lum_reg;             // 目标亮度寄存器
	
	// 稳定计数器（防止频繁调节）
	reg [3:0] settle_cnt;
	parameter SETTLE_TIME = 4'd3;         // 等待3帧后再次调节
	
	// 收敛检测
	reg [3:0] converged_cnt;              // 连续收敛计数
	parameter CONVERGED_THR = 4'd5;       // 连续5帧认为收敛
	
	// =========================================================================
	// 目标亮度设定
	// =========================================================================
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			target_lum_reg <= TARGET_LUM;
		else if (target_lum_in != 0)      // 允许外部设置目标亮度
			target_lum_reg <= target_lum_in;
	end
	
	// =========================================================================
	// 除法器：计算平均亮度（优化为移位近似）
	// =========================================================================
	reg [31:0] lum_sum_reg;
	reg [31:0] lum_cnt_reg;
	
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			lum_sum_reg <= 0;
			lum_cnt_reg <= 0;
		end
		else if (stat_done) begin
			lum_sum_reg <= stat_sum;
			lum_cnt_reg <= stat_cnt;
		end
	end
	
	// 简化除法：avg_lum = sum / cnt
	// 使用查找表或迭代除法器，这里用简化计算
	wire [31:0] lum_quotient = (lum_cnt_reg != 0) ? (lum_sum_reg / lum_cnt_reg) : 0;
	
	// 在等待阶段使用最新统计触发重新评估（通过跳转到 CALC_LUM 实现）
	
	// =========================================================================
	// 状态机
	// =========================================================================
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			state <= IDLE;
		else
			state <= next_state;
	end
	
	// 下一状态逻辑
	always @(*) begin
		case (state)
			IDLE: begin
				if (stat_done && ae_enable)
					next_state = CALC_LUM;
				else
					next_state = IDLE;
			end
			
			CALC_LUM: begin
				next_state = CHECK_ERROR;
			end
			
			CHECK_ERROR: begin
				if (lum_error > FAST_STEP_THR || lum_error < -FAST_STEP_THR)
					next_state = ADJUST_FAST;   // 大误差，快速调节
				else if (lum_error > LUM_TOLERANCE || lum_error < -LUM_TOLERANCE)
					next_state = ADJUST_FINE;   // 小误差，精细调节
				else
					next_state = WAIT_SETTLE;   // 已收敛，等待
			end
			
			ADJUST_FAST: begin
				next_state = UPDATE_PARAM;
			end
			
			ADJUST_FINE: begin
				next_state = UPDATE_PARAM;
			end
			
			UPDATE_PARAM: begin
				next_state = WAIT_SETTLE;
			end
			
			WAIT_SETTLE: begin
				// 在等待阶段，若收到新一帧统计，直接进入 CALC_LUM 以用最新数据重评估
				if (stat_done)
					next_state = CALC_LUM;
				else if (settle_cnt >= SETTLE_TIME)
					next_state = IDLE;
				else
					next_state = WAIT_SETTLE;
			end
			
			default: next_state = IDLE;
		endcase
	end
	
	// 输出逻辑
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			ae_exposure_time <= INIT_EXPOSURE;
			ae_gain_value <= INIT_GAIN;
			ae_param_update <= 0;
			current_lum <= 0;
			ae_state <= IDLE;
			avg_lum <= 0;
			lum_error <= 0;
			exposure_temp <= INIT_EXPOSURE;
			gain_temp <= INIT_GAIN;
			settle_cnt <= 0;
			converged_cnt <= 0;
		end
		else begin
			ae_state <= state;
			ae_param_update <= 0;  // 默认不更新
			
			case (state)
				IDLE: begin
					settle_cnt <= 0;
				end
				
				CALC_LUM: begin
					// 计算平均亮度
					avg_lum <= lum_quotient[7:0];
					current_lum <= lum_quotient[7:0];
				end
				
				CHECK_ERROR: begin
					// 计算误差（目标 - 当前）
					lum_error <= $signed({1'b0, target_lum_reg}) - $signed({1'b0, avg_lum});
					exposure_temp <= ae_exposure_time;
					gain_temp <= ae_gain_value;
				end
				
				ADJUST_FAST: begin
					// 快速调节：大步长
					if (lum_error > 0) begin
						// 过暗，增加曝光
						if (exposure_temp < MAX_EXPOSURE) begin
							// 优先增加曝光时间（步长：当前值的25%）
							exposure_temp <= exposure_temp + (exposure_temp >> 2);
							if (exposure_temp + (exposure_temp >> 2) > MAX_EXPOSURE)
								exposure_temp <= MAX_EXPOSURE;
						end
						else if (gain_temp < MAX_GAIN) begin
							// 曝光时间已达上限，增加增益
							gain_temp <= gain_temp + (gain_temp >> 2);
							if (gain_temp + (gain_temp >> 2) > MAX_GAIN)
								gain_temp <= MAX_GAIN;
						end
					end
					else begin
						// 过亮，减少曝光
						if (gain_temp > MIN_GAIN) begin
							// 优先减少增益
							gain_temp <= gain_temp - (gain_temp >> 2);
							if (gain_temp < MIN_GAIN + (gain_temp >> 2))
								gain_temp <= MIN_GAIN;
						end
						else if (exposure_temp > MIN_EXPOSURE) begin
							// 增益已达下限，减少曝光时间
							exposure_temp <= exposure_temp - (exposure_temp >> 2);
							if (exposure_temp < MIN_EXPOSURE + (exposure_temp >> 2))
								exposure_temp <= MIN_EXPOSURE;
						end
					end
					converged_cnt <= 0;  // 重置收敛计数
				end
				
				ADJUST_FINE: begin
					// 精细调节：小步长
					if (lum_error > 0) begin
						// 过暗，增加曝光（步长：当前值的6.25%）
						if (exposure_temp < MAX_EXPOSURE) begin
							exposure_temp <= exposure_temp + (exposure_temp >> 4);
							if (exposure_temp + (exposure_temp >> 4) > MAX_EXPOSURE)
								exposure_temp <= MAX_EXPOSURE;
						end
						else if (gain_temp < MAX_GAIN) begin
							gain_temp <= gain_temp + (gain_temp >> 4);
							if (gain_temp + (gain_temp >> 4) > MAX_GAIN)
								gain_temp <= MAX_GAIN;
						end
					end
					else begin
						// 过亮，减少曝光
						if (gain_temp > MIN_GAIN) begin
							gain_temp <= gain_temp - (gain_temp >> 4);
							if (gain_temp < MIN_GAIN + (gain_temp >> 4))
								gain_temp <= MIN_GAIN;
						end
						else if (exposure_temp > MIN_EXPOSURE) begin
							exposure_temp <= exposure_temp - (exposure_temp >> 4);
							if (exposure_temp < MIN_EXPOSURE + (exposure_temp >> 4))
								exposure_temp <= MIN_EXPOSURE;
						end
					end
					converged_cnt <= 0;
				end
				
				UPDATE_PARAM: begin
					// 更新输出参数
					ae_exposure_time <= exposure_temp;
					ae_gain_value <= gain_temp;
					ae_param_update <= 1;  // 发送更新脉冲
				end
				
				WAIT_SETTLE: begin
					// 等待稳定
					if (lum_error <= LUM_TOLERANCE && lum_error >= -LUM_TOLERANCE) begin
						converged_cnt <= converged_cnt + 1;
					end
					
					if (settle_cnt < SETTLE_TIME)
						settle_cnt <= settle_cnt + 1;
				end
				
				default: begin
					// Do nothing
				end
			endcase
		end
	end

endmodule

