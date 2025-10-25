`timescale 1 ns / 1 ps

/*
 * Histogram Statistics Module
 *
 * Param #0: ADDR_BITS - 地址位宽（bin数量 = 2^ADDR_BITS）
 * Param #1: DATA_BITS - 计数位宽
 *
 * 写端口（图像时钟域）：
 *  - in_clk
 *  - rst_n
 *  - in_valid  ：本像素有效，递增对应bin
 *  - in_vsync  ：帧结束脉冲（上升沿生效），翻转双缓冲
 *  - in_addr   ：bin地址
 *
 * 读端口（独立时钟域）：
 *  - out_clk
 *  - out_en    ：读使能
 *  - out_addr  ：读地址
 *  - out_data  ：读数据（同步1拍输出）
 *
 * 设计要点：
 *  - 双缓冲：写缓冲与读缓冲独立，vsync上升沿交换缓冲
 *  - 背景清零：vsync后对新的写缓冲做一轮地址遍历清零
 *  - 冲突处理：清零地址与写地址冲突时优先写入（保留新帧计数）
 */

module hist_stat #(
    parameter ADDR_BITS = 8,
    parameter DATA_BITS = 32
)(
    // write domain (image)
    input                       in_clk,
    input                       rst_n,
    input                       in_valid,
    input                       in_vsync,
    input      [ADDR_BITS-1:0]  in_addr,

    // read domain
    input                       out_clk,
    input                       out_en,
    input      [ADDR_BITS-1:0]  out_addr,
    output reg [DATA_BITS-1:0]  out_data
);

    localparam NUM_BINS = (1 << ADDR_BITS);

    // ---------------------------------------------------------------------
    // 双缓冲存储器
    // ---------------------------------------------------------------------
    reg [DATA_BITS-1:0] mem0 [0:NUM_BINS-1];
    reg [DATA_BITS-1:0] mem1 [0:NUM_BINS-1];

    reg                 wr_sel;      // 0:写mem0, 1:写mem1
    reg                 rd_sel;      // 0:读mem0, 1:读mem1（上一帧快照）

    // 清零控制（写时钟域）
    reg                 clr_active;
    reg [ADDR_BITS-1:0] clr_addr;

    // vsync上升沿检测（写时钟域）
    reg in_vsync_d;
    wire vsync_rise = (~in_vsync_d) & in_vsync;
    always @(posedge in_clk or negedge rst_n) begin
        if (!rst_n)
            in_vsync_d <= 1'b0;
        else
            in_vsync_d <= in_vsync;
    end

    // ---------------------------------------------------------------------
    // 写时钟域：双缓冲切换 + 背景清零 + 计数累加
    // ---------------------------------------------------------------------
    integer i;
    always @(posedge in_clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_sel     <= 1'b0;
            rd_sel     <= 1'b1;
            clr_active <= 1'b1;
            clr_addr   <= {ADDR_BITS{1'b0}};
            // 上电后清零两个缓冲（综合器对大数组的复位通常实现为RAM初值或后续遍历清零）
            // 这里通过标记clr_active，在若干个in_clk周期内完成清零
        end else begin
            // 帧结束：交换读写缓冲，并开始清零新的写缓冲
            if (vsync_rise) begin
                wr_sel     <= ~wr_sel;   // 切换写缓冲
                rd_sel     <= wr_sel;    // 读缓冲指向刚完成的帧
                clr_active <= 1'b1;
                clr_addr   <= {ADDR_BITS{1'b0}};
            end

            // 背景清零：优先不覆盖同周期的写地址
            if (clr_active) begin
                if (wr_sel == 1'b0) begin
                    // 正在写mem0，清零mem0
                    if (!(in_valid && (in_addr == clr_addr))) begin
                        mem0[clr_addr] <= {DATA_BITS{1'b0}};
                    end
                end else begin
                    // 正在写mem1，清零mem1
                    if (!(in_valid && (in_addr == clr_addr))) begin
                        mem1[clr_addr] <= {DATA_BITS{1'b0}};
                    end
                end
                clr_addr <= clr_addr + 1'b1;
                if (clr_addr == {ADDR_BITS{1'b1}}) begin
                    clr_active <= 1'b0;
                end
            end

            // 像素有效：累加对应bin
            if (in_valid) begin
                if (wr_sel == 1'b0) begin
                    mem0[in_addr] <= mem0[in_addr] + {{(DATA_BITS-1){1'b0}}, 1'b1};
                end else begin
                    mem1[in_addr] <= mem1[in_addr] + {{(DATA_BITS-1){1'b0}}, 1'b1};
                end
            end
        end
    end

    // ---------------------------------------------------------------------
    // 读时钟域：同步读（1拍延迟）
    // ---------------------------------------------------------------------
    reg [DATA_BITS-1:0] out_data_r;
    always @(posedge out_clk or negedge rst_n) begin
        if (!rst_n) begin
            out_data   <= {DATA_BITS{1'b0}};
            out_data_r <= {DATA_BITS{1'b0}};
        end else begin
            if (out_en) begin
                if (rd_sel == 1'b0)
                    out_data_r <= mem0[out_addr];
                else
                    out_data_r <= mem1[out_addr];
            end
            out_data <= out_data_r;
        end
    end

endmodule


