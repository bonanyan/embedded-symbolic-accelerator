`timescale 10ps/1ps

module My_Ram_Async #(parameter ADDR_WIDTH = 10, DATA_WIDTH = 8) (
    input i_clk,
    input i_rstn,
    input i_wr1,                         // 端口1：RAM 读写控制，0-write，1-read
    input [ADDR_WIDTH - 1 : 0] i_addr1,  // 端口1：RAM 地址端口
    input [DATA_WIDTH - 1 : 0] i_data1,  // 端口1：RAM 数据输入
    output [DATA_WIDTH - 1 : 0] o_data1,    // 端口1：RAM 数据输出

    input [ADDR_WIDTH - 1 : 0] i_addr2,  // 端口2：RAM 地址端口
    output [DATA_WIDTH - 1 : 0] o_data2     // 端口2：RAM 数据输出（端口2只有读出功能）
    );

    reg [DATA_WIDTH-1 : 0] data [2**ADDR_WIDTH-1 : 0];

    // 端口1的写
    always @(posedge i_clk) begin
        if (~i_rstn) begin: reset
            reg [ADDR_WIDTH - 1 : 0] j;
            for (j = 0; j < 2**ADDR_WIDTH - 1; j = j + 1) begin
                data[j] <= 'd0;
            end
            data[2**ADDR_WIDTH - 1] <= 'd0;
        end
        if (~i_wr1) begin
            data[i_addr1] <= i_data1;
        end
    end
    
    assign o_data1 = data[i_addr1]; // 端口1的读
    assign o_data2 = (i_addr2 == i_addr1) ? i_data1 : data[i_addr2];    // 端口2的读，如果和端口1的写冲突，则读出写入后的值

endmodule
