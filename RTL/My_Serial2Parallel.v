`timescale 10ps/1ps
`include "global_param.v"

module My_Serial2Parallel #(parameter DATA_WIDTH = 8, LOG2_DATA_WIDTH = $clog2(DATA_WIDTH)) (
    input                              i_clk,
    input                              i_rstn,
    input                              i_ena,

    input      [LOG2_DATA_WIDTH-1 : 0] i_data_len,
    input                              i_data,

    output                             o_valid,
    output reg [DATA_WIDTH-1 : 0]      o_data
    );

    reg [LOG2_DATA_WIDTH : 0] cnt;

    always @(posedge i_clk) begin
        if (~i_rstn) begin
            cnt <= {(LOG2_DATA_WIDTH+1){1'b0}};
        end else if (i_ena) begin
            if (o_valid) begin
                cnt <= {{LOG2_DATA_WIDTH{1'b0}}, 1'b1};
            end else begin
                cnt <= cnt + `ONE(LOG2_DATA_WIDTH);
            end
        end
    end

    always @(posedge i_clk) begin
        if (~i_rstn) begin
            o_data <= {DATA_WIDTH{1'b0}};
        end else if (i_ena) begin
            o_data <= {o_data[DATA_WIDTH-2 : 0], i_data};
        end
    end

    assign o_valid = (cnt == i_data_len) & i_ena;

endmodule
