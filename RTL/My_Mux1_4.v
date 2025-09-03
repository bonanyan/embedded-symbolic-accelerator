`include "global_param.v"

module My_Mux1_4 #(parameter DATA_WIDTH = 48) (
    input  [DATA_WIDTH-1 : 0]   i_in,
    input  [1:0]                i_sel,
    output [4*DATA_WIDTH-1 : 0] o_out
    );

    reg [DATA_WIDTH-1 : 0] out0, out1, out2, out3;

    assign o_out = {out3, out2, out1, out0};

    always @(*) begin
        case (i_sel)
            2'd0: {out0, out1, out2, out3}    = {i_in, `ZERO(DATA_WIDTH), `ZERO(DATA_WIDTH), `ZERO(DATA_WIDTH)};
            2'd1: {out0, out1, out2, out3}    = {`ZERO(DATA_WIDTH), i_in, `ZERO(DATA_WIDTH), `ZERO(DATA_WIDTH)};
            2'd2: {out0, out1, out2, out3}    = {`ZERO(DATA_WIDTH), `ZERO(DATA_WIDTH), i_in, `ZERO(DATA_WIDTH)};
            2'd3: {out0, out1, out2, out3}    = {`ZERO(DATA_WIDTH), `ZERO(DATA_WIDTH), `ZERO(DATA_WIDTH), i_in};
            default: {out0, out1, out2, out3} = `ZERO(4*DATA_WIDTH);
        endcase
    end

endmodule