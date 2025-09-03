`include "global_param.v"

module My_Mux1_2 #(parameter DATA_WIDTH = 48) (
    input  [DATA_WIDTH-1 : 0]   i_in,
    input                       i_sel,
    output [2*DATA_WIDTH-1 : 0] o_out
    );

    reg [DATA_WIDTH-1 : 0] out0, out1;

    assign o_out = {out1, out0};

    always @(*) begin
        case (i_sel)
            1'd0: {out0, out1}    = {i_in, `ZERO(DATA_WIDTH)};
            1'd1: {out0, out1}    = {`ZERO(DATA_WIDTH), i_in};
            default: {out0, out1} = `ZERO(4*DATA_WIDTH);
        endcase
    end

endmodule