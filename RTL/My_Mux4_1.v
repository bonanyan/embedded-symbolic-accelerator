`include "global_param.v"

module My_Mux4_1 #(parameter DATA_WIDTH = 48) (
    input      [4*DATA_WIDTH-1 : 0] i_in,
    input      [1:0]                i_sel,
    output reg [DATA_WIDTH-1 : 0]   o_out
    );

    wire [DATA_WIDTH-1 : 0] in0, in1, in2, in3;

    assign {in3, in2, in1, in0} = i_in;

    always @(*) begin
        case (i_sel)
            2'd0:    o_out = in0;
            2'd1:    o_out = in1;
            2'd2:    o_out = in2;
            2'd3:    o_out = in3;
            default: o_out = `ZERO(DATA_WIDTH);
        endcase
    end

endmodule