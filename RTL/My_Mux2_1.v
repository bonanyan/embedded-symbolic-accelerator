`include "global_param.v"

module My_Mux2_1 #(parameter DATA_WIDTH = 48) (
    input      [2*DATA_WIDTH-1 : 0] i_in,
    input                           i_sel,
    output reg [DATA_WIDTH-1 : 0]   o_out
    );

    wire [DATA_WIDTH-1 : 0] in0, in1;

    assign {in1, in0} = i_in;

    always @(*) begin
        case (i_sel)
            1'd0:    o_out = in0;
            1'd1:    o_out = in1;
            default: o_out = `ZERO(DATA_WIDTH);
        endcase
    end

endmodule