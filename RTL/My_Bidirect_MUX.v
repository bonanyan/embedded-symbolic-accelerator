`timescale 10ps/1ps

module My_Bidirect_MUX #(parameter A_WIDTH = 49, A_CHANNEL = 32, B_WIDTH = 1, LOG2_A_CHANNEL = 5) (
    input i_clk,
    input i_rstn,

    // for A port
    input [A_CHANNEL-1 : 0] i_a_req,
    input [A_CHANNEL*A_WIDTH-1 : 0] i_a_data,
    output [A_CHANNEL*B_WIDTH-1 : 0] o_b_data,

    // for B port
    input [B_WIDTH-1 : 0] i_b_data,
    output o_a_req,
    output [A_WIDTH-1 : 0] o_a_data
    );

    // decompose i_a_data and o_b_data by channel
        wire [A_WIDTH-1 : 0] i_a_data_ch [A_CHANNEL-1 : 0];
        wire [B_WIDTH-1 : 0] o_b_data_ch [A_CHANNEL-1 : 0];
        genvar g1;
        generate
            for (g1 = 0; g1 < A_CHANNEL; g1 = g1 + 1) begin: gen_data
                assign i_a_data_ch[g1] = i_a_data[(g1+1)*A_WIDTH-1 : g1*A_WIDTH];
                assign o_b_data[(g1+1)*B_WIDTH-1 : g1*B_WIDTH] = o_b_data_ch[g1];
            end
        endgenerate

    reg [LOG2_A_CHANNEL-1 : 0] ch_ptr;
    wire [LOG2_A_CHANNEL-1 : 0] next_ch_ptr;
    wire no_a_req;

    wire cur_i_a_req;
    wire [A_WIDTH-1 : 0] cur_i_a_data;

    // set o_b_data_ch, cur_i_a_req, cur_i_a_data
        genvar g2;
        generate
            for (g2 = 0; g2 < A_CHANNEL; g2 = g2 + 1) begin: gen_b_ch
                assign o_b_data_ch[g2] = (ch_ptr == g2) ? i_b_data : {B_WIDTH{1'b0}};
            end
        endgenerate
        assign cur_i_a_req = i_a_req[ch_ptr];
        genvar g3;
        generate
            for (g3 = 0; g3 < A_WIDTH; g3 = g3 + 1) begin: gen_a_ch
                assign cur_i_a_data[g3] = i_a_data_ch[ch_ptr][g3]; 
            end
        endgenerate

    // set next_ch_ptr, no_a_req
        reg [A_CHANNEL-1 : 0] a_req_mask; // to ignore lower bits when deciding next_ch_ptr
        wire no_a_req_n;
        always @(*) begin: set_a_req_mask
            reg [LOG2_A_CHANNEL : 0] j;
            for (j = 0; j < A_CHANNEL; j = j + 1) begin
                a_req_mask[j] = (j > ch_ptr);
            end
        end
        My_Priority_Encoder#(
            .IN_WIDTH   ( A_CHANNEL ), 
            .OUT_WIDTH  ( LOG2_A_CHANNEL ),
            .HIGH_FIRST ( 1'b0 ),   // the lower, the prior
            .ACTIVE     ( 1'b1 )    // high active
        )u_My_Priority_Encoder(
            .in         ( i_a_req[A_CHANNEL-1 : 0] & a_req_mask[A_CHANNEL-1 : 0] ),
            .out        ( next_ch_ptr[LOG2_A_CHANNEL-1 : 0] ),
            .out_valid  ( no_a_req_n )
        );
        assign no_a_req = ~no_a_req_n;

    // set ch_ptr
        always @(posedge i_clk) begin
            if (~i_rstn) begin
                ch_ptr <= {LOG2_A_CHANNEL{1'b0}};
            end else if (~cur_i_a_req) begin
                ch_ptr <= no_a_req ? {LOG2_A_CHANNEL{1'b0}} : next_ch_ptr;
            end
        end
    
    assign o_a_req = cur_i_a_req;
    assign o_a_data = cur_i_a_data;

endmodule
