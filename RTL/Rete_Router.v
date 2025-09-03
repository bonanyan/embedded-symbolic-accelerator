`timescale 10ps/1ps

module Rete_Router #(parameter COND_NUM = 16) (
    input [COND_NUM-1 : 0] i_act_req,   // r-activation request from alpha net
    input i_l_act_done, // whether left activation is finished (i.e. no node is l-activating)
    output [COND_NUM-1 : 0] o_r_act // r-activation signal for beta nodes
    );

    assign o_r_act[COND_NUM-1] = i_act_req[COND_NUM-1];
    genvar g1;
    generate
        for (g1 = COND_NUM - 2; g1 >= 0; g1 = g1 - 1) begin: gen_o_r_act
            assign o_r_act[g1] = i_l_act_done & i_act_req[g1] & ~|o_r_act[COND_NUM-1 : g1+1];
        end
    endgenerate

endmodule
