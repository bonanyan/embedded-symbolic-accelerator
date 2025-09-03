`timescale 10ps/1ps
`include "global_param.v"

module Rete_Alpha_Net #(parameter AMEM_ADDR_WIDTH = 4, COND_NUM = 16, LOG2_COND_NUM = 4) (
    input i_clk,
    input i_rstn,

    // ports for initialization
    input i_init,       // write condition to alpha nodes
    input [LOG2_COND_NUM-1 : 0] i_cond_num,   // the position of the cond in the rule
    input [3*`WMU_WL-1 : 0] i_wme_test,   // the wme_test to write in initialization
    input [`EXTEND_COND_ID_WL+`WMU_WL-1 : 0] i_ext_cond,    // the extend condition

    // ports for tell change of WME
    input i_act,        // whether an activation of alpha node is needed
    input i_del_add,    // delete or add a WME
    input [3*`WMU_WL-1 : 0] i_chng_wme,  // the newly added/deleted WME

    // ports for beta nodes
    input [COND_NUM-1 : 0] i_act_ack,    // whether an activation request of its successor beta node is acknowledged
    input [COND_NUM*AMEM_ADDR_WIDTH-1 : 0] i_addr,   // for beta nodes to read alpha memory
    output [COND_NUM-1 : 0] o_act_req,   // request to activate its successor beta node
    output [COND_NUM-1 : 0] o_del_add,   // the activation of beta node is to delete or add a WME
    output [COND_NUM*3*`WMU_WL-1 : 0] o_wme // the new WME to activate beta node, or the WME corresponding to i_addr
    );

    wire [COND_NUM-1 : 0] anod_i_init;
    genvar g1;
    generate
        for (g1 = 0; g1 < COND_NUM; g1 = g1 + 1) begin: gen_anod_i_init
            assign anod_i_init[g1] = i_init & (i_cond_num == g1);
        end
    endgenerate
    Rete_Alpha_Node #(.AMEM_ADDR_WIDTH(AMEM_ADDR_WIDTH)) u_Rete_Alpha_Node[COND_NUM-1 : 0](
        .i_clk      ( i_clk ),
        .i_rstn     ( i_rstn ),
        .i_init     ( anod_i_init[COND_NUM-1 : 0] ),
        .i_wme_test ( i_wme_test[3*`WMU_WL-1 : 0] ),
        .i_ext_cond ( i_ext_cond[`EXTEND_COND_ID_WL+`WMU_WL-1 : 0] ),
        .i_act      ( i_act ),
        .i_del_add  ( i_del_add ),
        .i_chng_wme ( i_chng_wme[3*`WMU_WL-1 : 0] ),
        .i_act_ack  ( i_act_ack[COND_NUM-1 : 0] ),
        .i_addr     ( i_addr[COND_NUM*AMEM_ADDR_WIDTH-1 : 0] ),
        .o_act_req  ( o_act_req[COND_NUM-1 : 0] ),
        .o_del_add  ( o_del_add[COND_NUM-1 : 0] ),
        .o_wme      ( o_wme[COND_NUM*3*`WMU_WL-1 : 0] )
    );

endmodule
