`timescale 10ps/1ps
`include "global_param.v"

module Rete_Rule #(parameter COND_NUM = 16, LOG2_COND_NUM = 4,
                             TOKEN_NUM = 64, LOG2_TOKEN_NUM = 6,
                             ACT_NUM = 64, LOG2_ACT_NUM = 6,
                             AMEM_ADDR_WIDTH = 6) (
    input i_clk,
    input i_rstn,

    // for condition initialization
    input i_cond_init,  // write conditions to nodes
    input [LOG2_COND_NUM-1 : 0] i_cond_num, // the position of the cond in the rule
    input i_last_cond,  // whether this condition is the last cond in the rule in initializing
    input i_neg_cond,   // whether this condition is an negated conditions
    input [3*(`WMU_WL+1)-1 : 0] i_cond, // the condition
    input [`EXTEND_COND_ID_WL+`WMU_WL : 0] i_ext_cond,  // the extend condition    

    // for action initialization
    input i_act_init,   // write actions
    input [`LOG2_MAX_RULE_NUM-1 : 0] i_rule_num,    // the number of this rule
    input i_elab_appl,  // 0-elaboration rule, 1-application rule
    input [LOG2_ACT_NUM-1 : 0] i_act_num,  // the position of the action in the rule
    input i_last_act,   // whether this action is the last action in the rule in initializing
    input [4*(`WMU_WL+1)+`MATH_FLAG_WL : 0] i_action, // the action

    // for WME Buffer to inform Rete about the change of WME
    input i_act,        // whether an activation of alpha node is needed
    input i_del_add,    // delete or add a WME
    input [3*`WMU_WL-1 : 0] i_wme,  // the newly added/deleted WME
    output o_next_wme,  // whether next change of wme can be fed into the rete net

    // for Action Moduel to inform WME Buffer about the change of WME
    input i_new_round,  // if a rule instantiation is retracted in the same round of buffer feed when it is fired, even apply rule should retract
    input i_new_cycle,  // Soar is entering a new cycle, update opr_num_f
    input i_ack,        // whether this WME has been buffered
    output o_wme_chng,  // one WME has been added/deleted
    output o_del_add,   // delete or add a WME
    output [3*`WMU_WL-1 : 0] o_wme  // the newly added/deleted WME
    );

    // ports between Rete_Net and Rete_Act
    wire [LOG2_COND_NUM-1 : 0] rete_i_addr_c;
    wire rete_i_act_ack, rete_o_retract, rete_o_fire;
    wire [3*`WMU_WL-1 : 0] rete_o_bmem_wme;
    wire [LOG2_TOKEN_NUM-1 : 0] rete_o_addr_t;

    Rete_Net #(.AMEM_ADDR_WIDTH(AMEM_ADDR_WIDTH), .COND_NUM(COND_NUM), .LOG2_COND_NUM(LOG2_COND_NUM),
               .TOKEN_NUM(TOKEN_NUM), .LOG2_TOKEN_NUM(LOG2_TOKEN_NUM)) u_Rete_Net(
        .i_clk       ( i_clk ),
        .i_rstn      ( i_rstn ),
        .i_init      ( i_cond_init ),
        .i_cond_num  ( i_cond_num[LOG2_COND_NUM-1 : 0] ),
        .i_last_cond ( i_last_cond ),
        .i_neg_cond  ( i_neg_cond ),
        .i_cond      ( i_cond[3*(`WMU_WL+1)-1 : 0] ),
        .i_ext_cond  ( i_ext_cond[`EXTEND_COND_ID_WL+`WMU_WL : 0] ),
        .i_act       ( i_act ),
        .i_del_add   ( i_del_add ),
        .i_chng_wme  ( i_wme[3*`WMU_WL-1 : 0] ),
        .o_next_wme  ( o_next_wme ),
        .i_addr_c    ( rete_i_addr_c[LOG2_COND_NUM-1 : 0] ),
        .i_act_ack   ( rete_i_act_ack ),
        .o_bmem_wme  ( rete_o_bmem_wme[3*`WMU_WL-1 : 0] ),
        .o_addr_t    ( rete_o_addr_t[LOG2_TOKEN_NUM-1 : 0] ),
        .o_retract   ( rete_o_retract ),
        .o_fire      ( rete_o_fire )
    );

    Rete_Act #(.COND_NUM(COND_NUM), .LOG2_COND_NUM(LOG2_COND_NUM),
               .TOKEN_NUM(TOKEN_NUM), .LOG2_TOKEN_NUM(LOG2_TOKEN_NUM),
               .ACT_NUM(ACT_NUM), .LOG2_ACT_NUM(LOG2_ACT_NUM)) u_Rete_Act(
        .i_clk       ( i_clk ),
        .i_rstn      ( i_rstn ),
        .i_init      ( i_act_init ),
        .i_rule_num  ( i_rule_num[`LOG2_MAX_RULE_NUM-1 : 0] ),
        .i_elab_appl ( i_elab_appl ),
        .i_act_num   ( i_act_num[LOG2_ACT_NUM-1 : 0] ),
        .i_last_act  ( i_last_act ),
        .i_act       ( i_action[4*(`WMU_WL+1)+`MATH_FLAG_WL : 0] ),
        .i_bmem_wme  ( rete_o_bmem_wme[3*`WMU_WL-1 : 0] ),
        .i_addr_t    ( rete_o_addr_t[LOG2_TOKEN_NUM-1 : 0] ),
        .i_retract   ( rete_o_retract ),
        .i_fire      ( rete_o_fire ),
        .o_addr_c    ( rete_i_addr_c[LOG2_COND_NUM-1 : 0] ),
        .o_act_ack   ( rete_i_act_ack ),
        .i_new_round ( i_new_round ),
        .i_new_cycle ( i_new_cycle ),
        .i_ack       ( i_ack ),
        .o_wme_chng  ( o_wme_chng ),
        .o_del_add   ( o_del_add  ),
        .o_wme       ( o_wme[3*`WMU_WL-1 : 0] )
    );

endmodule
