`timescale 10ps/1ps
`include "global_param.v"

module Procedural_Mem #(parameter RULE_NUM = 2, LOG2_RULE_NUM = 1,
                                  COND_NUM = 16, LOG2_COND_NUM = 4,
                                  TOKEN_NUM = 64, LOG2_TOKEN_NUM = 6,
                                  ACT_NUM = 64, LOG2_ACT_NUM = 6,
                                  AMEM_ADDR_WIDTH = 6) (
// module Procedural_Mem #(parameter RULE_NUM = 4, LOG2_RULE_NUM = 2,
//                                   COND_NUM = 4, LOG2_COND_NUM = 2,
//                                   TOKEN_NUM = 4, LOG2_TOKEN_NUM = 2,
//                                   ACT_NUM = 4, LOG2_ACT_NUM = 2,
//                                   AMEM_ADDR_WIDTH = 2) (
    input i_clk,
    input i_rstn,

    input [`LOG2_MAX_RULE_NUM-1 : 0] i_min_rule_num, // rule number in this module begins from this number

    // for condition initialization
    input i_cond_init,  // write conditions to nodes
    input [`LOG2_MAX_RULE_NUM-1 : 0] i_cond_rule_num,   // the number of this rule
    input [LOG2_COND_NUM-1 : 0] i_cond_num,  // the position of the cond in the rule
    input i_last_cond,  // whether this condition is the last cond in the rule in initializing
    input i_neg_cond,   // whether this condition is an negated conditions
    input [3*(`WMU_WL+1)-1 : 0] i_cond, // the condition
    input [`EXTEND_COND_ID_WL+`WMU_WL : 0] i_ext_cond,  // the extend condition    

    // for action initialization
    input i_act_init,   // write actions
    input [`LOG2_MAX_RULE_NUM-1 : 0] i_act_rule_num,    // the number of this rule
    input i_elab_appl,  // 0-elaboration rule, 1-application rule
    input [LOG2_ACT_NUM-1 : 0] i_act_num,    // the position of the action in the rule
    input i_last_act,   // whether this action is the last action in the rule in initializing
    input [4*(`WMU_WL+1)+`MATH_FLAG_WL : 0] i_action, // the action

    // for WME Buffer to inform Rete about the change of WME
    input [2:0] i_phase,  // phase in Soar_Core, to judge if elaboration/application rules can fire
    input i_act,    // whether an activation of alpha node is needed
    input i_del_add,    // delete or add a WME
    input [3*`WMU_WL-1 : 0] i_wme,  // the newly added/deleted WME
    output o_next_wme,  // whether next change of wme can be fed into the rete net

    // for Action Moduel to inform WME Buffer about the change of WME
    input i_new_round, // if a rule instantiation is retracted in the same round of buffer feed when it is fired, even apply rule should retract
    input i_new_cycle, // Soar is entering a new cycle, update opr_num_f
    input i_ack,  // whether this WME has been buffered
    output o_wme_chng,    // one WME has been added/deleted
    output o_del_add,     // delete or add a WME
    output [3*`WMU_WL-1 : 0] o_wme    // the newly added/deleted WME
    );

    localparam INIT = 3'd0, INPUT = 3'd1, ELA1 = 3'd2, DECI = 3'd3, ELA2 = 3'd4, APPL = 3'd5, OUTPUT = 3'd6;

    wire [RULE_NUM-1 : 0] cond_init, act_init, rule_i_act, next_wme;
    wire [RULE_NUM-1 : 0] rule_i_ack;
    wire [RULE_NUM-1 : 0] rule_o_wme_chng;
    wire [RULE_NUM-1 : 0] rule_o_del_add;
    wire [RULE_NUM*3*`WMU_WL-1 : 0] rule_o_wme;
    wire [RULE_NUM*(1+3*`WMU_WL)-1 : 0] rule_o_tag_wme;

    reg [RULE_NUM-1 : 0] elab_appl;    // ith rule is elaboration or application rule

    genvar g1;
    generate
        for (g1 = 0; g1 < RULE_NUM; g1 = g1 + 1) begin: gen_init_act_tag
            assign cond_init[g1]  = (i_cond_rule_num == g1 + i_min_rule_num) & i_cond_init;
            assign act_init[g1]   = (i_act_rule_num == g1 + i_min_rule_num) & i_act_init;
            assign rule_i_act[g1] = (i_phase == ELA1 | i_phase == ELA2) ? i_act & ~elab_appl[g1] :
                                    (i_phase == APPL) ? i_act & elab_appl[g1] : 1'b0;
            assign rule_o_tag_wme[(g1+1)*(1+3*`WMU_WL)-1 : g1*(1+3*`WMU_WL)] = {rule_o_del_add[g1], rule_o_wme[(g1+1)*3*`WMU_WL-1 : g1*3*`WMU_WL]};
        end
    endgenerate

    Rete_Rule #(.AMEM_ADDR_WIDTH(AMEM_ADDR_WIDTH), .COND_NUM(COND_NUM), .LOG2_COND_NUM(LOG2_COND_NUM),
                .TOKEN_NUM(TOKEN_NUM), .LOG2_TOKEN_NUM(LOG2_TOKEN_NUM),
                .ACT_NUM(ACT_NUM), .LOG2_ACT_NUM(LOG2_ACT_NUM)) u_Rete_Rule[RULE_NUM-1 : 0](
    // Rete_Rule u_Rete_Rule[RULE_NUM-1 : 0](
    	.i_clk       ( i_clk ),
        .i_rstn      ( i_rstn ),
        .i_cond_init ( cond_init[RULE_NUM-1 : 0] ),
        .i_cond_num  ( i_cond_num[LOG2_COND_NUM-1 : 0] ),
        .i_last_cond ( i_last_cond ),
        .i_neg_cond  ( i_neg_cond ),
        .i_cond      ( i_cond[3*(`WMU_WL+1)-1 : 0] ),
        .i_ext_cond  ( i_ext_cond[`EXTEND_COND_ID_WL+`WMU_WL : 0] ),
        .i_act_init  ( act_init[RULE_NUM-1 : 0] ),
        .i_rule_num  ( i_act_rule_num[`LOG2_MAX_RULE_NUM-1 : 0] ),
        .i_elab_appl ( i_elab_appl ),
        .i_act_num   ( i_act_num[LOG2_ACT_NUM-1 : 0] ),
        .i_last_act  ( i_last_act ),
        .i_action    ( i_action[4*(`WMU_WL+1)+`MATH_FLAG_WL : 0] ),
        .i_act       ( rule_i_act[RULE_NUM-1 : 0] ),
        .i_del_add   ( i_del_add ),
        .i_wme       ( i_wme[3*`WMU_WL-1 : 0] ),
        .o_next_wme  ( next_wme[RULE_NUM-1 : 0] ),
        .i_new_round ( i_new_round ),
        .i_new_cycle ( i_new_cycle ),
        .i_ack       ( rule_i_ack[RULE_NUM-1 : 0] ),
        .o_wme_chng  ( rule_o_wme_chng[RULE_NUM-1 : 0] ),
        .o_del_add   ( rule_o_del_add[RULE_NUM-1 : 0] ),
        .o_wme       ( rule_o_wme[RULE_NUM*3*`WMU_WL-1 : 0] )
    );
    My_Bidirect_MUX #(  // A: all Rete_Rule modules, B: WME_Chng_Buf
        .A_WIDTH        ( 1+3*`WMU_WL ),
        .A_CHANNEL      ( RULE_NUM ),
        .B_WIDTH        ( 1 ),
        .LOG2_A_CHANNEL ( LOG2_RULE_NUM )
    )
    u_My_Bidirect_MUX(
        .i_clk    ( i_clk ),
        .i_rstn   ( i_rstn ),
        .i_a_req  ( rule_o_wme_chng[RULE_NUM-1 : 0] ),
        .i_a_data ( rule_o_tag_wme[RULE_NUM*(1+3*`WMU_WL)-1 : 0] ),
        .o_b_data ( rule_i_ack[RULE_NUM-1 : 0] ),
        .i_b_data ( i_ack ),
        .o_a_req  ( o_wme_chng ),
        .o_a_data ( {o_del_add, o_wme[3*`WMU_WL-1 : 0]} )
    );

    always @(posedge i_clk) begin
        if (~i_rstn) begin
            elab_appl <= {RULE_NUM{1'b0}};
        end else begin: store_elab_appl
            reg [LOG2_RULE_NUM : 0] j;
            for (j = {(LOG2_RULE_NUM+1){1'b0}}; j < RULE_NUM; j = j + 1) begin
                if (act_init[j]) begin
                    elab_appl[j] <= i_elab_appl;
                end
            end
        end
    end

    assign o_next_wme = &next_wme;

endmodule
