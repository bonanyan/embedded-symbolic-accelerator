`timescale 10ps/1ps
`include "global_param.v"

module Rete_Net #(parameter AMEM_ADDR_WIDTH = 4, COND_NUM = 16, LOG2_COND_NUM = 4,
                            TOKEN_NUM = 64, LOG2_TOKEN_NUM = 6) (
    input i_clk,
    input i_rstn,

    // ports for initialization
    input i_init,       // write condition to nodes
    input [LOG2_COND_NUM-1 : 0] i_cond_num,   // the position of the cond in the rule
    input i_last_cond,  // tell whether this condition is the last cond in the rule in initializing
    input i_neg_cond,   // whether this condition is an negated conditions
    input [3*(`WMU_WL+1)-1 : 0] i_cond,   // the condition for MWE
    input [`EXTEND_COND_ID_WL+`WMU_WL : 0] i_ext_cond,    // the extend condition    

    // ports for WME Buffer
    input i_act,        // whether an activation of alpha node is needed
    input i_del_add,    // delete or add a WME
    input [3*`WMU_WL-1 : 0] i_chng_wme,  // the newly added/deleted WME
    output reg o_next_wme,  // whether next change of wme can be fed into the rete net

    // ports for Module Action
    input [LOG2_COND_NUM-1 : 0] i_addr_c,   // the second address to read token
    input i_act_ack,    // Action Module has acknowledged the request of rule firing/retract
    output [3*`WMU_WL-1 : 0] o_bmem_wme,    // WME in tokens specified by two address above
    output [LOG2_TOKEN_NUM-1 : 0] o_addr_t, // the 1st address of tokens, indicates the full rule inst to fire or retract
    output o_retract,   // whether this action is rule retract
    output o_fire       // whether this action is rule fire
    );

    // decompose i_cond into tests for ide, att and val
    wire [`WMU_WL : 0] ide_test, att_test, val_test, ext_wme;
    assign ide_test = i_cond[3*(`WMU_WL+1)-1 : 2*(`WMU_WL+1)];
    assign att_test = i_cond[2*(`WMU_WL+1)-1 : `WMU_WL+1];
    assign val_test = i_cond[`WMU_WL : 0];

    // Alpha Net ports
    wire [3*`WMU_WL-1 : 0] alpha_i_wme_test;
    wire [`EXTEND_COND_ID_WL+`WMU_WL-1 : 0] alpha_i_ext_cond;
    assign alpha_i_wme_test[3*`WMU_WL-1 : 2*`WMU_WL] = ide_test[0] ? {`WMU_WL{1'b0}} : ide_test[`WMU_WL : 1];
    assign alpha_i_wme_test[2*`WMU_WL-1 : `WMU_WL] = att_test[0] ? {`WMU_WL{1'b0}} : att_test[`WMU_WL : 1];
    assign alpha_i_wme_test[`WMU_WL-1 : 0] = val_test[0] ? {`WMU_WL{1'b0}} : val_test[`WMU_WL : 1];
    assign alpha_i_ext_cond = i_ext_cond[0] ? {(`EXTEND_COND_ID_WL+`WMU_WL){1'b0}} : i_ext_cond[`EXTEND_COND_ID_WL+`WMU_WL : 1];

    // Beta Net ports
    wire beta_o_done;

    // ports between Alpha Net and Router
    wire [COND_NUM-1 : 0] r_act_req;

    // ports between Alpha Net and Beta Net
    wire [COND_NUM-1 : 0] r_act_ack;
    wire [COND_NUM*AMEM_ADDR_WIDTH-1 : 0] amem_addr;
    wire [COND_NUM-1 : 0] r_act_del_add;
    wire [COND_NUM*3*`WMU_WL-1 : 0] amem_wme;

    // ports between Router and Beta Net
    wire [COND_NUM-1 : 0] r_act;
    wire l_act_done;    // whether left activation is finished (i.e. no node is l-activating)

    Rete_Alpha_Net #(.AMEM_ADDR_WIDTH(AMEM_ADDR_WIDTH), .COND_NUM(COND_NUM), .LOG2_COND_NUM(LOG2_COND_NUM)) u_Rete_Alpha_Net(
        .i_clk      ( i_clk ),
        .i_rstn     ( i_rstn ),
        .i_init     ( i_init ),
        .i_cond_num ( i_cond_num[LOG2_COND_NUM-1 : 0] ),
        .i_wme_test ( alpha_i_wme_test[3*`WMU_WL-1 : 0] ),
        .i_ext_cond ( alpha_i_ext_cond[`EXTEND_COND_ID_WL+`WMU_WL-1 : 0] ),
        .i_act      ( i_act ),
        .i_del_add  ( i_del_add ),
        .i_chng_wme ( i_chng_wme[3*`WMU_WL-1 : 0] ),
        .i_act_ack  ( r_act_ack[COND_NUM-1 : 0] ),
        .i_addr     ( amem_addr[COND_NUM*AMEM_ADDR_WIDTH-1 : 0] ),
        .o_act_req  ( r_act_req[COND_NUM-1 : 0] ),
        .o_del_add  ( r_act_del_add[COND_NUM-1 : 0] ),
        .o_wme      ( amem_wme[COND_NUM*3*`WMU_WL-1 : 0] )
    );
    Rete_Router #(.COND_NUM(COND_NUM)) u_Rete_Router(
        .i_act_req      ( r_act_req[COND_NUM-1 : 0] ),
        .i_l_act_done   ( l_act_done ),
        // .i_l_act_done   ( beta_o_done ),
        .o_r_act        ( r_act[COND_NUM-1 : 0] )
    );
    Rete_Beta_Net #(.AMEM_ADDR_WIDTH(AMEM_ADDR_WIDTH), .COND_NUM(COND_NUM), .LOG2_COND_NUM(LOG2_COND_NUM),
                    .TOKEN_NUM(TOKEN_NUM), .LOG2_TOKEN_NUM(LOG2_TOKEN_NUM))
    u_Rete_Beta_Net(
        .i_clk             ( i_clk ),
        .i_rstn            ( i_rstn ),
        .i_init            ( i_init ),
        .i_cond_num        ( i_cond_num[LOG2_COND_NUM-1 : 0] ),
        .i_last_cond       ( i_last_cond ),
        .i_neg_cond        ( i_neg_cond ),
        .i_var_test        ( i_cond[3*(`WMU_WL+1)-1 : 0] ),
        .i_ext_cond        ( i_ext_cond[`EXTEND_COND_ID_WL+`WMU_WL : 0] ),
        .i_r_act           ( r_act[COND_NUM-1 : 0] ),
        .i_r_del_add       ( r_act_del_add[COND_NUM-1 : 0] ),
        .i_amem_wme        ( amem_wme[COND_NUM*3*`WMU_WL-1 : 0] ),
        .o_r_act_ack       ( r_act_ack[COND_NUM-1 : 0] ),
        .o_amem_addr       ( amem_addr[COND_NUM*AMEM_ADDR_WIDTH-1 : 0] ),
        .i_addr_c          ( i_addr_c[LOG2_COND_NUM-1 : 0] ),
        .i_act_ack         ( i_act_ack ),
        .o_bmem_wme        ( o_bmem_wme[3*`WMU_WL-1 : 0] ),
        .o_addr_t          ( o_addr_t[LOG2_TOKEN_NUM-1 : 0] ),
        .o_retract         ( o_retract ),
        .o_fire            ( o_fire ),
        .o_l_act_done      ( l_act_done ),
        .o_done            ( beta_o_done )
    );

    // set o_next_wme
    wire rete_idle;
    assign rete_idle = beta_o_done & ~|r_act_req & ~o_fire & ~o_retract & ~i_act;
    // reg next_wme_f;
    // always @(posedge i_clk) begin
    //     if (~i_rstn) begin
    //         o_next_wme <= 1'b0;
    //         next_wme_f <= 1'b1;
    //     end else begin
    //         if (rete_idle) begin
    //             next_wme_f <= 1'b0;
    //         end else begin
    //             next_wme_f <= 1'b1;
    //         end
    //         if (rete_idle & next_wme_f) begin
    //             o_next_wme <= 1'b1;
    //         end
    //         if (~next_wme_f) begin
    //             o_next_wme <= 1'b0;
    //         end
    //     end
    // end
    // always @(posedge i_clk or posedge i_act) begin
    //     if (i_act) begin
    //         o_next_wme <= 1'b0;
    //     end else begin            
    //         if (~i_rstn) begin
    //             o_next_wme <= 1'b0;
    //         end else if (rete_idle) begin
    //             o_next_wme <= 1'b1;
    //         end
    //     end
    // end
    reg next_wme;
    always @(posedge i_clk) begin
        if (~i_rstn) begin
            next_wme <= 1'b0;
        end else begin
            next_wme <= rete_idle ? 1'b1 : 1'b0;
        end
    end
    always @(*) begin
        o_next_wme = next_wme & ~i_act;
    end

endmodule
