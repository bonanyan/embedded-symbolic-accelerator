`timescale 10ps/1ps
`include "global_param.v"

module Rete_Beta_Net #(parameter AMEM_ADDR_WIDTH = 4, COND_NUM = 16, LOG2_COND_NUM = 4,
                                 TOKEN_NUM = 64, LOG2_TOKEN_NUM = 6) (
    input i_clk,
    input i_rstn,

    // ports for initialization
    input i_init,       // write var_test
    input [LOG2_COND_NUM-1 : 0] i_cond_num,   // the position of the cond in the rule
    input i_last_cond,  // tell whether this condition is the last cond in the rule in initializing
    input i_neg_cond,   // whether this condition is an negated conditions
    input [3*(`WMU_WL+1)-1 : 0] i_var_test,   // the var_test to write in initialization
    input [`EXTEND_COND_ID_WL+`WMU_WL : 0] i_ext_cond,   // extend condition

    // ports for right activation
    input [COND_NUM-1 : 0] i_r_act,     // right activation enable signal
    input [COND_NUM-1 : 0] i_r_del_add,   // the activation of beta node is to delete or add a WME
    input [COND_NUM*3*`WMU_WL-1 : 0] i_amem_wme, // the new WME in alpha memory to activate beta node, or the WME corresponding to i_addr
    output [COND_NUM-1 : 0] o_r_act_ack,  // r-activation has been acknowledged

    // ports to read alpha memory
    output [COND_NUM*AMEM_ADDR_WIDTH-1 : 0] o_amem_addr,   // for beta nodes to read alpha memory 

    // ports for Module Action
    input [LOG2_COND_NUM-1 : 0] i_addr_c,   // the second address to read token
    input i_act_ack,    // Action Module has acknowledged the request of rule firing/retract
    output [3*`WMU_WL-1 : 0] o_bmem_wme,    // WME in tokens specified by two address above
    output [LOG2_TOKEN_NUM-1 : 0] o_addr_t, // the 1st address of tokens, indicates the full rule inst to fire or retract
    output o_retract,   // whether this action is rule retract
    output o_fire,      // whether this action is rule fire

    output o_l_act_done,    // whether left activation is finished (i.e. no node is l-activating)
    output o_done   // all beta nodes are idle
    );

    reg [LOG2_COND_NUM-1 : 0] last_cond_num;

    // Rete_Token_Ctrl ports
    wire [LOG2_COND_NUM-1 : 0] working_bnode_num, bmem_i_addr_c;
    wire bmem_i_mask_en;
    wire [LOG2_TOKEN_NUM-1 : 0] bmem_i_addr_t;
    wire bmem_i_wrn;
    wire [3*`WMU_WL-1 : 0] bmem_i_wme, bmem_o_wme;
    wire [LOG2_TOKEN_NUM-1 : 0] bmem_o_actual_addr_t;

    // beta nodes ports
    wire [COND_NUM-1 : 0] bnod_i_init;
    wire [COND_NUM-1 : 0] bnod_i_l_act, bnod_i_l_del_add, bnod_i_l_act_ack;
    wire [COND_NUM-1 : 0] bnod_o_l_act, bnod_o_l_del_add, bnod_o_l_act_ack;
    wire [COND_NUM*LOG2_TOKEN_NUM-1 : 0] bnod_i_l_act_addr, bnod_o_l_act_addr, bnod_o_addr_t;
    wire [COND_NUM*LOG2_COND_NUM-1 : 0] bnod_o_addr_c;
    wire [COND_NUM-1 : 0] bnod_o_bmem_wrn, bnod_o_done;
    wire [COND_NUM*3*`WMU_WL-1 : 0] bnod_o_bmem_wme;
    wire [COND_NUM-1 : 0] bnod_o_mask_en;
    wire [COND_NUM-1 : 0] bnod_o_l_act_done;

    // connect ports for Module Action with Token_Ctrl
    assign o_bmem_wme = bmem_o_wme;

    // set bmem_i_addr_t, bmem_i_addr_c, bmem_i_wme, bmem_i_wrn
        My_Priority_Encoder#(
            .IN_WIDTH   ( COND_NUM ), 
            .OUT_WIDTH  ( LOG2_COND_NUM ),
            .HIGH_FIRST ( 1'b1 ),   // the higher, the prior
            .ACTIVE     ( 1'b0 )    // low active
        )u_My_Priority_Encoder(
            .in         ( bnod_o_done[COND_NUM-1 : 0] ),
            .out        ( working_bnode_num[LOG2_COND_NUM-1 : 0] ),
            .out_valid  (  )
        );
        genvar g4, g5, g6;
        generate
            for (g4 = 0; g4 < LOG2_TOKEN_NUM; g4 = g4 + 1) begin: gen_token_addr
                assign bmem_i_addr_t[g4] = ((o_retract | o_fire) & ~i_act_ack) ? 1'b0 :
                                           &bnod_o_done ? 1'b0 :
                                            bnod_o_addr_t[working_bnode_num*LOG2_TOKEN_NUM + g4];
            end
            for (g5 = 0; g5 < LOG2_COND_NUM; g5 = g5 + 1) begin: gen_cond_addr
                assign bmem_i_addr_c[g5] = ((o_retract | o_fire) & ~i_act_ack) ? i_addr_c[g5] :
                                           &bnod_o_done ? 1'b0 :
                                            bnod_o_addr_c[working_bnode_num*LOG2_COND_NUM + g5];
            end
            for (g6 = 0; g6 < 3*`WMU_WL; g6 = g6 + 1) begin: gen_wme
                assign bmem_i_wme[g6] = &bnod_o_done ? 1'b0 :
                                         bnod_o_bmem_wme[working_bnode_num*3*`WMU_WL + g6];
            end
        endgenerate
        assign bmem_i_wrn = &bnod_o_done ? 1'b1 : (bnod_o_bmem_wrn[working_bnode_num] | o_retract | o_fire);
        assign bmem_i_mask_en = bnod_o_mask_en[working_bnode_num];

    // set bnod_i_init
        genvar g3;
        generate
            for (g3 = 0; g3 < COND_NUM; g3 = g3 + 1) begin: gen_bnod_i_init
                assign bnod_i_init[g3] = i_init & (i_cond_num == g3);
            end
        endgenerate

    // connect ports among beta nodes
        assign {bnod_i_l_act[0], bnod_i_l_del_add[0]} = 2'b00;    // the l-act input port of the 1st beta node
        assign bnod_i_l_act_addr[LOG2_TOKEN_NUM-1 : 0] = {LOG2_TOKEN_NUM{1'b0}};
        assign bnod_i_l_act_ack[COND_NUM-1] = 1'b1;
        genvar g1, g2;
        generate
            for (g1 = 1; g1 < COND_NUM; g1 = g1 + 1) begin: gen_bnod_i_l
                assign bnod_i_l_act[g1] = bnod_o_l_act[g1-1];
                assign bnod_i_l_del_add[g1] = bnod_o_l_del_add[g1-1];
                assign bnod_i_l_act_addr[(g1+1)*LOG2_TOKEN_NUM-1 : g1*LOG2_TOKEN_NUM] = bnod_o_l_act_addr[g1*LOG2_TOKEN_NUM-1 : (g1-1)*LOG2_TOKEN_NUM];
            end
            for (g2 = 0; g2 < COND_NUM - 1; g2 = g2 + 1) begin: gen_bnod_i_ack
                assign bnod_i_l_act_ack[g2] = bnod_o_l_act_ack[g2+1] | (g2 == last_cond_num);
            end
        endgenerate

    Rete_Token_Ctrl #(.COND_NUM(COND_NUM), .LOG2_COND_NUM(LOG2_COND_NUM),
                      .TOKEN_NUM(TOKEN_NUM), .LOG2_TOKEN_NUM(LOG2_TOKEN_NUM)) u_Rete_Token_Ctrl(
        .i_clk             ( i_clk ),
        .i_rstn            ( i_rstn ),
        .i_init            ( i_init ),
        .i_cond_num        ( i_cond_num[LOG2_COND_NUM-1 : 0] ),
        .i_last_cond       ( i_last_cond ),
        .i_bnod_num        ( working_bnode_num[LOG2_COND_NUM-1 : 0] ),
        // .i_mask_en         ( |bnod_o_mask_en ),
        .i_mask_en         ( bmem_i_mask_en ),
        .i_addr_t          ( bmem_i_addr_t[LOG2_TOKEN_NUM-1 : 0] ),
        .i_addr_c          ( bmem_i_addr_c[LOG2_COND_NUM-1 : 0] ),
        .i_wrn             ( bmem_i_wrn ),
        .i_wme             ( bmem_i_wme[3*`WMU_WL-1 : 0] ),
        .o_wme             ( bmem_o_wme[3*`WMU_WL-1 : 0] ),
        .o_actual_addr_t   ( bmem_o_actual_addr_t[LOG2_TOKEN_NUM-1 : 0] ),
        .i_act_ack         ( i_act_ack ),
        .o_addr_t          ( o_addr_t[LOG2_TOKEN_NUM-1 : 0] ),
        .o_retract         ( o_retract ),
        .o_fire            ( o_fire )
    );
    Rete_Beta_Node #(.AMEM_ADDR_WIDTH(AMEM_ADDR_WIDTH), .COND_NUM(COND_NUM), .LOG2_COND_NUM(LOG2_COND_NUM),
                     .TOKEN_NUM(TOKEN_NUM), .LOG2_TOKEN_NUM(LOG2_TOKEN_NUM)) u_Rete_Beta_Node[COND_NUM-1 : 0](
        .i_clk             ( i_clk ),
        .i_rstn            ( i_rstn ),
        .i_ena             ( (~o_fire & ~o_retract) ),
        .i_init            ( bnod_i_init[COND_NUM-1 : 0] ),
        .i_cond_num        ( i_cond_num[LOG2_COND_NUM-1 : 0] ),
        .i_last_cond       ( i_last_cond ),
        .i_neg_cond        ( i_neg_cond ),
        .i_var_test        ( i_var_test[3*(`WMU_WL+1)-1 : 0] ),
        .i_ext_cond        ( i_ext_cond[`EXTEND_COND_ID_WL+`WMU_WL : 0] ),
        .i_r_act           ( i_r_act[COND_NUM-1 : 0] ),
        .i_r_del_add       ( i_r_del_add[COND_NUM-1 : 0] ),
        .i_amem_wme        ( i_amem_wme[COND_NUM*3*`WMU_WL-1 : 0] ),
        .o_addr_a          ( o_amem_addr[COND_NUM*AMEM_ADDR_WIDTH-1 : 0] ),
        .o_r_act_ack       ( o_r_act_ack[COND_NUM-1 : 0] ),
        .i_l_act           ( bnod_i_l_act[COND_NUM-1 : 0] ),
        .i_l_del_add       ( bnod_i_l_del_add[COND_NUM-1 : 0] ),
        .i_l_act_ack       ( bnod_i_l_act_ack[COND_NUM-1 : 0] ),
        .i_l_act_addr      ( bnod_i_l_act_addr[COND_NUM*LOG2_TOKEN_NUM-1 : 0] ),
        .o_l_act           ( bnod_o_l_act[COND_NUM-1 : 0] ),
        .o_l_del_add       ( bnod_o_l_del_add[COND_NUM-1 : 0] ),
        .o_l_act_ack       ( bnod_o_l_act_ack[COND_NUM-1 : 0] ),
        .o_l_act_addr      ( bnod_o_l_act_addr[COND_NUM*LOG2_TOKEN_NUM-1 : 0] ),
        .i_bmem_wme        ( bmem_o_wme[3*`WMU_WL-1 : 0] ),
        .i_actual_addr_t   ( bmem_o_actual_addr_t[LOG2_TOKEN_NUM-1 : 0] ),
        .o_addr_t          ( bnod_o_addr_t[COND_NUM*LOG2_TOKEN_NUM-1 : 0] ),
        .o_addr_c          ( bnod_o_addr_c[COND_NUM*LOG2_COND_NUM-1 : 0] ),
        .o_bmem_wrn        ( bnod_o_bmem_wrn[COND_NUM-1 : 0] ),
        .o_bmem_wme        ( bnod_o_bmem_wme[COND_NUM*3*`WMU_WL-1 : 0] ),
        .o_mask_en         ( bnod_o_mask_en[COND_NUM-1 : 0] ),
        .o_l_act_done      ( bnod_o_l_act_done[COND_NUM-1 : 0] ),
        .o_done            ( bnod_o_done[COND_NUM-1 : 0] )
    );

    // assign o_l_act_done = ~|bnod_i_l_act;
    assign o_l_act_done = &bnod_o_l_act_done;
    assign o_done = &bnod_o_done;

    // set last_cond_num
        always @(posedge i_clk) begin
            if (~i_rstn) begin
                last_cond_num <= {LOG2_COND_NUM{1'b0}};
            end else if (i_last_cond & i_init) begin
                last_cond_num <= i_cond_num;
            end
        end

endmodule
