`timescale 10ps/1ps
`include "global_param.v"

module Rete_Token_Ctrl #(parameter COND_NUM = 64, LOG2_COND_NUM = 6,
                                   TOKEN_NUM = 32, LOG2_TOKEN_NUM = 5) (
    input i_clk,
    input i_rstn,

    // ports for initialization
    input i_init,       // write var_test
    input [LOG2_COND_NUM-1 : 0] i_cond_num,   // the position of the cond in the rule
    input i_last_cond,  // tell whether this condition is the last cond in the rule in initializing

    // for write/read tokens
    input [LOG2_COND_NUM-1 : 0] i_bnod_num, // which bnod is accessing the Token_Ctrl
    input i_mask_en,    // if read tokens with mask
    input [LOG2_TOKEN_NUM-1 : 0] i_addr_t,  // the 1st address of tokens, specifying which token it is searching for
    input [LOG2_COND_NUM-1 : 0] i_addr_c,   // the 2nd address of tokens, specifying which condition it is searching for
    input i_wrn,    // write enable, low active
    input [3*`WMU_WL-1 : 0] i_wme,  // new WME to be added into tokens
    output reg [3*`WMU_WL-1 : 0] o_wme,  // the WME specified by two addresses
    output [LOG2_TOKEN_NUM-1 : 0] o_actual_addr_t, // the actual addr_t being written

    // ports to indicate rule fire/retract
    input i_act_ack,    // Action Module has acknowledged the request of rule firing/retract
    output reg [LOG2_TOKEN_NUM-1 : 0] o_addr_t, // the 1st address of tokens, indicates the full rule inst to fire or retract
    output reg o_retract,   // whether this action is rule retract
    output reg o_fire       // whether this action is rule fire
    );

    reg [3*`WMU_WL-1 : 0] tokens [COND_NUM-1 : 0][TOKEN_NUM-1 : 0];
    reg [TOKEN_NUM-1 : 0] mask [COND_NUM-1 : 0];    // record which cell is duplicated
    reg [LOG2_COND_NUM-1 : 0] last_cond_addr;
    wire [LOG2_TOKEN_NUM-1 : 0] next_addr_t;   // next addr_t to add new token

    reg [3*`WMU_WL-1 : 0] full_inst [COND_NUM-1 : 0];

    // set next_addr_t
        wire [TOKEN_NUM-1 : 0] empty_tokens;    // record which column in tokens is empty, 0-empty
        wire [COND_NUM-1 : 0] empty_cell [TOKEN_NUM-1 : 0];
        genvar g1, g2;
        generate
            for (g1 = 0; g1 < TOKEN_NUM; g1 = g1 + 1) begin: gen_token_addr
                for (g2 = 0; g2 < COND_NUM; g2 = g2 + 1) begin: gen_cond_addr
                    assign empty_cell[g1][g2] = |tokens[g2][g1];
                end
                assign empty_tokens[g1] = |empty_cell[g1];
            end
        endgenerate
        My_Priority_Encoder#(
            .IN_WIDTH   ( TOKEN_NUM ), 
            .OUT_WIDTH  ( LOG2_TOKEN_NUM ),
            .HIGH_FIRST ( 1'b0 ),   // the lower, the prior
            .ACTIVE     ( 1'b0 )    // low active
        )u_My_Priority_Encoder(
            .in         ( empty_tokens[TOKEN_NUM-1 : 0] ),
            .out        ( next_addr_t[LOG2_TOKEN_NUM-1 : 0] ),
            .out_valid  ( ) // unused
        );

    // set tokens, mask
    always @(posedge i_clk) begin
        if (~i_rstn) begin: reset
            reg [LOG2_COND_NUM : 0] temp_addr_c;
            reg [LOG2_TOKEN_NUM : 0] temp_addr_t;
            for (temp_addr_c = 0; temp_addr_c[LOG2_COND_NUM] == 1'b0; temp_addr_c = temp_addr_c + 1) begin
                for (temp_addr_t = 0; temp_addr_t[LOG2_TOKEN_NUM] == 1'b0; temp_addr_t = temp_addr_t + 1) begin
                    tokens[temp_addr_c][temp_addr_t] <= {(3*`WMU_WL){1'b0}};
                end
                mask[temp_addr_c] <= {TOKEN_NUM{1'b0}};
            end
        end else if (~i_wrn) begin
            if (|i_wme) begin   // add new WME
                if (empty_cell[i_addr_t][i_addr_c]) begin: new_column  // if tokens[i_addr_c][i_addr_t] is filled
                    reg [LOG2_COND_NUM : 0] copy_addr_c;
                    for (copy_addr_c = {(LOG2_COND_NUM+1){1'b0}}; ~copy_addr_c[LOG2_COND_NUM]; copy_addr_c = copy_addr_c + 1) begin
                        tokens[copy_addr_c][next_addr_t] <= copy_addr_c < i_addr_c ? tokens[copy_addr_c][i_addr_t] : `ZERO(3*`WMU_WL);
                    end
                    tokens[i_addr_c][next_addr_t] <= i_wme;
                    mask[i_addr_c][next_addr_t] <= 1'b1;
                end else begin
                    tokens[i_addr_c][i_addr_t] <= i_wme;
                    mask[i_addr_c][i_addr_t] <= 1'b1;
                end
            end else begin: deletion
                // according to timing of beta node, (i_addr_t-1) is the token address to be handled
                reg [LOG2_COND_NUM : 0] del_addr_c;
                for (del_addr_c = {(LOG2_COND_NUM+1){1'b0}}; ~del_addr_c[LOG2_COND_NUM]; del_addr_c = del_addr_c + 1) begin
                    if (del_addr_c >= i_addr_c) begin                                
                        tokens[del_addr_c][i_addr_t-1] <= {(3*`WMU_WL){1'b0}};
                        mask[del_addr_c][i_addr_t-1] <= 1'b0;
                    end else if (~mask[i_addr_c-1][i_addr_t-1]) begin
                        tokens[del_addr_c][i_addr_t-1] <= {(3*`WMU_WL){1'b0}};
                        mask[del_addr_c][i_addr_t-1] <= 1'b0;
                    end
                end
            end
        end
    end
    assign o_actual_addr_t = i_wrn ? {LOG2_TOKEN_NUM{1'b0}} :
                             (empty_cell[i_addr_t][i_addr_c] & |i_wme) ? next_addr_t : i_addr_t;

    // set o_wme
        always @(posedge i_clk) begin
            if (o_retract | o_fire) begin   // read by Action Module
                o_wme <= full_inst[i_addr_c];
            end else if (i_mask_en) begin
                if (~|i_bnod_num) begin
                    o_wme <= tokens[i_addr_c][i_addr_t] & {(3*`WMU_WL){mask[i_bnod_num][i_addr_t]}};
                end else begin
                    o_wme <= tokens[i_addr_c][i_addr_t] & {(3*`WMU_WL){mask[i_bnod_num-1][i_addr_t]}};
                end
            end else begin
                o_wme <= tokens[i_addr_c][i_addr_t];
            end
        end

    // set o_addr_t, o_retract, o_fire, full_inst
    always @(posedge i_clk) begin
        if (~i_rstn | i_act_ack) begin: clear_full_inst
            reg [LOG2_COND_NUM : 0] clear_addr_c;
            for (clear_addr_c = {(LOG2_COND_NUM+1){1'b0}}; ~clear_addr_c[LOG2_COND_NUM]; clear_addr_c = clear_addr_c + 1) begin
                full_inst[clear_addr_c] <= {(3*`WMU_WL){1'b0}};
            end
            o_addr_t <= {LOG2_TOKEN_NUM{1'b0}};
            o_retract <= 1'b0;
            o_fire <= 1'b0;
        end else if (~i_wrn) begin
            if (|i_wme) begin
                if (i_addr_c == last_cond_addr) begin:fire  // one token has reached the last cond_num
                    reg [LOG2_COND_NUM : 0] fire_addr_c;
                    for (fire_addr_c = {(LOG2_COND_NUM+1){1'b0}}; ~fire_addr_c[LOG2_COND_NUM]; fire_addr_c = fire_addr_c + 1) begin
                        full_inst[fire_addr_c] <= (fire_addr_c == last_cond_addr) ? i_wme : tokens[fire_addr_c][i_addr_t];
                    end
                    o_addr_t <= o_actual_addr_t;
                    o_fire <= 1'b1;
                end
            end else begin
                if (|tokens[last_cond_addr][i_addr_t-1]) begin:retract  // one rule_inst is deleted
                    reg [LOG2_COND_NUM : 0] retr_addr_c;
                    for (retr_addr_c = {(LOG2_COND_NUM+1){1'b0}}; ~retr_addr_c[LOG2_COND_NUM]; retr_addr_c = retr_addr_c + 1) begin
                        full_inst[retr_addr_c] <= tokens[retr_addr_c][i_addr_t-1];
                    end
                    o_addr_t <= i_addr_t-1;
                    o_retract <= 1'b1;
                end
            end
        end
    end

    // set last_cond_addr
    always @(posedge i_clk) begin
        if (~i_rstn) begin
            last_cond_addr <= {LOG2_COND_NUM{1'b0}};
        end else if (i_init & i_last_cond) begin
            last_cond_addr <= i_cond_num;
        end
    end

endmodule
