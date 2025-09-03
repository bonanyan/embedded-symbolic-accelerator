`timescale 10ps/1ps
`include "global_param.v"

module Rete_Beta_Node #(parameter AMEM_ADDR_WIDTH = 4,
                                  COND_NUM = 16, LOG2_COND_NUM = 4,
                                  TOKEN_NUM = 8, LOG2_TOKEN_NUM = 3) (
    input i_clk,
    input i_rstn,
    input i_ena,

    // ports for initialization
    input i_init,       // write var_test
    input [LOG2_COND_NUM-1 : 0] i_cond_num,   // the position of the cond in the rule
    input i_last_cond,  // tell whether this condition is the last cond in the rule in initializing
    input i_neg_cond,   // whether this condition is an negated conditions
    input [3*(`WMU_WL+1)-1 : 0] i_var_test,   // the var_test to write in initialization
    input [`EXTEND_COND_ID_WL+`WMU_WL : 0] i_ext_cond,   // extend condition

    // ports for alpha node
    input i_r_act,  // r-activate enable signal
    input i_r_del_add,    // the r-activation of beta node is to delete or add a WME
    input [3*`WMU_WL-1 : 0] i_amem_wme, // WME in alpha memory
    output reg [AMEM_ADDR_WIDTH-1 : 0] o_addr_a,   // address to search alpha memory
    output o_r_act_ack, // r-activation is acknowledged

    // ports for other beta nodes
    input i_l_act,  // r-activate enable signal
    input i_l_del_add,    // the l-activation of beta node is to delete or add a WME
    input i_l_act_ack, // l-activation is acknowledged
    input [LOG2_TOKEN_NUM-1 : 0] i_l_act_addr,  // indicates the new token’s address in tokens in a left activation
    output reg o_l_act, // r-activate enable signal
    output reg o_l_del_add, // the l-activation of beta node is to delete or add a WME
    output o_l_act_ack, // l-activation is acknowledged
    output reg [LOG2_TOKEN_NUM-1 : 0] o_l_act_addr,  // indicates the new token’s address in tokens in a left activation

    // ports for Module Token_Ctrl
    input [3*`WMU_WL-1 : 0] i_bmem_wme, // WME in tokens
    input [LOG2_TOKEN_NUM-1 : 0] i_actual_addr_t,   // the actual addr_t being written
    output [LOG2_TOKEN_NUM-1 : 0] o_addr_t, // the 1st address of tokens, specifying which token it is searching for
    output [LOG2_COND_NUM-1 : 0] o_addr_c,  // the 2nd address of tokens, specifying which condition it is searching for
    output o_bmem_wrn,  // tokens write enable, active low
    output [3*`WMU_WL-1 : 0] o_bmem_wme, // new WME to be added into tokens
    output o_mask_en,  // if read tokens with mask

    output o_l_act_done,    // tell if left-activation of this node is done
    output o_done   // tell if activation of this node is done
    );

    localparam IDLE = 5'd0, ACT_SUC = 5'd11;
    localparam L_IDE = 5'd1, L_ATT = 5'd2, L_VAL = 5'd3, L_FIND = 5'd4, L_ADD = 5'd5, L_CHECK = 5'd12, L_NEG = 5'd14, L_EXT = 5'd15;
    localparam R_IDE = 5'd6, R_ATT = 5'd7, R_VAL = 5'd8, CHECK_TOKEN = 5'd9, R_ADD = 5'd10, R_DEL = 5'd13, R_EXT = 5'd16;
    reg [4:0] last_state, state, next_state;

    // node info
    reg [`WMU_WL-1 : 0] ide_test, att_test, val_test, ext_cond_wmu; // the condition of adding new wme into tokens
    reg ide_var_f, att_var_f, val_var_f, ext_var_f;    // whether ide/att/val in this condition is a variable
    reg [`EXTEND_COND_ID_WL-1 : 0] ext_cond_id; // the type of extend condition
    reg first_cond, last_cond;  // whether this beta node is the first/last condition in the rule
    reg [LOG2_COND_NUM-1 : 0] cond_num;  // which condition does this beta node corresponds to, begin from 0

    // for sequential alignment
    reg [AMEM_ADDR_WIDTH-1 : 0] last_o_addr_a;
    // reg [LOG2_COND_NUM-1 : 0] last_o_addr_c;
    reg [LOG2_TOKEN_NUM-1 : 0] last_o_addr_t;
    always @(posedge i_clk) begin
        if (~i_rstn) begin
            last_o_addr_a <= `ZERO(AMEM_ADDR_WIDTH);
            last_o_addr_t <= `ZERO(LOG2_TOKEN_NUM);
        end else if (i_ena) begin
            last_o_addr_a <= o_addr_a;
            // last_o_addr_c <= o_addr_c;
            last_o_addr_t <= o_addr_t;
        end
    end

    // for right activation
    reg [TOKEN_NUM-1 : 0] r_valid_token; // r_valid_token[i] indicates if the ith token satisfiy this condition 
    wire [LOG2_TOKEN_NUM-1 : 0] next_addr_t;    // the next token to be checked in right activation
    wire all_tokens_checked;    // indicate if all tokens have been checked in R_IDE/R_ATT/R_VAL
    reg r_next_sta; // if 1, go to next state in right activation
    reg [`WMU_WL-1 : 0] r_ext;

    // for left activation
    wire [3*`WMU_WL-1 : 0] l_wme;   // the WME to search in l-activation
    reg [`WMU_WL-1 : 0] l_ide, l_att, l_val, l_ext;
    wire l_wme_found, l_ide_found, l_att_found, l_val_found;
    assign l_wme = {l_ide, l_att, l_val};

    // for extend condition
    reg ext_pass;

    // for negated conditions
    reg neg_cond;
    reg [AMEM_ADDR_WIDTH-1 : 0] join_res_num [TOKEN_NUM-1 : 0];

    reg [LOG2_TOKEN_NUM-1 : 0] token_buf [TOKEN_NUM-1 : 0];    // new addr_t in this l/r-activation
    reg [LOG2_TOKEN_NUM-1 : 0] token_buf_addr;  // the address of memory token_buf
    reg [LOG2_TOKEN_NUM-1 : 0] token_buf_num;   // the number of utilized cells in token_buf

    // for ports shared by left and right activation
    reg [LOG2_TOKEN_NUM-1 : 0] r_o_addr_t;
    wire [LOG2_TOKEN_NUM-1 : 0] l_o_addr_t;
    wire [LOG2_COND_NUM-1 : 0] r_o_addr_c, l_o_addr_c;
    wire r_o_bmem_wrn, l_o_bmem_wrn;
    wire [3*`WMU_WL-1 : 0] r_o_bmem_wme;
    reg [3*`WMU_WL-1 : 0] l_o_bmem_wme;
    wire l_act, r_act;
    assign l_act = (state == L_IDE) | (state == L_ATT) | (state == L_VAL) | (state == L_EXT) |
                   (state == L_FIND) | (state == L_ADD) | (state == L_CHECK) |
                   (state == L_CHECK);
    assign r_act = (state == R_IDE) | (state == R_ATT) | (state == R_VAL) | (state == R_EXT) |
                   (state == CHECK_TOKEN) | (state == R_ADD) | (state == R_ADD) |
                   (state == R_DEL) | (state == IDLE & i_r_act & ~i_r_del_add & ~neg_cond);
    assign o_addr_t     = l_act ? l_o_addr_t :
                         ~r_act ? {LOG2_TOKEN_NUM{1'b0}} :
                         (state == R_ADD & ~|r_o_bmem_wme) ? r_o_addr_t+1 : r_o_addr_t;
                         // to be in line with R_DEL, o_addr_t-1 is the token to be deleted
    assign o_addr_c     = l_act ? l_o_addr_c :
                          r_act ? r_o_addr_c : {LOG2_COND_NUM{1'b0}};
    assign o_bmem_wrn   = l_act ? l_o_bmem_wrn :
                          r_act ? r_o_bmem_wrn : 1'b1;
    assign o_bmem_wme   = l_act ? l_o_bmem_wme :
                          r_act ? r_o_bmem_wme : {(3*`WMU_WL){1'b0}};

    // decompose i_amem_wme, i_bmem_wme
    wire [`WMU_WL-1 : 0] i_amem_ide, i_amem_att, i_amem_val;
    wire [`WMU_WL-1 : 0] i_bmem_ide, i_bmem_att, i_bmem_val;
    assign i_amem_ide = i_amem_wme[3*`WMU_WL-1 : 2*`WMU_WL];
    assign i_amem_att = i_amem_wme[2*`WMU_WL-1 : `WMU_WL];
    assign i_amem_val = i_amem_wme[`WMU_WL-1 : 0];
    assign i_bmem_ide = i_bmem_wme[3*`WMU_WL-1 : 2*`WMU_WL];
    assign i_bmem_att = i_bmem_wme[2*`WMU_WL-1 : `WMU_WL];
    assign i_bmem_val = i_bmem_wme[`WMU_WL-1 : 0];

    // set next_addr_t, all_tokens_checked
        reg [TOKEN_NUM-1 : 0] valid_token_mask; // to ignore lower bits when deciding next_addt_t
        wire all_tokens_checked_n;
        always @(*) begin: set_valid_token_mask
            reg [LOG2_TOKEN_NUM  : 0] j;
            for (j = 0; j[LOG2_TOKEN_NUM] == 1'b0; j = j + 1) begin
                valid_token_mask[j] = (j > r_o_addr_t);
            end
        end
        My_Priority_Encoder#(
            .IN_WIDTH   ( TOKEN_NUM ), 
            .OUT_WIDTH  ( LOG2_TOKEN_NUM ),
            .HIGH_FIRST ( 1'b0 ),   // the lower, the prior
            .ACTIVE     ( 1'b1 )    // high active
        )u_My_Priority_Encoder(
            .in         ( r_valid_token[TOKEN_NUM-1 : 0] & valid_token_mask[TOKEN_NUM-1 : 0] ),
            .out        ( next_addr_t[LOG2_TOKEN_NUM-1 : 0] ),
            .out_valid  ( all_tokens_checked_n )
        );
        assign all_tokens_checked = ~all_tokens_checked_n;

    // set o_l_act, o_l_act_addr
        always @(*) begin
            if (last_cond) begin
                o_l_act = 1'b0;
                o_l_act_addr = {LOG2_TOKEN_NUM{1'b0}};
            end else begin
                o_l_act = (state == ACT_SUC) & |token_buf_num;
                o_l_act_addr = token_buf[token_buf_addr];
            end
        end

    // set o_l_del_add
        always @(posedge i_clk) begin
            if (~i_rstn) begin
                o_l_del_add <= 1'b0;
            end else if (i_r_act) begin
                o_l_del_add <= i_ena ? i_r_del_add : o_l_del_add;
            end else if (i_l_act) begin
                o_l_del_add <= i_ena ? i_l_del_add : o_l_del_add;
            end
        end

    // set r_ext, ext_pass
        always @(*) begin
            if (ext_var_f) begin
                case (ext_cond_wmu[1:0])
                    2'd0: r_ext = {`WMU_WL{1'b0}};
                    2'd1: r_ext = i_bmem_ide;
                    2'd2: r_ext = i_bmem_att;
                    2'd3: r_ext = i_bmem_val;
                endcase
            end else begin
                r_ext = {`WMU_WL{1'b0}};
            end
            if (r_act) begin
                case (ext_cond_id)
                    `EXTEND_COND_ID_GT: ext_pass = i_amem_val >  r_ext;
                    `EXTEND_COND_ID_LT: ext_pass = i_amem_val <  r_ext;
                    `EXTEND_COND_ID_GE: ext_pass = i_amem_val >= r_ext;
                    `EXTEND_COND_ID_LE: ext_pass = i_amem_val <= r_ext;
                    `EXTEND_COND_ID_NE: ext_pass = i_amem_val != r_ext;
                    default:            ext_pass = 1'b1;
                endcase
            end else if (l_act) begin
                case (ext_cond_id)
                    `EXTEND_COND_ID_GT: ext_pass = i_amem_val >  l_ext;
                    `EXTEND_COND_ID_LT: ext_pass = i_amem_val <  l_ext;
                    `EXTEND_COND_ID_GE: ext_pass = i_amem_val >= l_ext;
                    `EXTEND_COND_ID_LE: ext_pass = i_amem_val <= l_ext;
                    `EXTEND_COND_ID_NE: ext_pass = i_amem_val != l_ext;
                    default:            ext_pass = 1'b1;
                endcase
            end else begin
                ext_pass = 1'b0;
            end
        end

    // activation
    assign o_done = (next_state == IDLE);
    assign o_l_act_done = (state == IDLE);
    assign o_r_act_ack = ((state == CHECK_TOKEN) & (next_state == IDLE)) |
                         ((state == R_ADD) & (next_state == ACT_SUC)) | 
                         ((state == R_DEL) & (next_state == IDLE));
    assign o_l_act_ack = (state == L_CHECK) & (last_state != L_CHECK);
    assign o_mask_en = r_act & (state != R_DEL);
    assign r_o_addr_c = (next_state == R_IDE) ? ide_test[LOG2_COND_NUM+1 : 2] :
                        (next_state == R_ATT) ? att_test[LOG2_COND_NUM+1 : 2] :
                        (next_state == R_VAL) ? val_test[LOG2_COND_NUM+1 : 2] :
                        (next_state == R_EXT) ? ext_cond_wmu[LOG2_COND_NUM+1 : 2] :
                        (next_state == CHECK_TOKEN) ? (first_cond ? cond_num : cond_num-1) :
                         cond_num;
    assign r_o_bmem_wrn = neg_cond ? ~(state == R_ADD & r_valid_token[r_o_addr_t] &
                                       (|r_o_bmem_wme ? last_o_addr_t != r_o_addr_t : last_o_addr_t != r_o_addr_t+1) &
                                       (i_r_del_add ? (~|join_res_num[r_o_addr_t][AMEM_ADDR_WIDTH-1 : 1] & join_res_num[r_o_addr_t][0]) :
                                                       ~|join_res_num[r_o_addr_t])) :
                                     ~((state == R_ADD & last_o_addr_t == r_o_addr_t & r_valid_token[r_o_addr_t]) | ((state == R_DEL) & (i_bmem_wme == i_amem_wme)));
    assign r_o_bmem_wme = (state == R_DEL) ? {(3*`WMU_WL){1'b0}} :
                          ~neg_cond ? i_amem_wme :
                          i_r_del_add ? {(3*`WMU_WL){1'b0}} : {(3*`WMU_WL){1'b1}};
    assign l_o_addr_c = (next_state == L_IDE) ? ide_test[LOG2_COND_NUM+1 : 2] :
                        (next_state == L_ATT) ? att_test[LOG2_COND_NUM+1 : 2] :
                        (next_state == L_VAL) ? val_test[LOG2_COND_NUM+1 : 2] :
                        (next_state == L_EXT) ? ext_cond_wmu[LOG2_COND_NUM+1 : 2] :
                         cond_num;
    assign l_o_addr_t = i_l_act_addr;
    assign l_o_bmem_wrn = neg_cond ? ~((state == L_CHECK) & (last_state != L_CHECK) & ~|join_res_num[l_o_addr_t]) :
                                     ~(state == L_ADD);
    assign l_ide_found = (l_ide == i_amem_ide) | (~|l_ide);
    assign l_att_found = (l_att == i_amem_att) | (~|l_att);
    assign l_val_found = (l_val == i_amem_val) | (~|l_val);
    assign l_wme_found = l_ide_found & l_att_found & l_val_found & |i_amem_ide & ext_pass;
    always @(posedge i_clk) begin
        if (~i_rstn) begin
            r_next_sta <= 1'b0;
        end else if (i_ena) begin
            if ((state == R_EXT & next_state == CHECK_TOKEN) |
                (state != R_ADD & next_state == R_ADD)) begin
                r_next_sta <= 1'b0; // make sure 'CHECH_TOKEN' and 'R_ADD' stays for more than 1 cycle (for negate condition)
            end else begin
                r_next_sta <= all_tokens_checked;
            end
        end
    end
    always @(posedge i_clk) begin
        if (~i_rstn) begin: reset
            reg [LOG2_TOKEN_NUM : 0] j;
            r_valid_token <= {1'b0, {(TOKEN_NUM-1){1'b1}}};
            r_o_addr_t <= {LOG2_TOKEN_NUM{1'b0}};
            o_addr_a <= {AMEM_ADDR_WIDTH{1'b0}};
            {l_ide, l_att, l_val, l_ext} <= {(4*`WMU_WL){1'b1}};
            l_o_bmem_wme <= {(3*`WMU_WL){1'b0}};

            token_buf_addr <= {LOG2_TOKEN_NUM{1'b0}};
            token_buf_num <= {LOG2_TOKEN_NUM{1'b0}};
            for (j = {(LOG2_TOKEN_NUM+1){1'b0}}; j[LOG2_TOKEN_NUM] == 1'b0; j = j + 1) begin
                token_buf[j] <= {LOG2_TOKEN_NUM{1'b0}};
            end
            for (j = {(LOG2_TOKEN_NUM+1){1'b0}}; j[LOG2_TOKEN_NUM] == 1'b0; j = j + 1) begin
                join_res_num[j] <= {AMEM_ADDR_WIDTH{1'b0}};
            end
        end else if (i_ena) begin
            case (state)
                IDLE: begin: idle
                    reg [LOG2_TOKEN_NUM : 0] j;
                    r_valid_token <= {1'b0, {(TOKEN_NUM-1){1'b1}}};
                    r_o_addr_t <= (next_state != R_DEL) ? {LOG2_TOKEN_NUM{1'b0}} :
                                  {{(LOG2_TOKEN_NUM-1){1'b0}}, 1'b1};
                    o_addr_a <= {AMEM_ADDR_WIDTH{1'b0}};
                    {l_ide, l_att, l_val} <= {(3*`WMU_WL){1'b1}};
                    l_o_bmem_wme <= {(3*`WMU_WL){1'b0}};

                    token_buf_addr <= {LOG2_TOKEN_NUM{1'b0}};
                    token_buf_num <= {LOG2_TOKEN_NUM{1'b0}};
                    for (j = {(LOG2_TOKEN_NUM+1){1'b0}}; j[LOG2_TOKEN_NUM] == 1'b0; j = j + 1) begin
                        token_buf[j] <= {LOG2_TOKEN_NUM{1'b0}};
                    end
                end
                L_IDE: begin
                    if (ide_var_f) begin
                        case (ide_test[1:0])
                            2'd0: l_ide <= {`WMU_WL{1'b0}};
                            2'd1: l_ide <= i_bmem_ide;
                            2'd2: l_ide <= i_bmem_att;
                            2'd3: l_ide <= i_bmem_val;
                        endcase
                    end else begin
                        l_ide <= ide_test;
                    end
                end
                L_ATT: begin
                    if (att_var_f) begin
                        case (att_test[1:0])
                            2'd0: l_att <= {`WMU_WL{1'b0}};
                            2'd1: l_att <= i_bmem_ide;
                            2'd2: l_att <= i_bmem_att;
                            2'd3: l_att <= i_bmem_val;
                        endcase
                    end else begin
                        l_att <= att_test;
                    end
                end
                L_VAL: begin
                    if (val_var_f) begin
                        case (val_test[1:0])
                            2'd0: l_val <= {`WMU_WL{1'b0}};
                            2'd1: l_val <= i_bmem_ide;
                            2'd2: l_val <= i_bmem_att;
                            2'd3: l_val <= i_bmem_val;
                        endcase
                    end else begin
                        l_val <= val_test;
                    end
                end
                L_EXT: begin
                    if (ext_var_f) begin
                        case (ext_cond_wmu[1:0])
                            2'd0: l_ext <= {`WMU_WL{1'b0}};
                            2'd1: l_ext <= i_bmem_ide;
                            2'd2: l_ext <= i_bmem_att;
                            2'd3: l_ext <= i_bmem_val;
                        endcase
                    end else begin
                        l_ext <= ext_cond_wmu;
                    end

                    // prepare for 'L_FIND'
                    o_addr_a <= o_addr_a + 1;
                    join_res_num[l_o_addr_t] <= {AMEM_ADDR_WIDTH{1'b0}};
                end
                L_FIND: begin
                    if (next_state == L_FIND) begin
                        o_addr_a <= o_addr_a + 1;
                    end

                    if (next_state == L_ADD & i_l_del_add) begin
                        l_o_bmem_wme <= i_amem_wme;
                    end else if (next_state == L_CHECK & neg_cond) begin
                        l_o_bmem_wme <= {(3*`WMU_WL){1'b1}};
                    end else begin
                        l_o_bmem_wme <= {(3*`WMU_WL){1'b0}};
                    end
                    // l_o_bmem_wme <= (next_state == L_ADD & i_l_del_add) ? i_amem_wme : {(3*`WMU_WL){1'b0}};

                    if (l_wme_found) begin
                        join_res_num[l_o_addr_t] <= join_res_num[l_o_addr_t] + 1;
                    end
                end
                L_ADD: begin
                    o_addr_a <= o_addr_a + 1;
                    // l_o_addr_c, l_o_addr_t, l_o_bmem_wrn have been set by 'assign'
                    // l_o_bmem_wme is set in 'L_FIND'

                    if (~neg_cond) begin
                        token_buf[token_buf_addr] <= i_actual_addr_t;
                        token_buf_addr <= (next_state == L_FIND) ? (token_buf_addr + 1) : {LOG2_TOKEN_NUM{1'b0}};
                        token_buf_num <= token_buf_num + 1;
                    end
                end
                R_IDE: begin
                    r_o_addr_t <= (last_state == R_IDE & next_state == R_IDE) ? r_o_addr_t + 1 : {LOG2_TOKEN_NUM{1'b0}};
                    if (ide_var_f & last_state == R_IDE) begin
                        case (ide_test[1:0])
                            2'd1: begin
                                if (i_bmem_ide != i_amem_ide) begin
                                    r_valid_token[last_o_addr_t] <= 1'b0;
                                end
                            end
                            2'd2: begin
                                if (i_bmem_att != i_amem_ide) begin
                                    r_valid_token[last_o_addr_t] <= 1'b0;
                                end
                            end
                            2'd3: begin
                                if (i_bmem_val != i_amem_ide) begin
                                    r_valid_token[last_o_addr_t] <= 1'b0;
                                end
                            end
                        endcase
                    end
                end
                R_ATT: begin
                    r_o_addr_t <= (next_state == R_ATT) ? next_addr_t : {LOG2_TOKEN_NUM{1'b0}};
                    if (att_var_f) begin
                        case (att_test[1:0])
                            2'd1: begin
                                if (i_bmem_ide != i_amem_att) begin
                                    r_valid_token[last_o_addr_t] <= 1'b0;
                                end
                            end
                            2'd2: begin
                                if (i_bmem_att != i_amem_att) begin
                                    r_valid_token[last_o_addr_t] <= 1'b0;
                                end
                            end
                            2'd3: begin
                                if (i_bmem_val != i_amem_att) begin
                                    r_valid_token[last_o_addr_t] <= 1'b0;
                                end
                            end
                        endcase
                    end
                end
                R_VAL: begin
                    r_o_addr_t <= (next_state == R_VAL) ? next_addr_t : {LOG2_TOKEN_NUM{1'b0}};
                    if (val_var_f) begin
                        case (val_test[1:0])
                            2'd1: begin
                                if (i_bmem_ide != i_amem_val) begin
                                    r_valid_token[last_o_addr_t] <= 1'b0;
                                end
                            end
                            2'd2: begin
                                if (i_bmem_att != i_amem_val) begin
                                    r_valid_token[last_o_addr_t] <= 1'b0;
                                end
                            end
                            2'd3: begin
                                if (i_bmem_val != i_amem_val) begin
                                    r_valid_token[last_o_addr_t] <= 1'b0;
                                end
                            end
                        endcase
                    end
                end
                R_EXT: begin
                    r_o_addr_t <= (next_state == R_EXT) ? next_addr_t : {LOG2_TOKEN_NUM{1'b0}};
                    if (ext_var_f & ~ext_pass) begin
                        r_valid_token[last_o_addr_t] <= 1'b0;
                    end
                end
                CHECK_TOKEN: begin
                    r_o_addr_t <= (next_state == CHECK_TOKEN) ? next_addr_t : {LOG2_TOKEN_NUM{1'b0}};
                    if (~|i_bmem_ide) begin   // the WME corresponding to (cond_num-1) in tokens is empty
                        r_valid_token[last_o_addr_t] <= 1'b0;
                        join_res_num[last_o_addr_t] <= {AMEM_ADDR_WIDTH{1'b0}};
                    end else if (last_o_addr_t != r_o_addr_t & r_valid_token[last_o_addr_t]) begin // avoid multiple increment or decrement
                        join_res_num[last_o_addr_t] <= i_r_del_add ? join_res_num[last_o_addr_t] + 1 :
                                                                     join_res_num[last_o_addr_t] - 1;
                    end
                end
                R_ADD: begin
                    if ((first_cond & i_r_del_add) | next_state != R_ADD) begin
                        r_o_addr_t <= {LOG2_TOKEN_NUM{1'b0}};
                    end else if (|r_o_bmem_wme ? last_o_addr_t == r_o_addr_t : last_o_addr_t == r_o_addr_t+1) begin
                        r_o_addr_t <= next_addr_t;
                    end
                    // r_o_addr_c, r_o_bmem_wrn and r_o_bmem_wme has been set by 'assign'

                    if (~r_o_bmem_wrn & |r_o_bmem_wme) begin    // record in token_buf
                        token_buf[token_buf_addr] <= i_actual_addr_t;
                        token_buf_addr <= (next_state == R_ADD) ? (token_buf_addr + 1) : {LOG2_TOKEN_NUM{1'b0}};
                        token_buf_num <= token_buf_num + 1;
                    end
                end
                ACT_SUC: begin
                    if (next_state == ACT_SUC) begin
                        if (i_l_act_ack) begin
                            token_buf_addr <= token_buf_addr + 1;
                        end
                    end else begin
                        token_buf_addr <= {LOG2_TOKEN_NUM{1'b0}};
                    end
                end
                L_CHECK: begin
                    if (next_state == L_IDE) begin: l_check
                        reg [LOG2_TOKEN_NUM : 0] j;
                        o_addr_a <= {AMEM_ADDR_WIDTH{1'b0}};
                        {l_ide, l_att, l_val} <= {(3*`WMU_WL){1'b1}};

                        if (~l_o_bmem_wrn) begin
                            // if l_o_bmem_wrn is 0 in 'L_CHECK', it means this node is negate condition
                            token_buf[token_buf_addr] <= i_actual_addr_t;
                            token_buf_addr <= token_buf_addr + 1;
                            token_buf_num <= token_buf_num + 1;
                        end

                        // token_buf_addr <= {LOG2_TOKEN_NUM{1'b0}};
                        // for (j = {(LOG2_TOKEN_NUM+1){1'b0}}; j[LOG2_TOKEN_NUM] == 1'b0; j = j + 1) begin
                        //     token_buf[j] <= {LOG2_TOKEN_NUM{1'b0}};
                        // end
                    end else if (next_state == ACT_SUC) begin
                        if (~l_o_bmem_wrn) begin
                            // if l_o_bmem_wrn is 0 in 'L_CHECK', it means this node is negate condition
                            token_buf[token_buf_addr] <= i_actual_addr_t;
                            token_buf_num <= token_buf_num + 1;
                        end
                        token_buf_addr <= {LOG2_TOKEN_NUM{1'b0}};
                    end
                end
                R_DEL: begin
                    if (i_bmem_wme != i_amem_wme | last_o_addr_t == r_o_addr_t) begin
                        r_o_addr_t <= r_o_addr_t + 1;
                    end
                end
            endcase
        end
    end

    // FSM control
        always @(posedge i_clk) begin
            if (~i_rstn) begin
                last_state <= IDLE;
                state <= IDLE;
            end else if (i_ena) begin
                last_state <= state;
                state <= next_state;
            end
        end
        always @(*) begin
            case (state)
                IDLE:        next_state = i_l_act ? L_IDE :
                                          ~i_r_act ? IDLE :
                                          (~i_r_del_add & ~neg_cond) ? R_DEL :
                                           first_cond ? R_ADD : R_IDE;
                L_IDE:       next_state = (last_state == L_IDE) ? L_ATT : L_IDE;
                L_ATT:       next_state = L_VAL;
                L_VAL:       next_state = L_EXT;
                L_FIND:      next_state = l_wme_found ? L_ADD :
                                          &last_o_addr_a ? L_CHECK : L_FIND;
                L_ADD:       next_state = &last_o_addr_a ? L_CHECK : L_FIND;
                R_IDE:       next_state = (&r_o_addr_t | ~ide_var_f | ~|ide_test) ? R_ATT : R_IDE;
                R_ATT:       next_state = (r_next_sta | ~att_var_f | ~|att_test) ? R_VAL : R_ATT;
                R_VAL:       next_state = (r_next_sta | ~val_var_f | ~|val_test) ? R_EXT : R_VAL;
                CHECK_TOKEN: next_state = ~r_next_sta ? CHECK_TOKEN : R_ADD;
                // if it's the 1st cond, just stay for 1 cycle in R_ADD
                R_ADD:       next_state = (first_cond & i_r_del_add) ? ACT_SUC :
                                          (r_next_sta & ~o_l_act) ? ACT_SUC : R_ADD;
                ACT_SUC:     next_state = (~|token_buf_num | (token_buf_addr == token_buf_num - 1 & i_l_act_ack)) ? IDLE : ACT_SUC;
                L_CHECK:     next_state = (last_state != L_CHECK) ? L_CHECK :
                                          ~i_l_act ? ACT_SUC :
                                          ~l_o_bmem_wrn ? L_NEG : L_IDE;
                R_DEL:       next_state = (&r_o_addr_t) ? IDLE : R_DEL;
                L_NEG:       next_state = L_IDE;
                L_EXT:       next_state = L_FIND;
                R_EXT:       next_state = (r_next_sta | ~ext_var_f | ~|ext_cond_id) ? CHECK_TOKEN : R_EXT;
                default:     next_state = IDLE;
            endcase
        end
    
    // set first_cond, last_cond, cond_num, neg_cond
        always @(posedge i_clk) begin
            if (~i_rstn) begin
                first_cond <= 1'b0;
                last_cond <= 1'b0;
                cond_num <= {LOG2_COND_NUM{1'b0}};
                neg_cond <= 1'b0;
            end else if (i_ena & i_init) begin
                first_cond <= ~|i_cond_num;
                last_cond <= i_last_cond;
                cond_num <= i_cond_num;
                neg_cond <= i_neg_cond;
            end
        end

    // set var_test
        always @(posedge i_clk) begin
            if (~i_rstn) begin
                ide_test <= {`WMU_WL{1'b1}};
                att_test <= {`WMU_WL{1'b1}};
                val_test <= {`WMU_WL{1'b1}};
                ext_cond_id <= {`EXTEND_COND_ID_WL{1'b0}};
                ext_cond_wmu <= {`WMU_WL{1'b0}};
                {ide_var_f, att_var_f, val_var_f, ext_var_f} <= 4'b1111;
            end else if (i_ena & i_init) begin
                if (~|i_cond_num) begin // the 1st condition (i_cond_num == 0), dummy node
                    {ide_test, ide_var_f} <= {i_var_test[3*(`WMU_WL+1)-1 : 2*(`WMU_WL+1)+1], 1'b0};
                    {att_test, att_var_f} <= {i_var_test[2*(`WMU_WL+1)-1 : (`WMU_WL+1)+1], 1'b0};
                    {val_test, val_var_f} <= {i_var_test[`WMU_WL : 1], 1'b0};
                    {ext_cond_id, ext_cond_wmu, ext_var_f} <= {i_ext_cond[`EXTEND_COND_ID_WL+`WMU_WL : 1], 1'b0};
                end else begin
                    {ide_test, ide_var_f} <= i_var_test[3*(`WMU_WL+1)-1 : 2*(`WMU_WL+1)];
                    {att_test, att_var_f} <= i_var_test[2*(`WMU_WL+1)-1 : (`WMU_WL+1)];
                    {val_test, val_var_f} <= i_var_test[`WMU_WL : 0];
                    {ext_cond_id, ext_cond_wmu, ext_var_f} <= i_ext_cond[`EXTEND_COND_ID_WL+`WMU_WL : 0];
                end
            end
        end

endmodule
