`timescale 10ps/1ps
`include "global_param.v"

module Rete_Act #(parameter COND_NUM = 8, LOG2_COND_NUM = 3,
                            TOKEN_NUM = 64, LOG2_TOKEN_NUM = 6,
                            ACT_NUM = 64, LOG2_ACT_NUM = 6) (
    input i_clk,
    input i_rstn,

    // for initialization
    input i_init,       // write action
    input [`LOG2_MAX_RULE_NUM-1 : 0] i_rule_num,   // the number of this rule
    input i_elab_appl,  // 0-elaboration rule, 1-application rule
    input [LOG2_ACT_NUM-1 : 0] i_act_num,   // the position of the act in the rule
    input i_last_act,  // tell whether this action is the last act in the rule in initializing
    input [4*(`WMU_WL+1)+`MATH_FLAG_WL : 0] i_act,   // the action: +/- ide ^att val * oprd2

    // ports to Token_Ctrl
    input [3*`WMU_WL-1 : 0] i_bmem_wme,     // WME in tokens specified by two address above
    input [LOG2_TOKEN_NUM-1 : 0] i_addr_t,  // the 1st address of tokens, indicates the full rule inst to fire or retract
    input i_retract,    // whether this action is rule retract
    input i_fire,       // whether this action is rule fire
    output reg [LOG2_COND_NUM-1 : 0] o_addr_c,  // the second address to read token
    output o_act_ack,   // Action Module has acknowledged the request of rule firing/retract

    // ports to WME Buffer
    input i_new_round,  // if a rule instantiation is retracted in the same round of buffer feed when it is fired, even apply rule should retract
    input i_new_cycle,  // Soar is entering a new cycle, update opr_num_f
    input i_ack,        // whether this WME has been buffered
    output o_wme_chng,  // one WME has been added/deleted
    output o_del_add,   // delete or add a WME
    output [3*`WMU_WL-1 : 0] o_wme  // the newly added/deleted WME
    );

    localparam IDLE = 3'd0, GET_IDE = 3'd1, GET_ATT = 3'd2, GET_VAL = 3'd3, OUT = 3'd4;
    localparam GET_OPRD1 = 3'd5, GET_OPRD2 = 3'd6, CALC_VAL = 3'd7;
    localparam MAX_RULE_NUM = 2**(`WMU_CODE_WL-`LOG2_MAX_RULE_NUM-1);
    reg [4:0] last_state, state, next_state;

    // action info
    reg [ACT_NUM-1 : 0] action_add; // add or delete WME
    reg [`WMU_WL-1 : 0] action_ide [ACT_NUM-1 : 0]; // the ide to be added/deleted in rule
    reg [`WMU_WL-1 : 0] action_att [ACT_NUM-1 : 0]; // the att to be added/deleted in rule
    reg [`WMU_WL-1 : 0] action_val [ACT_NUM-1 : 0]; // the val to be added/deleted in rule
    reg [`MATH_FLAG_WL-1 : 0] action_math [ACT_NUM-1 : 0];  // the math operator of value
    reg [`WMU_WL-1 : 0] action_oprd2 [ACT_NUM-1 : 0];   // the oprd2 in math operation
    reg [ACT_NUM-1 : 0] ide_var_f, att_var_f, val_var_f, oprd2_var_f;    // whether ide/att/val/oprd2 in this actioin is variable
    reg [LOG2_ACT_NUM-1 : 0] last_act_num;
    reg [`LOG2_MAX_RULE_NUM-1 : 0] rule_num;
    reg elab_appl;

    reg [TOKEN_NUM-1 : 0] retractable_inst; // if a rule instantiation is retracted in the same round of buffer feed when it is fired, even apply rule should retract

    // for variables only appear at action
    reg  [`WMU_CODE_WL-`LOG2_MAX_RULE_NUM-1 : 0] act_var [TOKEN_NUM-1 : 0][ACT_NUM-1 : 0];
    reg  [ACT_NUM-1 : 0] act_var_f [TOKEN_NUM-1 : 0];   // act_var_f[i][j] indicates whether act_var[i][j] has been used
    reg  [`WMU_CODE_WL-`LOG2_MAX_RULE_NUM-1 : 0] act_var_cnt;    // the next binary code for act_var
    reg  [`WMU_CODE_WL-`LOG2_MAX_RULE_NUM-2 : 0] cur_opr_num;    // the binary code for current operator
    wire [`WMU_CODE_WL-`LOG2_MAX_RULE_NUM-2 : 0] nxt_opr_num;    // the binary code for the next operator
    reg  [MAX_RULE_NUM-1 : 0] opr_num_f; // opr_num_f[i] indicates whether opr_num = i has been used
    reg  [MAX_RULE_NUM-1 : 0] retract_opr_num_f; // retract_opr_num_f[i] indicates whether opr_num = i has been retracted

    reg [LOG2_ACT_NUM-1 : 0] act_ptr;   // the address of action being handled
    reg [`WMU_WL-1 : 0] ide, att, val, oprd1, oprd2;  // the WME to be added/deleted

    // decompose i_amem_wme, i_bmem_wme
    wire [`WMU_WL-1 : 0] i_bmem_ide, i_bmem_att, i_bmem_val;
    assign i_bmem_ide = i_bmem_wme[3*`WMU_WL-1 : 2*`WMU_WL];
    assign i_bmem_att = i_bmem_wme[2*`WMU_WL-1 : `WMU_WL];
    assign i_bmem_val = i_bmem_wme[`WMU_WL-1 : 0];

    // set retractable_inst
        always @(posedge i_clk) begin
            if (~i_rstn | i_new_round) begin
                retractable_inst <= {TOKEN_NUM{1'b0}};
            end else begin
                if (~elab_appl) begin
                    retractable_inst <= {TOKEN_NUM{1'b1}};
                end else begin
                    if (i_fire) begin
                        retractable_inst[i_addr_t] <= 1'b1;
                    end
                end
            end
        end

    // set nxt_opr_num
        reg [MAX_RULE_NUM-1 : 0] opr_num_f_mask; // ignore the (cur_opr_num)th bit when deciding nxt_opr_num
        always @(*) begin: set_a_req_mask
            reg [`WMU_CODE_WL-`LOG2_MAX_RULE_NUM-1 : 0] j;
            for (j = 0; j < MAX_RULE_NUM; j = j + 1) begin
                opr_num_f_mask[j] = (j == cur_opr_num);
            end
        end
        My_Priority_Encoder#(
            .IN_WIDTH   ( MAX_RULE_NUM ), 
            .OUT_WIDTH  ( `WMU_CODE_WL-`LOG2_MAX_RULE_NUM-1 ),
            .HIGH_FIRST ( 1'b0 ),   // the lower, the prior
            .ACTIVE     ( 1'b0 )    // high active
        )u_My_Priority_Encoder(
            .in         ( opr_num_f[MAX_RULE_NUM-1 : 0] | opr_num_f_mask[MAX_RULE_NUM-1 : 0] ),
            .out        ( nxt_opr_num[`WMU_CODE_WL-`LOG2_MAX_RULE_NUM-2 : 0] ),
            .out_valid  ( ) // currently unused, if this port is 1, all binary operator code is used
        );

    always @(posedge i_clk) begin
        if (~i_rstn) begin: clear_act_var
            reg [LOG2_TOKEN_NUM : 0] clear_addr_t;
            reg [LOG2_ACT_NUM : 0] clear_addr_a;
            act_ptr <= {LOG2_ACT_NUM{1'b0}};
            ide <= {`WMU_WL{1'b0}};
            att <= {`WMU_WL{1'b0}};
            val <= {`WMU_WL{1'b0}};
            oprd1 <= {`WMU_WL{1'b0}};
            oprd2 <= {`WMU_WL{1'b0}};
            act_var_cnt <= {(`WMU_CODE_WL-`LOG2_MAX_RULE_NUM){1'b0}};
            cur_opr_num <= {(`WMU_CODE_WL-`LOG2_MAX_RULE_NUM-1){1'b0}};
            opr_num_f <= {MAX_RULE_NUM{1'b0}};
            retract_opr_num_f <= {MAX_RULE_NUM{1'b0}};
            for (clear_addr_t = {(LOG2_TOKEN_NUM+1){1'b0}}; ~clear_addr_t[LOG2_TOKEN_NUM]; clear_addr_t = clear_addr_t + 1) begin
                for (clear_addr_a = {(LOG2_ACT_NUM +1){1'b0}}; ~clear_addr_a[LOG2_ACT_NUM]; clear_addr_a = clear_addr_a + 1) begin
                    act_var[clear_addr_t][clear_addr_a] <= {(`WMU_CODE_WL-`LOG2_MAX_RULE_NUM){1'b0}};
                    act_var_f[clear_addr_t][clear_addr_a] <= 1'b0;
                end
            end
        end else begin
            if (state == IDLE) begin
                act_ptr <= {LOG2_ACT_NUM{1'b0}};
            end else if (state == OUT & next_state != OUT) begin
                act_ptr <= act_ptr + 1;
            end

            case (state)    // set ide, att, val, oprd1, oprd2
                IDLE: begin
                    if (i_new_cycle) begin
                        opr_num_f <= opr_num_f & ~retract_opr_num_f;
                        retract_opr_num_f <= `ZERO(MAX_RULE_NUM);
                    end
                end
                GET_IDE: begin
                    if (ide_var_f[act_ptr]) begin
                        case (action_ide[act_ptr][1:0])
                            2'd0: begin // this variable only appears at action
                                if (act_var_f[i_addr_t][action_ide[act_ptr][`WMU_CODE_WL-1 : 2]]) begin // this var has appeared before
                                    if (action_ide[act_ptr][`WMU_WL-1 : `WMU_WL-`WMU_FLAG_WL] == `WMU_FLAG_OPR) begin
                                        ide <= {`WMU_FLAG_OPR, 1'b0, rule_num,
                                                act_var[i_addr_t][action_ide[act_ptr][`WMU_CODE_WL-1 : 2]][`WMU_CODE_WL-`LOG2_MAX_RULE_NUM-2 : 0]};
                                    end else begin
                                        ide <= {action_ide[act_ptr][`WMU_WL-1 : `WMU_WL-`WMU_FLAG_WL],
                                                rule_num, act_var[i_addr_t][action_ide[act_ptr][`WMU_CODE_WL-1 : 2]]};
                                    end
                                end else begin  // this variable appears first in this action
                                    if (action_ide[act_ptr][`WMU_WL-1 : `WMU_WL-`WMU_FLAG_WL] == `WMU_FLAG_OPR) begin
                                        ide <= {`WMU_FLAG_OPR, 1'b0, rule_num, cur_opr_num};
                                        cur_opr_num <= nxt_opr_num;
                                        opr_num_f[cur_opr_num] <= 1'b1;
                                        act_var[i_addr_t][action_ide[act_ptr][`WMU_CODE_WL-1 : 2]] <= {1'b0, cur_opr_num};
                                    end else begin
                                        ide <= {action_ide[act_ptr][`WMU_WL-1 : `WMU_WL-`WMU_FLAG_WL],
                                                rule_num, act_var_cnt};
                                        act_var_cnt <= act_var_cnt + 1;
                                        act_var[i_addr_t][action_ide[act_ptr][`WMU_CODE_WL-1 : 2]] <= act_var_cnt;
                                    end
                                    act_var_f[i_addr_t][action_ide[act_ptr][`WMU_CODE_WL-1 : 2]] <= 1'b1;
                                end
                            end
                            2'd1: ide <= i_bmem_ide;
                            2'd2: ide <= i_bmem_att;
                            2'd3: ide <= i_bmem_val;
                        endcase
                    end else begin
                        ide <= action_ide[act_ptr];
                    end
                end
                GET_ATT: begin
                    if (att_var_f[act_ptr]) begin
                        case (action_att[act_ptr][1:0])
                            2'd0: begin // this variable only appears at action
                                if (act_var_f[i_addr_t][action_att[act_ptr][`WMU_CODE_WL-1 : 2]]) begin
                                    att <= {action_att[act_ptr][`WMU_WL-1 : `WMU_WL-`WMU_FLAG_WL],
                                            rule_num, act_var[i_addr_t][action_att[act_ptr][`WMU_CODE_WL-1 : 2]]};
                                end else begin
                                    att <= {action_att[act_ptr][`WMU_WL-1 : `WMU_WL-`WMU_FLAG_WL],
                                            rule_num, act_var_cnt};
                                    act_var_cnt <= act_var_cnt + 1;
                                    act_var[i_addr_t][action_att[act_ptr][`WMU_CODE_WL-1 : 2]] <= act_var_cnt;
                                    act_var_f[i_addr_t][action_att[act_ptr][`WMU_CODE_WL-1 : 2]] <= 1'b1;
                                end
                            end
                            2'd1: att <= i_bmem_ide;
                            2'd2: att <= i_bmem_att;
                            2'd3: att <= i_bmem_val;
                        endcase
                    end else begin
                        att <= action_att[act_ptr];
                    end
                end
                GET_VAL: begin
                    if (val_var_f[act_ptr]) begin
                        case (action_val[act_ptr][1:0])
                            2'd0: begin // this variable only appears at action
                                if (act_var_f[i_addr_t][action_val[act_ptr][`WMU_CODE_WL-1 : 2]]) begin // this var has appeared before
                                    if (action_val[act_ptr][`WMU_WL-1 : `WMU_WL-`WMU_FLAG_WL] == `WMU_FLAG_OPR) begin
                                        val <= {`WMU_FLAG_OPR, 1'b0, rule_num,
                                                 act_var[i_addr_t][action_val[act_ptr][`WMU_CODE_WL-1 : 2]][`WMU_CODE_WL-`LOG2_MAX_RULE_NUM-2 : 0]};
                                    end else begin
                                        val <= {action_val[act_ptr][`WMU_WL-1 : `WMU_WL-`WMU_FLAG_WL],
                                                rule_num, act_var[i_addr_t][action_val[act_ptr][`WMU_CODE_WL-1 : 2]]};
                                    end
                                end else begin
                                    if (action_val[act_ptr][`WMU_WL-1 : `WMU_WL-`WMU_FLAG_WL] == `WMU_FLAG_OPR) begin
                                        val <= {`WMU_FLAG_OPR, 1'b0, rule_num, cur_opr_num};
                                        cur_opr_num <= nxt_opr_num;
                                        opr_num_f[cur_opr_num] <= 1'b1;
                                        act_var[i_addr_t][action_val[act_ptr][`WMU_CODE_WL-1 : 2]] <= {1'b0, cur_opr_num};
                                    end else begin
                                        val <= {action_val[act_ptr][`WMU_WL-1 : `WMU_WL-`WMU_FLAG_WL],
                                                rule_num, act_var_cnt};
                                        act_var_cnt <= act_var_cnt + 1;
                                        act_var[i_addr_t][action_val[act_ptr][`WMU_CODE_WL-1 : 2]] <= act_var_cnt;
                                    end
                                    act_var_f[i_addr_t][action_val[act_ptr][`WMU_CODE_WL-1 : 2]] <= 1'b1;
                                end
                            end
                            2'd1: val <= i_bmem_ide;
                            2'd2: val <= i_bmem_att;
                            2'd3: val <= i_bmem_val;
                        endcase
                    end else begin
                        val <= action_val[act_ptr];
                    end
                end
                GET_OPRD1: begin
                    if (val_var_f[act_ptr]) begin
                        oprd1 <= (action_val[act_ptr][1:0] == 2'd1) ? i_bmem_ide :
                                 (action_val[act_ptr][1:0] == 2'd2) ? i_bmem_att :
                                 (action_val[act_ptr][1:0] == 2'd3) ? i_bmem_val :
                                  {`WMU_WL{1'b0}};
                    end else begin
                        oprd1 <= action_val[act_ptr];
                    end
                end
                GET_OPRD2: begin
                    if (oprd2_var_f[act_ptr]) begin
                        oprd2 <= (action_oprd2[act_ptr][1:0] == 2'd1) ? i_bmem_ide :
                                 (action_oprd2[act_ptr][1:0] == 2'd2) ? i_bmem_att :
                                 (action_oprd2[act_ptr][1:0] == 2'd3) ? i_bmem_val :
                                  {`WMU_WL{1'b0}};
                    end else begin
                        oprd2 <= action_oprd2[act_ptr];
                    end
                end
                CALC_VAL: begin
                    val[`WMU_WL-1:`WMU_CODE_WL-2] <= oprd1[`WMU_WL-1:`WMU_CODE_WL-2];
                    val[`WMU_CODE_WL-3:0] <= (action_math[act_ptr] == `MATH_FLAG_PLUS)    ? oprd1[`WMU_CODE_WL-3:0] + oprd2[`WMU_CODE_WL-3:0] :
                                             (action_math[act_ptr] == `MATH_FLAG_MINUS)    ? oprd1[`WMU_CODE_WL-3:0] - oprd2[`WMU_CODE_WL-3:0] :
                                             (action_math[act_ptr] == `MATH_FLAG_MULTIPLE) ? oprd1[`WMU_CODE_WL-3:0] * oprd2[`WMU_CODE_WL-3:0] :
                                            //  (action_math[act_ptr] == `MATH_FLAG_DIVIDE)   ? oprd1[`WMU_CODE_WL-3:0] / oprd2[`WMU_CODE_WL-3:0] :
                                              {(`WMU_CODE_WL-2){1'b0}};
                end
                OUT: begin
                    if (next_state == IDLE & i_retract) begin
                        act_var_f[i_addr_t] <= {ACT_NUM{1'b0}};
                    end
                    if (~o_del_add & att == {`WMU_FLAG_ATT, `WMU_CODE_ATT_OPR}) begin
                        // an operator is deleted
                        retract_opr_num_f[val[`WMU_CODE_WL-`LOG2_MAX_RULE_NUM-2 : 0]] <= 1'b1;
                    end
                end
            endcase
        end
    end
    always @(*) begin   // set o_addr_c
        case (state)
            GET_IDE:   o_addr_c = action_ide[act_ptr][LOG2_COND_NUM+1 : 2];
            GET_ATT:   o_addr_c = action_att[act_ptr][LOG2_COND_NUM+1 : 2];
            GET_VAL:   o_addr_c = action_val[act_ptr][LOG2_COND_NUM+1 : 2];
            GET_OPRD1: o_addr_c = action_val[act_ptr][LOG2_COND_NUM+1 : 2];
            GET_OPRD2: o_addr_c = action_oprd2[act_ptr][LOG2_COND_NUM+1 : 2];
            default:   o_addr_c = {LOG2_COND_NUM{1'b0}};
        endcase
    end
    assign o_act_ack = ((state == IDLE) & (last_state != IDLE));
    assign o_wme_chng = (state == OUT) & retractable_inst[i_addr_t];
    // assign o_wme_chng = (state == OUT) & ~(i_retract & elab_appl);
    assign o_del_add = action_add[act_ptr] ^ i_retract;
    assign o_wme = {ide, att, val};

    // FSM control
        always @(posedge i_clk) begin
            if (~i_rstn) begin
                last_state <= IDLE;
                state <= IDLE;
            end else begin
                last_state <= state;
                state <= next_state;
            end
        end
        always @(*) begin
            case (state)
                IDLE:       next_state = ((i_fire | i_retract) & ~o_act_ack) ? GET_IDE : IDLE;
                GET_IDE:    next_state = (last_state == GET_IDE) ? GET_ATT : GET_IDE;   // stay for 2 cylce, send addr_c in 1st, read WME in 2nd
                GET_ATT:    next_state = (last_state != GET_ATT) ? GET_ATT :            // stay for 2 cylce, send addr_c in 1st, read WME in 2nd
                                         (action_math[act_ptr] != `MATH_FLAG_NOP) ? GET_OPRD1 : GET_VAL;
                GET_VAL:    next_state = (last_state == GET_VAL) ? OUT : GET_VAL;       // stay for 2 cylce, send addr_c in 1st, read WME in 2nd
                // OUT:        next_state = (~i_ack & ~(i_retract & elab_appl)) ? OUT :    // if WME_Buffer hasn't acknowledged, stay in 'OUT'
                OUT:        next_state = (~i_ack & retractable_inst[i_addr_t]) ? OUT :  // if WME_Buffer hasn't acknowledged, stay in 'OUT'
                                         (act_ptr == last_act_num) ? IDLE : GET_IDE;
                GET_OPRD1:  next_state = (last_state == GET_OPRD1) ? GET_OPRD2 : GET_OPRD1; // stay for 2 cylce, send addr_c in 1st, read WME in 2nd
                GET_OPRD2:  next_state = (last_state == GET_OPRD2) ? CALC_VAL : GET_OPRD2;  // stay for 2 cylce, send addr_c in 1st, read WME in 2nd
                CALC_VAL:   next_state = OUT;
                default:    next_state = IDLE;
            endcase
        end

    // initilization
        always @(posedge i_clk) begin
            if (~i_rstn) begin: clear_action
                reg [LOG2_ACT_NUM : 0] clear_addr;
                for (clear_addr = {(LOG2_ACT_NUM+1){1'b0}}; ~clear_addr[LOG2_ACT_NUM]; clear_addr = clear_addr + 1) begin
                    action_add[clear_addr] <= 1'b0;
                    action_ide[clear_addr] <= {`WMU_WL{1'b0}};
                    action_att[clear_addr] <= {`WMU_WL{1'b0}};
                    action_val[clear_addr] <= {`WMU_WL{1'b0}};
                    action_math[clear_addr] <= {`MATH_FLAG_WL{1'b0}};
                    action_oprd2[clear_addr] <= {`WMU_WL{1'b0}};
                    ide_var_f[clear_addr] <= 1'b0;
                    att_var_f[clear_addr] <= 1'b0;
                    val_var_f[clear_addr] <= 1'b0;
                    oprd2_var_f[clear_addr] <= 1'b0;
                end
                last_act_num <= {LOG2_ACT_NUM{1'b0}};
                rule_num <= {`LOG2_MAX_RULE_NUM{1'b0}};
                elab_appl <= 1'b0;
            end else if (i_init) begin
                action_add[i_act_num] <= i_act[4*(`WMU_WL+1)+`MATH_FLAG_WL];
                {action_ide[i_act_num], ide_var_f[i_act_num]} <= i_act[4*(`WMU_WL+1)+`MATH_FLAG_WL-1 : 3*(`WMU_WL+1)+`MATH_FLAG_WL];
                {action_att[i_act_num], att_var_f[i_act_num]} <= i_act[3*(`WMU_WL+1)+`MATH_FLAG_WL-1 : 2*(`WMU_WL+1)+`MATH_FLAG_WL];
                {action_val[i_act_num], val_var_f[i_act_num]} <= i_act[2*(`WMU_WL+1)+`MATH_FLAG_WL : (`WMU_WL+1)+`MATH_FLAG_WL];
                action_math[i_act_num] <= i_act[(`WMU_WL+1)+`MATH_FLAG_WL : `WMU_WL+1];
                {action_oprd2[i_act_num], oprd2_var_f[i_act_num]} <= i_act[`WMU_WL : 0];
                if (i_last_act) begin
                    last_act_num <= i_act_num;
                end
                rule_num <= i_rule_num;
                elab_appl <= i_elab_appl;
            end
        end

endmodule
