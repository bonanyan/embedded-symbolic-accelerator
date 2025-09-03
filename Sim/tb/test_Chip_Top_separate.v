// test case:    power on; SC initialize; PM writing rule and response; use debug port to read RAM
// ground truth:
// - power on: inverted clock output;
// - SC initialize: all 0s in WME RAM, and "S1 ^superstate nil" (a001 4001 6000) and 1<<48 in WME Buffer;
//                  after core_i_rule_init becomes 1'b0, core_o_phase becomes INPUT then ELA1
// - PM response: PM gives acknowledge signal to an activation, and gives "S1 ^operator O0-1" (a001 4000 8080)
//                and "O0-1 ^name init"（8080 4004 6006） after feeding "S1 ^superstate nil"
// - debug: the debug port can read the content of WME RAM and WME Buffer

`timescale 10ps/1ps
`define DUMP_FSDB TRUE

`define IO TRUE
// `define PG TRUE

`include "../../RTL/global_param.v"
`include "task_specific_param.v"

module test_Chip_Top_separate();

    localparam INIT = 3'd0, INPUT = 3'd1, ELA1 = 3'd2, DECI = 3'd3, ELA2 = 3'd4, APPL = 3'd5, OUTPUT = 3'd6;
    localparam COND_NUM = 16, LOG2_COND_NUM = 4;
    localparam TOKEN_NUM = 64, LOG2_TOKEN_NUM = 6;
    localparam ACT_NUM = 64, LOG2_ACT_NUM = 6;
    localparam AMEM_ADDR_WIDTH = 6;
    localparam BUF_ADDR_WIDTH = 8;
    localparam PG_NUM = 8;

    localparam MODE_SC     = 2'b00; // Soar_Core is working, 2 RAMs are connected to Soar_Core
    localparam MODE_RD_BUF = 2'b01; // ports of Buf_RAM are connected to chip IO pins for user to read
    localparam MODE_RD_WME = 2'b10; // ports of WME_RAM are connected to chip IO pins for user to read
    localparam MODE_PM     = 2'b11; // Procedural_Mem is working

    localparam CLK_PERIOD = 64'd2000;
    localparam RD_WME_CLK_PERIOD_NUM = 2**`WME_ADDR_WIDTH; // 2^10 = 1024
    localparam RD_BUF_CLK_PERIOD_NUM = 2**BUF_ADDR_WIDTH;  // 2^8  = 256
    localparam RUN_CLK_PERIOD_NUM    = 64'd40000; // the number of clock period when Soar is running
    localparam TOTAL_CLK_PERIOD_NUM  = RUN_CLK_PERIOD_NUM + RD_BUF_CLK_PERIOD_NUM + RD_WME_CLK_PERIOD_NUM; // 40000+1024+256 = 41280 cycles = 825600000ps

    // Serial to Parallel for Condition initialization (SPC) Data Width: 82
    localparam SPC_DATA_WIDTH = `LOG2_MAX_RULE_NUM +    // prc_i_cond_rule_num[`LOG2_MAX_RULE_NUM-1 : 0]
                                LOG2_COND_NUM +         // prc_i_cond_num[LOG2_COND_NUM-1 : 0]
                                1 +                     // prc_i_last_cond
                                1 +                     // prc_i_neg_cond
                                3*(`WMU_WL+1) +         // prc_i_cond[3*(`WMU_WL+1)-1 : 0]
                                `EXTEND_COND_ID_WL+`WMU_WL+1;   // prc_i_ext_cond[`EXTEND_COND_ID_WL+`WMU_WL : 0]
    // Serial to Parallel for Action initialization (SPA) Data Width: 85
    localparam SPA_DATA_WIDTH = `LOG2_MAX_RULE_NUM +    // prc_i_act_rule_num[`LOG2_MAX_RULE_NUM-1 : 0]
                                1 +                     // prc_i_elab_appl
                                LOG2_ACT_NUM +          // prc_i_act_num[LOG2_ACT_NUM-1 : 0]
                                1 +                     // prc_i_last_act
                                4*(`WMU_WL+1)+`MATH_FLAG_WL+1;  // prc_i_action[4*(`WMU_WL+1)+`MATH_FLAG_WL : 0]

    reg clk, rstn;
    always #(CLK_PERIOD/2) clk=~clk;
    initial fork
        clk = 1'b0;
        rstn = 1'b0;
        #(CLK_PERIOD) rstn = 1'b1;
        #(CLK_PERIOD*TOTAL_CLK_PERIOD_NUM) $finish;
    join

    `ifdef PG
        wire [PG_NUM-1:0] top_vdd, top_vddio, top_vss, top_vssio;
    `endif
    // Soar_Core ports
        reg                          core_i_rule_init;
        reg                          core_i_prc_next_wme;
        wire                         core_o_prc_act;
        wire                         core_o_prc_del_add_X_ram_q;
        wire [3*`WMU_WL-1 : 0]       core_o_prc_wme_X_ram_q;
        reg                          core_i_prc_wme_chng;
        wire                         core_i_prc_del_add_X_ram_d;
        wire [3*`WMU_WL-1 : 0]       core_i_prc_wme_X_ram_d;
        wire                         core_o_prc_new_round;
        wire                         core_o_new_cycle;
        wire                         core_o_prc_ack;
        wire                         core_i_sel_done_X_ram_w;
        wire [`OPR_NUM_WL-1:0]       core_i_sel_opr_num_X_ram_a;
        wire                         core_o_sel_req;
        wire [2:0]                   core_o_phase;
        wire                         core_i_wme_chng;
        wire                         core_i_del_add;
        wire [3*`WMU_WL-1 : 0]       core_i_wme;
        wire                         core_i_input_done;
        wire                         core_o_next_wme;
        wire                         core_i_next_wme;
        wire [3*`WMU_WL-1 : 0]       core_o_wme;
        wire [`WME_ADDR_WIDTH-1 : 0] core_o_max_wm_addr;
        reg  [1:0]                   core_i_mode;
    // Procedural_Mem ports
        wire [`LOG2_MAX_RULE_NUM-1 : 0] prc_i_min_rule_num;
        reg  [2:0]                      prc_i_phase;
        wire                            prc_i_cond_init_spi;
        wire                            prc_i_cond_spi;
        wire                            prc_i_act_init_spi;
        wire                            prc_i_action_spi;
        reg                             prc_i_act;
        reg                             prc_i_del_add;
        reg  [3*`WMU_WL-1 : 0]          prc_i_wme;
        wire                            prc_o_next_wme;
        reg                             prc_i_new_round;
        reg                             prc_i_new_cycle;
        reg                             prc_i_ack;
        wire                            prc_o_wme_chng;
        wire                            prc_o_del_add;
        wire [3*`WMU_WL-1 : 0]          prc_o_wme;
        wire [1:0]                      prc_i_mode;
        wire [3*`WMU_WL-1 : 0]          prc_i_mux_pin;

    // State_Monitor ports
        wire [3*`WMU_WL - 1 : 0]     mnt_i_wm_wme;
        wire [`WME_ADDR_WIDTH-1 : 0] mnt_o_wm_addr;
        wire                         mnt_o_sel_done;
        wire [`OPR_NUM_WL-1 : 0]     mnt_o_sel_opr_num;
    // for condition initialize
        reg  [63:0]                      cond_cnt;
        reg  [63:0]                      cond_bit_ptr;
        reg                              cond_init;
        reg  [`LOG2_MAX_RULE_NUM-1 : 0]  cond_rule_num;
        reg  [LOG2_COND_NUM-1 : 0]       cond_num;
        reg                              last_cond;
        reg                              neg_cond;
        reg  [`WMU_WL : 0]               ide_cond, att_cond, val_cond;
        reg  [`EXTEND_COND_ID_WL-1 : 0]  ext_cond_id;
        reg  [`WMU_WL : 0]               ext_cond_wmu;
        wire [SPC_DATA_WIDTH-1 : 0]      condition;
    // for action initialize
        reg  [63:0]                      act_cnt;
        reg  [63:0]                      act_bit_ptr;
        reg                              act_init;
        reg  [`LOG2_MAX_RULE_NUM-1 : 0]  act_rule_num;
        reg                              elab_appl;
        reg  [LOG2_ACT_NUM-1 : 0]        act_num;
        reg                              last_act;
        reg                              action_add;
        reg  [`WMU_WL : 0]               ide_action, att_action, val_action;
        reg  [`MATH_FLAG_WL-1 : 0]       math;
        reg  [`WMU_WL : 0]               oprd2_action;
        wire [SPA_DATA_WIDTH-1 : 0]      action;
    // for debug
        wire                         wm_i_wrn;
        reg  [`WME_ADDR_WIDTH-1 : 0] wm_i_addr;
        wire [3*`WMU_WL-1 : 0]       wm_i_wme;
        wire [3*`WMU_WL-1 : 0]       wm_o_wme;
        wire                         buf_i_wrn;
        reg  [BUF_ADDR_WIDTH-1:0]    buf_i_addr;
        wire [3*`WMU_WL:0]           buf_i_data;
        wire [3*`WMU_WL:0]           buf_o_data;

    // set core_i_mode, wm_i_wrn, wm_i_addr, wm_i_wme, buf_i_wrn, buf_i_addr, buf_i_data
        initial begin
            core_i_mode = MODE_SC;
            #(CLK_PERIOD*RUN_CLK_PERIOD_NUM)    core_i_mode = MODE_RD_BUF;
            #(CLK_PERIOD*RD_BUF_CLK_PERIOD_NUM) core_i_mode = MODE_RD_WME;
        end
        assign wm_i_wrn   = 1'b1;
        assign wm_i_wme   = `ZERO(3*`WMU_WL);
        assign buf_i_wrn  = 1'b1;
        assign buf_i_data = `ZERO(3*`WMU_WL+1);
        always @(posedge clk) begin
            if (~rstn) begin
                wm_i_addr  <= `ZERO(`WME_ADDR_WIDTH);
                buf_i_addr <= `ZERO(BUF_ADDR_WIDTH);
            end else begin
                wm_i_addr  <= (core_i_mode == MODE_RD_WME) ? wm_i_addr + 1'b1  : wm_i_addr;
                buf_i_addr <= (core_i_mode == MODE_RD_BUF) ? buf_i_addr + 1'b1 : buf_i_addr;
            end
        end

    parameter STATE_NAME = "loop", TOTAL_COND_NUM = 64'd10, TOTAL_ACT_NUM = 64'd8;
    // write condition
        always @(posedge clk) begin // set cond_cnt
            if (~rstn) begin
                cond_cnt <= 64'd0;
            end else begin
                if (cond_init & cond_bit_ptr == SPC_DATA_WIDTH - 1) begin
                    cond_cnt <= cond_cnt + 1;
                end
            end
        end
        always @(posedge clk) begin // set cond_bit_ptr
            if (~rstn | ~cond_init) begin
                cond_bit_ptr <= 64'd0;
            end else begin
                cond_bit_ptr <= (cond_bit_ptr == SPC_DATA_WIDTH - 1) ? 64'd0 : cond_bit_ptr + 1;
            end
        end
        assign condition = {cond_rule_num,  // prc_i_cond_rule_num
                            cond_num,       // prc_i_cond_num
                            last_cond,      // prc_i_last_cond
                            neg_cond,       // prc_i_neg_cond
                            ide_cond, att_cond, val_cond,   // prc_i_cond_spi
                            ext_cond_id, ext_cond_wmu}; // prc_i_ext_cond
        always @(*) begin
            // set cond_init
                if (cond_cnt <= TOTAL_COND_NUM) begin
                    cond_init = 1'b1;
                end else begin
                    cond_init = 1'b0;
                end
            case (cond_cnt)
                ////////////////////// P1: propose*init*loop
                    64'd0: begin    // 0: <s> ^superstate nil
                        cond_rule_num = 64'd1;
                        cond_num = 64'd0;
                        last_cond = 1'b0;

                        neg_cond = 1'b0;
                        ide_cond = {64'd0, 2'd0, 1'b1};  // <s>, appear for the 1st time
                        att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_SUP, 1'b0}; // ^superstate
                        val_cond = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,   // NIL
                                    `WMU_CODE_CONST_ENU_NIL, 1'b0};
                        ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};    // no extend condition
                        ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                    end
                    64'd1: begin    // 1: - <s> ^name <n>
                        cond_rule_num = 64'd1;
                        cond_num = 64'd1;
                        last_cond = 1'b1;

                        neg_cond = 1'b1;
                        ide_cond = {64'd0, 2'd1, 1'b1};  // <s>, appear at cond-0, field-1
                        att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0};    // ^name
                        val_cond = {64'd0, 2'd0, 1'b1};  // <n>, appear for the 1st time
                        ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};    // no extend condition
                        ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                    end
                ////////////////////// P2: apply*init*loop
                    64'd2: begin    // 0: <s> ^operator <o>
                        cond_rule_num = 64'd2;
                        cond_num = 64'd0;
                        last_cond = 1'b0;

                        neg_cond = 1'b0;
                        ide_cond = {64'd0, 2'd0, 1'b1};  // <s>, appear for the 1st time
                        att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OPR, 1'b0};    // ^operator
                        val_cond = {64'd0, 2'd0, 1'b1};  // <o>, appear for the 1st time
                        ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};    // no extend condition
                        ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                    end
                    64'd3: begin    // 1: <o> ^name init
                        cond_rule_num = 64'd2;
                        cond_num = 64'd1;
                        last_cond = 1'b1;

                        neg_cond = 1'b0;
                        ide_cond = {64'd0, 2'd3, 1'b1};  // <o>, appear at cond-0, field-3
                        att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0};    // ^name
                        val_cond = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,   // init
                                    `WMU_CODE_CONST_ENU_INIT, 1'b0};
                        ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};    // no extend condition
                        ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                    end
                ////////////////////// P3: propose*inc
                    64'd4: begin    // 0: <s> ^name loop
                        cond_rule_num = 64'd3;
                        cond_num = 64'd0;
                        last_cond = 1'b0;

                        neg_cond = 1'b0;
                        ide_cond = {64'd0, 2'd0, 1'b1}; // <s>, appear for the 1st time
                        att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0};   // ^name
                        val_cond = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,  // loop
                                    `WMU_CODE_CONST_ENU_LOOP, 1'b0};
                        ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                        ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                    end
                    64'd5: begin    // 1: <s> ^cnt <c>
                        cond_rule_num = 64'd3;
                        cond_num = 64'd1;
                        last_cond = 1'b1;

                        neg_cond = 1'b0;
                        ide_cond = {64'd0, 2'd1, 1'b1}; // <s>, appear at cond-0, field-1
                        att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_CNT, 1'b0};    // ^cnt
                        val_cond = {64'd0, 2'd0, 1'b1}; // <c>, appear for the 1st time
                        ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                        ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                    end
                ////////////////////// P4: apply*inc
                    64'd6: begin    // 0: <s> ^name loop
                        cond_rule_num = 64'd4;
                        cond_num = 64'd0;
                        last_cond = 1'b0;

                        neg_cond = 1'b0;
                        ide_cond = {64'd0, 2'd0, 1'b1}; // <s>, appear for the 1st time
                        att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0};   // ^name
                        val_cond = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,  // loop
                                    `WMU_CODE_CONST_ENU_LOOP, 1'b0};
                        ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                        ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                    end
                    64'd7: begin    // 1: <s> ^operator <o>
                        cond_rule_num = 64'd4;
                        cond_num = 64'd1;
                        last_cond = 1'b0;

                        neg_cond = 1'b0;
                        ide_cond = {64'd0, 2'd1, 1'b1}; // <s>, appear at cond-0, field-1
                        att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OPR, 1'b0};    // ^operator
                        val_cond = {64'd0, 2'd0, 1'b1}; // <o>, appear for the 1st time
                        ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                        ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                    end
                    64'd8: begin    // 2: <s> ^cnt <c>
                        cond_rule_num = 64'd4;
                        cond_num = 64'd2;
                        last_cond = 1'b0;

                        neg_cond = 1'b0;
                        ide_cond = {64'd0, 2'd1, 1'b1}; // <s>, appear at cond-0, field-1
                        att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_CNT, 1'b0};    // ^cnt
                        val_cond = {64'd0, 2'd0, 1'b1}; // <c>, appear for the 1st time
                        ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                        ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                    end
                    64'd9: begin    // 3: <o> ^name inc
                        cond_rule_num = 64'd4;
                        cond_num = 64'd3;
                        last_cond = 1'b1;

                        neg_cond = 1'b0;
                        ide_cond = {64'd1, 2'd3, 1'b1}; // <o>, appear at cond-1, field-3
                        att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0};   // ^name
                        val_cond = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,  // inc
                                    `WMU_CODE_CONST_ENU_INC, 1'b0};
                        ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                        ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                    end
                default: begin
                    cond_rule_num = {`LOG2_MAX_RULE_NUM{1'b0}};
                    cond_num = 64'd1;
                    last_cond = 1'b0;
                    neg_cond = 1'b0;
                    ide_cond = {(`WMU_WL+1){1'b1}};
                    att_cond = {(`WMU_WL+1){1'b1}};
                    val_cond = {(`WMU_WL+1){1'b1}};
                    ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};
                    ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                end
            endcase
        end
    // write action
        always @(posedge clk) begin // set act_cnt
            if (~rstn) begin
                act_cnt <= 64'd0;
            end else begin
                if (act_init & act_bit_ptr == SPA_DATA_WIDTH - 1) begin
                    act_cnt <= act_cnt + 1;
                end
            end
        end
        always @(posedge clk) begin // set act_bit_ptr
            if (~rstn | ~act_init) begin
                act_bit_ptr <= 64'd0;
            end else begin
                act_bit_ptr <= (act_bit_ptr == SPA_DATA_WIDTH - 1) ? 64'd0 : act_bit_ptr + 1;
            end
        end
        assign action = {act_rule_num,  // prc_i_act_rule_num
                         elab_appl,     // prc_i_elab_appl
                         act_num,       // prc_i_act_num
                         last_act,      // prc_i_last_act
                         action_add, ide_action, att_action, val_action, math, oprd2_action};   // prc_i_action_spi
        always @(*) begin
            // set act_init
                if (act_cnt <= TOTAL_ACT_NUM) begin
                    act_init = 1'b1;
                end else begin
                    act_init = 1'b0;
                end
            case (act_cnt)
                // P1: propose*init*loop
                    64'd0: begin    // 0: + <s> ^operator <o>
                        act_rule_num = 64'd1;
                        act_num = 64'd0;
                        last_act = 1'b0;

                        action_add = 1'b1;   // +
                        ide_action = {64'd0, 2'd1, 1'b1};   // <s>, appear at cond-0, field-1
                        att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OPR, 1'b0};  // ^operator
                        val_action = {`WMU_FLAG_OPR, 11'd0, 2'd0, 1'b1};    // <o>, 0th var only appear at action
                        math = `MATH_FLAG_NOP;
                        oprd2_action = {(`WMU_WL+1){1'b0}};
                    end
                    64'd1: begin    // 1: + <o> ^name init
                        act_rule_num = 64'd1;
                        act_num = 64'd1;
                        last_act = 1'b1;

                        action_add = 1'b1;   // +
                        ide_action = {`WMU_FLAG_OPR, 11'd0, 2'd0, 1'b1};   // <o>, 0th var only appear at action
                        att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0};  // ^name
                        val_action = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU, // init
                                        `WMU_CODE_CONST_ENU_INIT, 1'b0};
                        math = `MATH_FLAG_NOP;
                        oprd2_action = {(`WMU_WL+1){1'b0}};
                    end
                // P2: apply*init*loop
                    64'd2: begin    // 0: + <s> ^name loop
                        act_rule_num = 64'd2;
                        act_num = 64'd0;
                        last_act = 1'b0;

                        action_add = 1'b1;   // +
                        ide_action = {64'd0, 2'd1, 1'b1};   // <s>, appear at cond-0, field-1
                        att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0};  // ^name
                        val_action = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU, // loop
                                        `WMU_CODE_CONST_ENU_LOOP, 1'b0};
                        math = `MATH_FLAG_NOP;
                        oprd2_action = {(`WMU_WL+1){1'b0}};
                    end
                    64'd3: begin    // 1: + <s> ^cnt 0
                        act_rule_num = 64'd2;
                        act_num = 64'd1;
                        last_act = 1'b1;

                        action_add = 1'b1;   // +
                        ide_action = {64'd0, 2'd1, 1'b1};   // <s>, appear at cond-0, field-1
                        att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_CNT, 1'b0};  // ^cnt
                        val_action = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_INT, 11'd0, 1'b0};   // 0
                        math = `MATH_FLAG_NOP;
                        oprd2_action = {(`WMU_WL+1){1'b0}};
                    end
                // P3: propose*inc
                    64'd4: begin    // 0: + <s> ^operator <o>
                        act_rule_num = 64'd3;
                        act_num = 64'd0;
                        last_act = 1'b0;

                        action_add = 1'b1;   // +
                        ide_action = {64'd0, 2'd1, 1'b1};   // <s>, appear at cond-0, field-1
                        att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OPR, 1'b0};  // ^operator
                        val_action = {`WMU_FLAG_OPR, 11'd0, 2'd0, 1'b1};    // <o>, 0th var only appear at action
                        math = `MATH_FLAG_NOP;
                        oprd2_action = {(`WMU_WL+1){1'b0}};
                    end
                    64'd5: begin    // 1: + <o> ^name inc
                        act_rule_num = 64'd3;
                        act_num = 64'd1;
                        last_act = 1'b1;

                        action_add = 1'b1;   // +
                        ide_action = {`WMU_FLAG_OPR, 11'd0, 2'd0, 1'b1};   // <o>, 0th var only appear at action
                        att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0}; // ^name
                        val_action = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,    // inc
                                        `WMU_CODE_CONST_ENU_INC, 1'b0};
                        math = `MATH_FLAG_NOP;
                        oprd2_action = {(`WMU_WL+1){1'b0}};
                    end
                // P4: apply*inc
                    64'd6: begin    // 0: - <s> ^cnt <c>
                        act_rule_num = 64'd4;
                        act_num = 64'd0;
                        last_act = 1'b0;

                        action_add = 1'b0;   // -
                        ide_action = {64'd0, 2'd1, 1'b1}; // <s>, appear at cond-0, field-1
                        att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_CNT, 1'b0};  // ^cnt
                        val_action = {64'd2, 2'd3, 1'b1}; // <c>, appear at cond-2, field-3
                        math = `MATH_FLAG_NOP;
                        oprd2_action = {(`WMU_WL+1){1'b0}};
                    end
                    64'd7: begin    // 1: + <s> ^cnt (+ <c> 1)
                        act_rule_num = 64'd4;
                        act_num = 64'd1;
                        last_act = 1'b1;

                        action_add = 1'b1;   // +
                        ide_action = {64'd0, 2'd1, 1'b1}; // <s>, appear at cond-0, field-1
                        att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_CNT, 1'b0};  // ^cnt
                        val_action = {64'd2, 2'd3, 1'b1};    // <c>, appear at cond-2, field-3
                        math = `MATH_FLAG_PLUS; // +
                        oprd2_action = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_INT, 11'd1, 1'b0};   // 1
                    end
                default: begin
                    act_rule_num = {`LOG2_MAX_RULE_NUM{1'b0}};
                    act_num = {LOG2_ACT_NUM{1'b0}};
                    last_act = 1'b0;
                    action_add = 1'b0;
                    ide_action = {(`WMU_WL+1){1'b1}};
                    att_action = {(`WMU_WL+1){1'b1}};
                    val_action = {(`WMU_WL+1){1'b1}};
                    math = `MATH_FLAG_NOP;
                    oprd2_action = {(`WMU_WL+1){1'b1}};
                end
            endcase
            elab_appl = (act_rule_num == 64'd2 |
                         act_rule_num == 64'd4);
        end

    // display simulation time
        reg [63:0] clk_cnt;
        reg [2:0] last_phase;
        always @(posedge clk) begin
            if (~rstn) begin
                clk_cnt <= 64'd0;
                last_phase <= INIT;
            end else begin
                clk_cnt <= clk_cnt + 1'b1;
                last_phase <= core_o_phase;
            end
            if (clk_cnt % 10000 == 64'd0) begin
                $display("Current Clock Period Number: %d", clk_cnt);
            end
            if (last_phase == INIT & core_o_phase != INIT) begin
                $display("Soar running...");
            end
        end

    // set Soar_Core input
        initial fork
            #0 core_i_prc_next_wme = 1'b0;
            #0 core_i_prc_wme_chng = 1'b0;

            #0                  core_i_rule_init = 1'b1;
            #(35000*CLK_PERIOD) core_i_rule_init = 1'b0;
        join
    // set Procedural_Mem input
        initial fork
            #0 prc_i_phase     = INIT;
            #0 prc_i_act       = 1'b0;
            #0 prc_i_del_add   = 1'b0;
            #0 prc_i_wme       = `ZERO(3*`WMU_WL);
            #0 prc_i_new_round = 1'b0;
            #0 prc_i_new_cycle = 1'b0;

            #(1000*CLK_PERIOD) prc_i_phase = ELA1;

            // + S1 ^superstate nil
            #(1100*CLK_PERIOD) prc_i_act     = 1'b1;
            #(1100*CLK_PERIOD) prc_i_del_add = 1'b1;
            #(1100*CLK_PERIOD) prc_i_wme     = 48'ha001_4001_6000;

            #(1101*CLK_PERIOD) prc_i_act     = 1'b0;
            #(1101*CLK_PERIOD) prc_i_del_add = 1'b0;
            #(1101*CLK_PERIOD) prc_i_wme     = `ZERO(3*`WMU_WL);

            #0                 prc_i_ack = 1'b0;
            #(1200*CLK_PERIOD) prc_i_ack = 1'b1;
            #(1201*CLK_PERIOD) prc_i_ack = 1'b0;
            #(1250*CLK_PERIOD) prc_i_ack = 1'b1;
            #(1251*CLK_PERIOD) prc_i_ack = 1'b0;
        join

    // connect ports
        `ifdef PG
            assign {top_vdd, top_vddio, top_vss, top_vssio} = {`ALL1(PG_NUM), `ALL1(PG_NUM), `ZERO(PG_NUM), `ZERO(PG_NUM)};
        `endif
        // Soar_Core
            // assign #(CLK_PERIOD/5) core_i_rule_init           = cond_init | act_init;
            // assign #(CLK_PERIOD/5) core_i_prc_next_wme        = prc_o_next_wme;
            // assign #(CLK_PERIOD/5) core_i_prc_wme_chng        = prc_o_wme_chng;
            assign #(CLK_PERIOD/5) core_i_prc_del_add_X_ram_d = (core_i_mode == MODE_RD_BUF) ? buf_i_data[3*`WMU_WL] : 1'b0;
            assign #(CLK_PERIOD/5) core_i_prc_wme_X_ram_d     = (core_i_mode == MODE_RD_BUF) ? buf_i_data[3*`WMU_WL-1:0] :
                                                (core_i_mode == MODE_RD_WME) ? wm_i_wme : `ZERO(3*`WMU_WL);
            assign #(CLK_PERIOD/5) core_i_sel_done_X_ram_w    = (core_i_mode == MODE_RD_BUF) ? buf_i_wrn :
                                                (core_i_mode == MODE_RD_WME) ? wm_i_wrn : 1'b1;
            assign #(CLK_PERIOD/5) core_i_sel_opr_num_X_ram_a = (core_i_mode == MODE_RD_BUF) ? {`ZERO(`OPR_NUM_WL-BUF_ADDR_WIDTH), buf_i_addr} :
                                                (core_i_mode == MODE_RD_WME) ? {`ZERO(`OPR_NUM_WL-`WME_ADDR_WIDTH), wm_i_addr} :
                                                `ZERO(`OPR_NUM_WL);
            assign #(CLK_PERIOD/5) core_i_wme_chng            = 1'b0;
            assign #(CLK_PERIOD/5) core_i_del_add             = 1'b0;
            assign #(CLK_PERIOD/5) core_i_wme                 = {(3*`WMU_WL){1'b0}};
            assign #(CLK_PERIOD/5) core_i_input_done          = 1'b1;
            assign #(CLK_PERIOD/5) core_i_next_wme            = 1'b0;
        // Procedural_Mem
            // assign #(CLK_PERIOD/5) prc_i_phase     = core_o_phase;
            // assign #(CLK_PERIOD/5) prc_i_act       = core_o_prc_act;
            // assign #(CLK_PERIOD/5) prc_i_del_add   = core_o_prc_del_add_X_ram_q;
            // assign #(CLK_PERIOD/5) prc_i_wme       = core_o_prc_wme_X_ram_q;
            // assign #(CLK_PERIOD/5) prc_i_new_round = core_o_prc_new_round;
            // assign #(CLK_PERIOD/5) prc_i_new_cycle = core_o_new_cycle;
            // assign #(CLK_PERIOD/5) prc_i_ack       = core_o_prc_ack;
            assign #(CLK_PERIOD/5) prc_i_min_rule_num  = `ZERO(`LOG2_MAX_RULE_NUM);
            assign #(CLK_PERIOD/5) prc_i_cond_init_spi = cond_init;
            assign #(CLK_PERIOD/5) prc_i_cond_spi      = condition[SPC_DATA_WIDTH-1-cond_bit_ptr];
            assign #(CLK_PERIOD/5) prc_i_act_init_spi  = act_init;
            assign #(CLK_PERIOD/5) prc_i_action_spi    = action[SPA_DATA_WIDTH-1-act_bit_ptr];
            assign #(CLK_PERIOD/5) prc_i_mode          = MODE_PM;
        // State_Monitor
            `ifdef IO
                assign mnt_i_wm_wme = u_Soar_Core.u_Chip_Top.u_Working_Memory.Memory[mnt_o_wm_addr];
            `else
                assign mnt_i_wm_wme = u_Soar_Core.u_Working_Memory.Memory[mnt_o_wm_addr];
            `endif
        // for debug
            assign wm_o_wme   = core_o_prc_wme_X_ram_q;
            assign buf_o_data = {core_o_prc_del_add_X_ram_q, core_o_prc_wme_X_ram_q};

    // u_Soar_Core
    `ifdef IO
        Chip_Top_IO #(.BUF_ADDR_WIDTH(BUF_ADDR_WIDTH), .PG_NUM(PG_NUM)) u_Soar_Core(
            .core_i_rule_init_pad           ( core_i_rule_init ),
            .core_o_phase_pad               ( core_o_phase[2:0] ),
            .core_i_prc_next_wme_pad        ( core_i_prc_next_wme ),
            .core_o_prc_act_X_pad           ( core_o_prc_act ),
            .core_o_prc_del_add_X_ram_q_pad ( core_o_prc_del_add_X_ram_q ),
            .core_o_prc_wme_X_ram_q_pad     ( core_o_prc_wme_X_ram_q[3*`WMU_WL-1 : 0] ),
            .core_i_prc_wme_chng_pad        ( core_i_prc_wme_chng ),
            .core_i_prc_del_add_X_ram_d_pad ( core_i_prc_del_add_X_ram_d ),
            .core_i_prc_wme_X_ram_d_pad     ( core_i_prc_wme_X_ram_d[3*`WMU_WL-1 : 0] ),
            .core_o_prc_new_round_pad       ( core_o_prc_new_round ),
            .core_o_new_cycle_pad           ( core_o_new_cycle ),
            .core_o_prc_ack_pad             ( core_o_prc_ack ),
            .core_i_sel_done_X_ram_w_pad    ( core_i_sel_done_X_ram_w ),
            .core_i_sel_opr_num_X_ram_a_pad ( core_i_sel_opr_num_X_ram_a ),
            .core_o_sel_req_pad             ( core_o_sel_req ),
            .core_i_wme_chng_pad            ( core_i_wme_chng ),
            .core_i_del_add_pad             ( core_i_del_add ),
            .core_i_wme_X_pad               ( core_i_wme[3*`WMU_WL-1 : 0] ),
            .core_i_input_done_pad          ( core_i_input_done ),
            .core_o_next_wme_X_pad          ( core_o_next_wme ),
            .core_i_next_wme_pad            ( core_i_next_wme ),
            .core_o_max_wm_addr_pad         ( core_o_max_wm_addr ),
            `ifdef PG
                .VDD   ( top_vdd[PG_NUM-1:0] ),
                .VDDIO ( top_vddio[PG_NUM-1:0] ),
                .VSS   ( top_vss[PG_NUM-1:0] ),
                .VSSIO ( top_vssio[PG_NUM-1:0] ),
            `endif
            .i_clk_pad  ( clk ),
            .i_rstn_pad ( rstn ),
            .i_mode_pad ( core_i_mode[1:0] ),
            .o_clk_pad  ()
        );
    `else
        Chip_Top #(.BUF_ADDR_WIDTH(BUF_ADDR_WIDTH)) u_Soar_Core(
            .core_i_rule_init           ( core_i_rule_init ),
            .core_o_phase               ( core_o_phase[2:0] ),
            .core_i_prc_next_wme        ( core_i_prc_next_wme ),
            .core_o_prc_act_X           ( core_o_prc_act ),
            .core_o_prc_del_add_X_ram_q ( core_o_prc_del_add_X_ram_q ),
            .core_o_prc_wme_X_ram_q     ( core_o_prc_wme_X_ram_q[3*`WMU_WL-1 : 0] ),
            .core_i_prc_wme_chng        ( core_i_prc_wme_chng ),
            .core_i_prc_del_add_X_ram_d ( core_i_prc_del_add_X_ram_d ),
            .core_i_prc_wme_X_ram_d     ( core_i_prc_wme_X_ram_d[3*`WMU_WL-1 : 0] ),
            .core_o_prc_new_round       ( core_o_prc_new_round ),
            .core_o_new_cycle           ( core_o_new_cycle ),
            .core_o_prc_ack             ( core_o_prc_ack ),
            .core_i_sel_done_X_ram_w    ( core_i_sel_done_X_ram_w ),
            .core_i_sel_opr_num_X_ram_a ( core_i_sel_opr_num_X_ram_a ),
            .core_o_sel_req             ( core_o_sel_req ),
            .core_i_wme_chng            ( core_i_wme_chng ),
            .core_i_del_add             ( core_i_del_add ),
            .core_i_wme_X               ( core_i_wme[3*`WMU_WL-1 : 0] ),
            .core_i_input_done          ( core_i_input_done ),
            .core_o_next_wme_X          ( core_o_next_wme ),
            .core_i_next_wme            ( core_i_next_wme ),
            .core_o_wme                 ( core_o_wme[3*`WMU_WL-1 : 0] ),
            .core_o_max_wm_addr         ( core_o_max_wm_addr ),
            .i_clk  ( clk ),
            .i_rstn ( rstn ),
            .i_mode ( core_i_mode[1:0] ),
            .o_clk  ()
        );
    `endif
    State_Monitor u_State_Monitor(
        .STATE_NAME    ( STATE_NAME ),
        .i_clk         ( clk ),
        .i_rstn        ( rstn ),
        .i_max_wm_addr ( core_o_max_wm_addr[`WME_ADDR_WIDTH - 1 : 0] ),
        .i_wm_wme      ( mnt_i_wm_wme[3*`WMU_WL - 1 : 0] ),
        .o_wm_addr     ( mnt_o_wm_addr[`WME_ADDR_WIDTH-1 : 0] ),
        .o_sel_done    ( mnt_o_sel_done ),
        .o_sel_opr_num ( mnt_o_sel_opr_num[`OPR_NUM_WL-1:0] )
    );
    // Procedural_Mem
        parameter RULE_NUM = 2, LOG2_RULE_NUM = 1;
        `ifdef IO
            Chip_Top_IO #(.BUF_ADDR_WIDTH  (BUF_ADDR_WIDTH), .PG_NUM(PG_NUM), // act as Procedural_Mem
                          .RULE_NUM        (RULE_NUM),  .LOG2_RULE_NUM  (LOG2_RULE_NUM),
                          .COND_NUM        (COND_NUM),  .LOG2_COND_NUM  (LOG2_COND_NUM),
                          .TOKEN_NUM       (TOKEN_NUM), .LOG2_TOKEN_NUM (LOG2_TOKEN_NUM),
                          .ACT_NUM         (ACT_NUM),   .LOG2_ACT_NUM   (LOG2_ACT_NUM),
                          .AMEM_ADDR_WIDTH (AMEM_ADDR_WIDTH)) u_Procedural_Mem(
                .core_i_rule_init_pad           (),
                .core_o_phase_pad               (),
                .core_i_prc_next_wme_pad        (),
                .core_o_prc_act_X_pad           ( prc_o_wme_chng ),
                .core_o_prc_del_add_X_ram_q_pad ( prc_o_del_add ),
                .core_o_prc_wme_X_ram_q_pad     ( prc_o_wme[3*`WMU_WL-1 : 0] ),
                .core_i_prc_wme_chng_pad        (),
                .core_i_prc_del_add_X_ram_d_pad ( prc_i_del_add ),
                .core_i_prc_wme_X_ram_d_pad     ( prc_i_wme[3*`WMU_WL-1 : 0] ),
                .core_o_prc_new_round_pad       (),
                .core_o_new_cycle_pad           (),
                .core_o_prc_ack_pad             (),
                .core_i_sel_done_X_ram_w_pad    (),
                .core_i_sel_opr_num_X_ram_a_pad (),
                .core_o_sel_req_pad             (),
                .core_i_wme_chng_pad            (),
                .core_i_del_add_pad             (),
                .core_i_wme_X_pad               ( prc_i_mux_pin[3*`WMU_WL-1 : 0] ),
                .core_i_input_done_pad          (),
                .core_o_next_wme_X_pad          ( prc_o_next_wme ),
                .core_i_next_wme_pad            (),
                .core_o_max_wm_addr_pad         (),
                `ifdef PG
                    .VDD   ( top_vdd[PG_NUM-1:0] ),
                    .VDDIO ( top_vddio[PG_NUM-1:0] ),
                    .VSS   ( top_vss[PG_NUM-1:0] ),
                    .VSSIO ( top_vssio[PG_NUM-1:0] ),
                `endif
                .i_clk_pad  ( clk ),
                .i_rstn_pad ( rstn ),
                .i_mode_pad ( prc_i_mode[1:0] ),
                .o_clk_pad  ()
            );
        `else
            Chip_Top #(.BUF_ADDR_WIDTH  (BUF_ADDR_WIDTH), .PG_NUM(PG_NUM), // act as Procedural_Mem
                       .RULE_NUM        (RULE_NUM),  .LOG2_RULE_NUM  (LOG2_RULE_NUM),
                       .COND_NUM        (COND_NUM),  .LOG2_COND_NUM  (LOG2_COND_NUM),
                       .TOKEN_NUM       (TOKEN_NUM), .LOG2_TOKEN_NUM (LOG2_TOKEN_NUM),
                       .ACT_NUM         (ACT_NUM),   .LOG2_ACT_NUM   (LOG2_ACT_NUM),
                       .AMEM_ADDR_WIDTH (AMEM_ADDR_WIDTH)) u_Procedural_Mem(
                .core_i_rule_init           (),
                .core_o_phase               (),
                .core_i_prc_next_wme        (),
                .core_o_prc_act_X           ( prc_o_wme_chng ),
                .core_o_prc_del_add_X_ram_q ( prc_o_del_add ),
                .core_o_prc_wme_X_ram_q     ( prc_o_wme[3*`WMU_WL-1 : 0] ),
                .core_i_prc_wme_chng        (),
                .core_i_prc_del_add_X_ram_d ( prc_i_del_add ),
                .core_i_prc_wme_X_ram_d     ( prc_i_wme[3*`WMU_WL-1 : 0] ),
                .core_o_prc_new_round       (),
                .core_o_new_cycle           (),
                .core_o_prc_ack             (),
                .core_i_sel_done_X_ram_w    (),
                .core_i_sel_opr_num_X_ram_a (),
                .core_o_sel_req             (),
                .core_i_wme_chng            (),
                .core_i_del_add             (),
                .core_i_wme_X               ( prc_i_mux_pin[3*`WMU_WL-1 : 0] ),
                .core_i_input_done          (),
                .core_o_next_wme_X          ( prc_o_next_wme ),
                .core_i_next_wme            (),
                .core_o_wme                 (),
                .core_o_max_wm_addr         (),
                .i_clk  ( clk ),
                .i_rstn ( rstn ),
                .i_mode ( prc_i_mode[1:0] ),
                .o_clk  ()
            );
        `endif
        localparam PRC_I_MIN_RULE_NUM_TAIL = 0; //0
        localparam PRC_I_MIN_RULE_NUM_HEAD = PRC_I_MIN_RULE_NUM_TAIL + `LOG2_MAX_RULE_NUM - 1; // 4
        localparam PRC_I_PHASE_TAIL        = PRC_I_MIN_RULE_NUM_HEAD + 1; // 5
        localparam PRC_I_PHASE_HEAD        = PRC_I_PHASE_TAIL + 3 - 1;    // 7
        localparam PRC_I_COND_INIT_SPI_IDX = PRC_I_PHASE_HEAD + 1;        // 8
        localparam PRC_I_COND_SPI_IDX      = PRC_I_COND_INIT_SPI_IDX + 1; // 9
        localparam PRC_I_ACT_INIT_SPI_IDX  = PRC_I_COND_SPI_IDX + 1;      // 10
        localparam PRC_I_ACTION_SPI_IDX    = PRC_I_ACT_INIT_SPI_IDX + 1;  // 11
        localparam PRC_I_ACT_SPI_IDX       = PRC_I_ACTION_SPI_IDX + 1;    // 12
        localparam PRC_I_NEW_ROUND_IDX     = PRC_I_ACT_SPI_IDX + 1;       // 13
        localparam PRC_I_NEW_CYCLE_IDX     = PRC_I_NEW_ROUND_IDX + 1;     // 14
        localparam PRC_I_ACK_SPI_IDX       = PRC_I_NEW_CYCLE_IDX + 1;     // 15
        assign prc_i_mux_pin[PRC_I_MIN_RULE_NUM_HEAD:PRC_I_MIN_RULE_NUM_TAIL] = prc_i_min_rule_num;
        assign prc_i_mux_pin[PRC_I_PHASE_HEAD:PRC_I_PHASE_TAIL] = prc_i_phase;
        assign prc_i_mux_pin[PRC_I_COND_INIT_SPI_IDX] = prc_i_cond_init_spi;
        assign prc_i_mux_pin[PRC_I_COND_SPI_IDX]      = prc_i_cond_spi;
        assign prc_i_mux_pin[PRC_I_ACT_INIT_SPI_IDX]  = prc_i_act_init_spi;
        assign prc_i_mux_pin[PRC_I_ACTION_SPI_IDX]    = prc_i_action_spi;
        assign prc_i_mux_pin[PRC_I_ACT_SPI_IDX]       = prc_i_act;
        assign prc_i_mux_pin[PRC_I_NEW_ROUND_IDX]     = prc_i_new_round;
        assign prc_i_mux_pin[PRC_I_NEW_CYCLE_IDX]     = prc_i_new_cycle;
        assign prc_i_mux_pin[PRC_I_ACK_SPI_IDX]       = prc_i_ack;
        assign prc_i_mux_pin[3*`WMU_WL-1:PRC_I_ACK_SPI_IDX+1] = `ZERO(3*`WMU_WL-1-PRC_I_ACK_SPI_IDX);

    `ifdef DUMP_FSDB
        initial begin
            $fsdbDumpfile("test_Chip_Top_separate.fsdb");
            $fsdbDumpvars(0, "+mda");   // mda = multiple dimension array
        end
    `endif

endmodule
