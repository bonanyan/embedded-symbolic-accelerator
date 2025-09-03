// test case:    water-jug or blocks-world or loop, can be decided by line 189~191
// ground truth: ref_wj_str_9Chip.txt or ref_bw_str_9Chip.txt or ref_lp_str_9Chip.txt

`timescale 10ps/1ps
// `define POST_SYN_SIM TRUE
`define POST_LAYOUT_SIM TRUE
`define MULTI_PM TRUE
`define DUMP_FSDB TRUE

`define IO TRUE
// `define PG TRUE

`include "../../../RTL/global_param.v"
`include "task_specific_param.v"

`ifdef POST_LAYOUT_SIM
    `ifdef IO
        `include "../../../Back_End/Chip_Top_IO/result/final/Chip_Top_IO_routing.vg" // comment the first 3435313 lines in file Chip_Top_IO_routing.vg
    `endif
    `include "../../../Back_End/Chip_Top/result/final/Chip_Top_routing.vg" // comment the first 3432311 lines in file Chip_Top_routing.vg
    `include "../../../Back_End/Soar_Core/result/final/Soar_Core_routing.vg"
    `include "../../../Back_End/Rete_Rule/result/final/Rete_Rule_routing.vg"
`else
    `ifdef POST_SYN_SIM
        // `include "../../DC/Chip_Top_IO/result/mapped/Chip_Top_IO.v"
        `include "../../DC/Chip_Top/result/mapped/Chip_Top.v"
        // `include "../../DC/Soar_Core/result/mapped/Soar_Core.v"
        // `include "../../DC/Procedural_Mem/result/mapped/Procedural_Mem.v"
    `endif
`endif

module test_Chip_Top();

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
    // localparam RESET_CLK_PERIOD_NUM  = 64'd100000;
    localparam RESET_CLK_PERIOD_NUM  = 64'd1500000;
    localparam RUN_CLK_PERIOD_NUM    = 2*RESET_CLK_PERIOD_NUM; // the number of clock period when Soar is running
    // localparam RUN_CLK_PERIOD_NUM    = 64'd10;
    localparam TOTAL_CLK_PERIOD_NUM  = RUN_CLK_PERIOD_NUM + RD_WME_CLK_PERIOD_NUM + RD_BUF_CLK_PERIOD_NUM; // 200000+1024+256 = 201280 cycles = 4025600000ps
    // localparam TOTAL_CLK_PERIOD_NUM  = 64'd100000;

    reg clk, rstn;

    always #(CLK_PERIOD/2) clk=~clk;
    initial fork
        clk = 1'b0;
        rstn = 1'b0;
        #(CLK_PERIOD) rstn = 1'b1;
        // #(CLK_PERIOD*RESET_CLK_PERIOD_NUM) rstn = 1'b0;
        // #(CLK_PERIOD*(RESET_CLK_PERIOD_NUM+1)) rstn = 1'b1;
        #(CLK_PERIOD*TOTAL_CLK_PERIOD_NUM) $finish;
        // #(CLK_PERIOD) $display(u_Soar_Core.PORE);
        // #(CLK_PERIOD*100) $display(u_Soar_Core.PORE);
    join

    // Serial to Parallel for Condition initialization (SPC) Data Width: 82
    localparam SPC_DATA_WIDTH = `LOG2_MAX_RULE_NUM +    // prc_i_cond_rule_num[`LOG2_MAX_RULE_NUM-1 : 0]
                                LOG2_COND_NUM +         // prc_i_cond_num[LOG2_COND_NUM-1 : 0]
                                1 +                     // prc_i_last_cond
                                1 +                     // prc_i_neg_cond
                                3*(`WMU_WL+1) +         // prc_i_cond_spi[3*(`WMU_WL+1)-1 : 0]
                                `EXTEND_COND_ID_WL+`WMU_WL+1;   // prc_i_ext_cond[`EXTEND_COND_ID_WL+`WMU_WL : 0]
    // Serial to Parallel for Action initialization (SPA) Data Width: 85
    localparam SPA_DATA_WIDTH = `LOG2_MAX_RULE_NUM +    // prc_i_act_rule_num[`LOG2_MAX_RULE_NUM-1 : 0]
                                1 +                     // prc_i_elab_appl
                                LOG2_ACT_NUM +          // prc_i_act_num[LOG2_ACT_NUM-1 : 0]
                                1 +                     // prc_i_last_act
                                4*(`WMU_WL+1)+`MATH_FLAG_WL+1;  // prc_i_action_spi[4*(`WMU_WL+1)+`MATH_FLAG_WL : 0]

    `ifdef PG
        wire [PG_NUM-1:0] top_vdd, top_vddio, top_vss, top_vssio;
    `endif
    // Soar_Core ports
        wire                         core_i_rule_init;
        wire                         core_i_prc_next_wme;
        wire                         core_o_prc_act;
        wire                         core_o_prc_del_add_X_ram_q;
        wire [3*`WMU_WL-1 : 0]       core_o_prc_wme_X_ram_q;
        wire                         core_i_prc_wme_chng;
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
        wire [2:0]             prc_i_phase;
        wire                   prc_i_cond_init_spi;
        wire                   prc_i_cond_spi;
        wire                   prc_i_act_init_spi;
        wire                   prc_i_action_spi;
        wire                   prc_i_act;
        wire                   prc_i_del_add;
        wire [3*`WMU_WL-1 : 0] prc_i_wme;
        wire                   prc_o_next_wme;
        wire                   prc_i_new_round;
        wire                   prc_i_new_cycle;
        wire                   prc_i_ack;
        wire                   prc_o_wme_chng;
        wire                   prc_o_del_add;
        wire [3*`WMU_WL-1 : 0] prc_o_wme;
        wire [1:0]             prc_i_mode;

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

    localparam STATE_NAME = "water-jug", TOTAL_COND_NUM = 64'd53, TOTAL_ACT_NUM = 64'd36;
    // parameter STATE_NAME = "blocks-world", TOTAL_COND_NUM = 64'd40, TOTAL_ACT_NUM = 64'd63;
    // parameter STATE_NAME = "loop", TOTAL_COND_NUM = 64'd10, TOTAL_ACT_NUM = 64'd8;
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
            if (STATE_NAME == "water-jug") begin
                case (cond_cnt)
                    ////////////////////// P1(P3 in Soar): elaborations*elaborate*empty
                        64'd0: begin    // 0: <s> ^name water-jug
                            cond_rule_num = 64'd1;
                            cond_num = 64'd0;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd0, 1'b1}; // <s>, appear for the 1st time
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0};   // ^name
                            val_cond = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,  // water-jug
                                        `WMU_CODE_CONST_ENU_JUG, 1'b0};
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd1: begin    // 1: <s> ^jug <j>
                            cond_rule_num = 64'd1;
                            cond_num = 64'd1;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd1, 1'b1}; // <s>, appear at cond-0, field-1
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_JUG, 1'b0};    // ^jug
                            val_cond = {64'd0, 2'd0, 1'b1}; // <j>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd2: begin    // 2: <j> ^volume <v>
                            cond_rule_num = 64'd1;
                            cond_num = 64'd2;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd1, 2'd3, 1'b1}; // <j>, appear at cond-1, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_VOL, 1'b0};    // ^volume
                            val_cond = {64'd0, 2'd0, 1'b1}; // <v>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd3: begin    // 3: <j> ^contents <c>
                            cond_rule_num = 64'd1;
                            cond_num = 64'd3;
                            last_cond = 1'b1;

                            neg_cond = 1'b0;
                            ide_cond = {64'd1, 2'd3, 1'b1}; // <j>, appear at cond-1, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_CON, 1'b0};    // ^contents
                            val_cond = {64'd0, 2'd0, 1'b1}; // <c>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                    ////////////////////// P2(P10 in Soar): water-jug*propose*empty
                        64'd4: begin    // 0: <s> ^name water-jug
                            cond_rule_num = 64'd2;
                            cond_num = 64'd0;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd0, 1'b1}; // <s>, appear for the 1st time
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0};   // ^name
                            val_cond = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,  // water-jug
                                        `WMU_CODE_CONST_ENU_JUG, 1'b0};
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd5: begin    // 1: <s> ^jug <j>
                            cond_rule_num = 64'd2;
                            cond_num = 64'd1;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd1, 1'b1}; // <s>, appear at cond-0, field-1
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_JUG, 1'b0};    // ^jug
                            val_cond = {64'd0, 2'd0, 1'b1}; // <j>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd6: begin    // 2: <j> ^contents {<c> > 0}
                            cond_rule_num = 64'd2;
                            cond_num = 64'd2;
                            last_cond = 1'b1;

                            neg_cond = 1'b0;
                            ide_cond = {64'd1, 2'd3, 1'b1}; // <j>, appear at cond-1, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_CON, 1'b0};    // ^contents
                            val_cond = {64'd0, 2'd0, 1'b1}; // <c>, appear for the 1st time
                            ext_cond_id = `EXTEND_COND_ID_GT;   // >
                            ext_cond_wmu = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_INT, 11'd0, 1'b0};
                        end
                    ////////////////////// P3(P11 in Soar): water-jug*apply*empty
                        64'd7: begin    // 0: <s> ^name water-jug
                            cond_rule_num = 64'd3;
                            cond_num = 64'd0;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd0, 1'b1}; // <s>, appear for the 1st time
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0};   // ^name
                            val_cond = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,  // water-jug
                                        `WMU_CODE_CONST_ENU_JUG, 1'b0};
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd8: begin    // 1: <s> ^operator <op>
                            cond_rule_num = 64'd3;
                            cond_num = 64'd1;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd1, 1'b1}; // <s>, appear at cond-0, field-1
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OPR, 1'b0};    // ^operator
                            val_cond = {64'd0, 2'd0, 1'b1}; // <op>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd9: begin    // 2: <s> ^jug <j>
                            cond_rule_num = 64'd3;
                            cond_num = 64'd2;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd1, 1'b1}; // <s>, appear at cond-0, field-1
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_JUG, 1'b0};    // ^jug
                            val_cond = {64'd0, 2'd0, 1'b1}; // <j>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd10: begin   // 3: <op> ^name empty
                            cond_rule_num = 64'd3;
                            cond_num = 64'd3;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd1, 2'd3, 1'b1}; // <op>, appear at cond-1, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0};   // ^name
                            val_cond = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,  // empty
                                        `WMU_CODE_CONST_ENU_EMP, 1'b0};
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd11: begin   // 4: <op> ^empty-jug <j>
                            cond_rule_num = 64'd3;
                            cond_num = 64'd4;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd1, 2'd3, 1'b1}; // <op>, appear at cond-1, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_EMP_JUG, 1'b0};    // ^empty-jug
                            val_cond = {64'd2, 2'd3, 1'b1}; // <j>, appear at cond-2, field-3                        
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd12: begin   // 5: <j> ^volume <volume>
                            cond_rule_num = 64'd3;
                            cond_num = 64'd5;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd2, 2'd3, 1'b1}; // <j>, appear at cond-2, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_VOL, 1'b0};    // ^volume
                            val_cond = {64'd0, 2'd0, 1'b1}; // <volume>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd13: begin   // 6: <j> ^contents <contents>
                            cond_rule_num = 64'd3;
                            cond_num = 64'd6;
                            last_cond = 1'b1;

                            neg_cond = 1'b0;
                            ide_cond = {64'd2, 2'd3, 1'b1}; // <j>, appear at cond-2, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_CON, 1'b0};    // ^contents
                            val_cond = {64'd0, 2'd0, 1'b1}; // <contents>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                    ////////////////////// P4(P12 in Soar): water-jug*propose*fill
                        64'd14: begin   // 0: <s> ^name water-jug
                            cond_rule_num = 64'd4;
                            cond_num = 64'd0;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd0, 1'b1}; // <s>, appear for the 1st time
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0};   // ^name
                            val_cond = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,  // water-jug
                                        `WMU_CODE_CONST_ENU_JUG, 1'b0};
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd15: begin   // 1: <s> ^jug <j>
                            cond_rule_num = 64'd4;
                            cond_num = 64'd1;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd1, 1'b1}; // <s>, appear at cond-0, field-1
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_JUG, 1'b0};    // ^jug
                            val_cond = {64'd0, 2'd0, 1'b1}; // <j>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd16: begin   // 2: <j> ^empty {<e> > 0}
                            cond_rule_num = 64'd4;
                            cond_num = 64'd2;
                            last_cond = 1'b1;

                            neg_cond = 1'b0;
                            ide_cond = {64'd1, 2'd3, 1'b1}; // <j>, appear at cond-1, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_EMP, 1'b0};    // ^empty
                            val_cond = {64'd0, 2'd0, 1'b1}; // <e>, appear for the 1st time
                            ext_cond_id = `EXTEND_COND_ID_GT;   // >
                            ext_cond_wmu = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_INT, 11'd0, 1'b0};
                        end
                    ////////////////////// P5(P13 in Soar): water-jug*apply*fill
                        64'd17: begin   // 0: <s> ^name water-jug
                            cond_rule_num = 64'd5;
                            cond_num = 64'd0;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd0, 1'b1}; // <s>, appear for the 1st time
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0};   // ^name
                            val_cond = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,  // water-jug
                                        `WMU_CODE_CONST_ENU_JUG, 1'b0};
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd18: begin   // 1: <s> ^operator <op>
                            cond_rule_num = 64'd5;
                            cond_num = 64'd1;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd1, 1'b1}; // <s>, appear at cond-0, field-1
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OPR, 1'b0};    // ^operator
                            val_cond = {64'd0, 2'd0, 1'b1}; // <op>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd19: begin   // 2: <s> ^jug <j>
                            cond_rule_num = 64'd5;
                            cond_num = 64'd2;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd1, 1'b1}; // <s>, appear at cond-0, field-1
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_JUG, 1'b0};    // ^jug
                            val_cond = {64'd0, 2'd0, 1'b1}; // <j>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd20: begin   // 3: <op> ^name fill
                            cond_rule_num = 64'd5;
                            cond_num = 64'd3;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd1, 2'd3, 1'b1}; // <op>, appear at cond-1, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0};   // ^name
                            val_cond = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,  // fill
                                        `WMU_CODE_CONST_ENU_FILL, 1'b0};
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd21: begin   // 4: <op> ^fill-jug <j>
                            cond_rule_num = 64'd5;
                            cond_num = 64'd4;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd1, 2'd3, 1'b1}; // <op>, appear at cond-1, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_FILL_JUG, 1'b0};   // ^fill-jug
                            val_cond = {64'd2, 2'd3, 1'b1}; // <j>, appear at cond-2, field-3                        
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd22: begin   // 5: <j> ^volume <volume>
                            cond_rule_num = 64'd5;
                            cond_num = 64'd5;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd2, 2'd3, 1'b1}; // <j>, appear at cond-2, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_VOL, 1'b0};    // ^volume
                            val_cond = {64'd0, 2'd0, 1'b1}; // <volume>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd23: begin   // 6: <j> ^contents <contents>
                            cond_rule_num = 64'd5;
                            cond_num = 64'd6;
                            last_cond = 1'b1;

                            neg_cond = 1'b0;
                            val_cond = {64'd2, 2'd3, 1'b1}; // <j>, appear at cond-2, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_CON, 1'b0};    // ^contents
                            val_cond = {64'd0, 2'd0, 1'b1}; // <contents>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                    ////////////////////// P6(P14 in Soar): propose*initialize-water-jug
                        64'd24: begin   // 0: <s> ^superstate nil
                            cond_rule_num = 64'd6;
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
                        64'd25: begin   // 1: - <s> ^name <n>
                            cond_rule_num = 64'd6;
                            cond_num = 64'd1;
                            last_cond = 1'b1;

                            neg_cond = 1'b1;
                            ide_cond = {64'd0, 2'd1, 1'b1};  // <s>, appear at cond-0, field-1
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0};    // ^name
                            val_cond = {64'd0, 2'd0, 1'b1};  // <n>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};    // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                    ////////////////////// P7(P15 in Soar): apply*initialize-water-jug
                        64'd26: begin   // 0: <s> ^operator <o>
                            cond_rule_num = 64'd7;
                            cond_num = 64'd0;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd0, 1'b1};  // <s>, appear for the 1st time
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OPR, 1'b0};    // ^operator
                            val_cond = {64'd0, 2'd0, 1'b1};  // <o>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};    // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd27: begin   // 1: <o> ^name initialize-water-jug
                            cond_rule_num = 64'd7;
                            cond_num = 64'd1;
                            last_cond = 1'b1;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd3, 1'b1};  // <o>, appear at cond-0, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0};    // ^name
                            val_cond = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,   // initialize-water-jug
                                        `WMU_CODE_CONST_ENU_INIT, 1'b0};
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};    // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                    ////////////////////// P8(P16 in Soar): water-jug*propose*pour
                        64'd28: begin   // 0: <s> ^name water-jug
                            cond_rule_num = 64'd8;
                            cond_num = 64'd0;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd0, 1'b1}; // <s>, appear for the 1st time
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0};   // ^name
                            val_cond = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,  // water-jug
                                        `WMU_CODE_CONST_ENU_JUG, 1'b0};
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd29: begin   // 1: <s> ^jug <i>
                            cond_rule_num = 64'd8;
                            cond_num = 64'd1;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd1, 1'b1}; // <s>, appear at cond-0, field-1
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_JUG, 1'b0};    // ^jug
                            val_cond = {64'd0, 2'd0, 1'b1}; // <j>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd30: begin   // 2: <s> ^jug {<j> <> <i>}
                            cond_rule_num = 64'd8;
                            cond_num = 64'd2;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd1, 1'b1}; // <s>, appear at cond-0, field-1
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_JUG, 1'b0};    // ^jug
                            val_cond = {64'd0, 2'd0, 1'b1}; // <j>, appear for the 1st time
                            ext_cond_id = `EXTEND_COND_ID_NE;   // <>
                            ext_cond_wmu = {64'd1, 2'd3, 1'b1}; // <i>, appear at cond-1, field-3
                        end
                        64'd31: begin   // 3: <i> ^contents {<c> > 0}
                            cond_rule_num = 64'd8;
                            cond_num = 64'd3;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd1, 2'd3, 1'b1}; // <i>, appear at cond-1, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_CON, 1'b0};    // ^contents
                            val_cond = {64'd0, 2'd0, 1'b1}; // <c>, appear for the 1st time
                            ext_cond_id = `EXTEND_COND_ID_GT;   // >
                            ext_cond_wmu = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_INT, 11'd0, 1'b0};
                        end
                        64'd32: begin   // 4: <j> ^empty {<e> > 0}
                            cond_rule_num = 64'd8;
                            cond_num = 64'd4;
                            last_cond = 1'b1;

                            neg_cond = 1'b0;
                            ide_cond = {64'd2, 2'd3, 1'b1}; // <j>, appear at cond-2, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_EMP, 1'b0};    // ^empty
                            val_cond = {64'd0, 2'd0, 1'b1}; // <e>, appear for the 1st time
                            ext_cond_id = `EXTEND_COND_ID_GT;   // >
                            ext_cond_wmu = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_INT, 11'd0, 1'b0};
                        end
                    ////////////////////// P9(P17 in Soar): water-jug*apply*pour*will-empty-empty-jug
                        64'd33: begin   // 0: <s> ^name water-jug
                            cond_rule_num = 64'd9;
                            cond_num = 64'd0;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd0, 1'b1}; // <s>, appear for the 1st time
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0};   // ^name
                            val_cond = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,  // water-jug
                                        `WMU_CODE_CONST_ENU_JUG, 1'b0};
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd34: begin   // 1: <s> ^operator <op>
                            cond_rule_num = 64'd9;
                            cond_num = 64'd1;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd1, 1'b1}; // <s>, appear at cond-0, field-1
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OPR, 1'b0};    // ^operator
                            val_cond = {64'd0, 2'd0, 1'b1}; // <op>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd35: begin   // 2: <op> ^name pour
                            cond_rule_num = 64'd9;
                            cond_num = 64'd2;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd1, 2'd3, 1'b1}; // <op>, appear at cond-1, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0};   // ^name
                            val_cond = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,  // pour
                                        `WMU_CODE_CONST_ENU_POU, 1'b0};
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd36: begin   // 3: <op> ^empty-jug <i>
                            cond_rule_num = 64'd9;
                            cond_num = 64'd3;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd1, 2'd3, 1'b1}; // <op>, appear at cond-1, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_EMP_JUG, 1'b0};   // ^empty-jug
                            val_cond = {64'd0, 2'd0, 1'b1}; // <i>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd37: begin   // 4: <op> ^fill-jug <j>
                            cond_rule_num = 64'd9;
                            cond_num = 64'd4;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd1, 2'd3, 1'b1}; // <op>, appear at cond-1, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_FILL_JUG, 1'b0};   // ^fill-jug
                            val_cond = {64'd0, 2'd0, 1'b1}; // <j>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd38: begin   // 5: <j> ^volume <j_volume>
                            cond_rule_num = 64'd9;
                            cond_num = 64'd5;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd4, 2'd3, 1'b1}; // <j>, appear at cond-4, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_VOL, 1'b0};    // ^volume
                            val_cond = {64'd0, 2'd0, 1'b1}; // <j_volume>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd39: begin   // 6: <j> ^contents <j_contents>
                            cond_rule_num = 64'd9;
                            cond_num = 64'd6;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd4, 2'd3, 1'b1}; // <j>, appear at cond-4, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_CON, 1'b0};    // ^contents
                            val_cond = {64'd0, 2'd0, 1'b1}; // <j_contents>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd40: begin   // 7: <j> ^empty <j_empty>
                            cond_rule_num = 64'd9;
                            cond_num = 64'd7;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd4, 2'd3, 1'b1}; // <j>, appear at cond-4, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_EMP, 1'b0};    // ^empty
                            val_cond = {64'd0, 2'd0, 1'b1}; // <j_empty>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd41: begin   // 8: <i> ^volume <i_volume>
                            cond_rule_num = 64'd9;
                            cond_num = 64'd8;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd3, 2'd3, 1'b1}; // <i>, appear at cond-3, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_VOL, 1'b0};    // ^volume
                            val_cond = {64'd0, 2'd0, 1'b1}; // <i_volume>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd42: begin   // 9: <i> ^contents {<i_contents> <= <j_empty>}
                            cond_rule_num = 64'd9;
                            cond_num = 64'd9;
                            last_cond = 1'b1;

                            neg_cond = 1'b0;
                            ide_cond = {64'd3, 2'd3, 1'b1}; // <i>, appear at cond-3, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_CON, 1'b0};    // ^contents
                            val_cond = {64'd0, 2'd0, 1'b1}; // <i_contents>, appear for the 1st time
                            ext_cond_id = `EXTEND_COND_ID_LE;   // <=
                            ext_cond_wmu = {64'd7, 2'd3, 1'b1}; // <j_empty>, appear at cond-7, field-3
                        end
                    ////////////////////// P0(P18 in Soar): water-jug*apply*pour*will-not-empty-empty-jug
                        64'd43: begin   // 0: <s> ^name water-jug
                            cond_rule_num = 64'd0;
                            cond_num = 64'd0;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd0, 1'b1}; // <s>, appear for the 1st time
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0};   // ^name
                            val_cond = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,  // water-jug
                                        `WMU_CODE_CONST_ENU_JUG, 1'b0};
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd44: begin   // 1: <s> ^operator <op>
                            cond_rule_num = 64'd0;
                            cond_num = 64'd1;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd1, 1'b1}; // <s>, appear at cond-0, field-1
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OPR, 1'b0};    // ^operator
                            val_cond = {64'd0, 2'd0, 1'b1}; // <op>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd45: begin   // 2: <op> ^name pour
                            cond_rule_num = 64'd0;
                            cond_num = 64'd2;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd1, 2'd3, 1'b1}; // <op>, appear at cond-1, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0};   // ^name
                            val_cond = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,  // pour
                                        `WMU_CODE_CONST_ENU_POU, 1'b0};
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd46: begin   // 3: <op> ^empty-jug <i>
                            cond_rule_num = 64'd0;
                            cond_num = 64'd3;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd1, 2'd3, 1'b1}; // <op>, appear at cond-1, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_EMP_JUG, 1'b0};   // ^empty-jug
                            val_cond = {64'd0, 2'd0, 1'b1}; // <i>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd47: begin   // 4: <op> ^fill-jug <j>
                            cond_rule_num = 64'd0;
                            cond_num = 64'd4;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd1, 2'd3, 1'b1}; // <op>, appear at cond-1, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_FILL_JUG, 1'b0};   // ^fill-jug
                            val_cond = {64'd0, 2'd0, 1'b1}; // <j>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd48: begin   // 5: <j> ^volume <j_volume>
                            cond_rule_num = 64'd0;
                            cond_num = 64'd5;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd4, 2'd3, 1'b1}; // <j>, appear at cond-4, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_VOL, 1'b0};    // ^volume
                            val_cond = {64'd0, 2'd0, 1'b1}; // <j_volume>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd49: begin   // 6: <j> ^contents <j_contents>
                            cond_rule_num = 64'd0;
                            cond_num = 64'd6;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd4, 2'd3, 1'b1}; // <j>, appear at cond-4, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_CON, 1'b0};    // ^contents
                            val_cond = {64'd0, 2'd0, 1'b1}; // <j_contents>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd50: begin   // 7: <j> ^empty <j_empty>
                            cond_rule_num = 64'd0;
                            cond_num = 64'd7;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd4, 2'd3, 1'b1}; // <j>, appear at cond-4, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_EMP, 1'b0};    // ^empty
                            val_cond = {64'd0, 2'd0, 1'b1}; // <j_empty>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd51: begin   // 8: <i> ^volume <i_volume>
                            cond_rule_num = 64'd0;
                            cond_num = 64'd8;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd3, 2'd3, 1'b1}; // <i>, appear at cond-3, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_VOL, 1'b0};    // ^volume
                            val_cond = {64'd0, 2'd0, 1'b1}; // <i_volume>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd52: begin   // 9: <i> ^contents {<i_contents> > <j_empty>}
                            cond_rule_num = 64'd0;
                            cond_num = 64'd9;
                            last_cond = 1'b1;

                            neg_cond = 1'b0;
                            ide_cond = {64'd3, 2'd3, 1'b1}; // <i>, appear at cond-3, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_CON, 1'b0};    // ^contents
                            val_cond = {64'd0, 2'd0, 1'b1}; // <i_contents>, appear for the 1st time
                            ext_cond_id = `EXTEND_COND_ID_GT;   // >
                            ext_cond_wmu = {64'd7, 2'd3, 1'b1}; // <j_empty>, appear at cond-7, field-3
                        end
                    default: begin
                        cond_rule_num = {`LOG2_MAX_RULE_NUM{1'b0}};
                        cond_num = 64'd1;
                        last_cond = 1'b0;
                        neg_cond = 1'b0;
                        ide_cond = {(`WMU_WL+1){1'b1}};
                        att_cond = {(`WMU_WL+1){1'b1}};
                        val_cond = {(`WMU_WL+1){1'b1}};
                        ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};    // no extend condition
                        ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                    end
                endcase
            end else if (STATE_NAME == "blocks-world") begin
                case (cond_cnt)
                    ////////////////////// P1: P1*elaborate*block*clear
                        64'd0: begin    // 0: <s> ^name blocks-world
                            cond_rule_num = 64'd1;
                            cond_num = 64'd0;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd0, 1'b1}; // <s>, appear for the 1st time
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0};   // ^name
                            val_cond = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,  // blocks-world
                                        `WMU_CODE_CONST_ENU_BLK_WRD, 1'b0};
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd1: begin    // 1: <s> ^object <block>
                            cond_rule_num = 64'd1;
                            cond_num = 64'd1;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd1, 1'b1}; // <s>, appear at cond-0, field-1
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OBJ, 1'b0};    // ^object
                            val_cond = {64'd0, 2'd0, 1'b1}; // <block>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd2: begin    // 2: <block> ^type block
                            cond_rule_num = 64'd1;
                            cond_num = 64'd2;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd1, 2'd3, 1'b1}; // <block>, appear at cond-1, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_TYP, 1'b0};    // ^type
                            val_cond = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,  // block
                                        `WMU_CODE_CONST_ENU_BLK, 1'b0};
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd3: begin    // 3: - <block> ^clear <ontop>
                            cond_rule_num = 64'd1;
                            cond_num = 64'd3;
                            last_cond = 1'b1;

                            neg_cond = 1'b1;
                            ide_cond = {64'd1, 2'd3, 1'b1}; // <block>, appear at cond-1, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_CLR, 1'b0};   // ^clear
                            val_cond = {64'd0, 2'd0, 1'b1}; // <ontop>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                    ////////////////////// P2: P2*elaborate*table*clear
                        64'd4: begin    // 0: <s> ^name blocks-world
                            cond_rule_num = 64'd2;
                            cond_num = 64'd0;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd0, 1'b1}; // <s>, appear for the 1st time
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0};   // ^name
                            val_cond = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,  // blocks-world
                                        `WMU_CODE_CONST_ENU_BLK_WRD, 1'b0};
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd5: begin    // 1: <s> ^object <object>
                            cond_rule_num = 64'd2;
                            cond_num = 64'd1;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd1, 1'b1}; // <s>, appear at cond-0, field-1
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OBJ, 1'b0};    // ^object
                            val_cond = {64'd0, 2'd0, 1'b1}; // <object>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd6: begin    // 2: <object> ^type table
                            cond_rule_num = 64'd2;
                            cond_num = 64'd2;
                            last_cond = 1'b1;

                            neg_cond = 1'b0;
                            ide_cond = {64'd1, 2'd3, 1'b1}; // <object>, appear at cond-1, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_TYP, 1'b0};    // ^type
                            val_cond = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,  // table
                                        `WMU_CODE_CONST_ENU_TAB, 1'b0};
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                    ////////////////////// P3: P3*elaborate*object-on-table
                        64'd7: begin    // 0: <s> ^name blocks-world
                            cond_rule_num = 64'd3;
                            cond_num = 64'd0;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd0, 1'b1}; // <s>, appear for the 1st time
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0};   // ^name
                            val_cond = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,  // blocks-world
                                        `WMU_CODE_CONST_ENU_BLK_WRD, 1'b0};
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd8: begin    // 1: <s> ^object <table>
                            cond_rule_num = 64'd3;
                            cond_num = 64'd1;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd1, 1'b1}; // <s>, appear at cond-0, field-1
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OBJ, 1'b0};    // ^object
                            val_cond = {64'd0, 2'd0, 1'b1}; // <table>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd9: begin    // 2: <table> ^name table
                            cond_rule_num = 64'd3;
                            cond_num = 64'd2;
                            last_cond = 1'b1;

                            neg_cond = 1'b0;
                            ide_cond = {64'd1, 2'd3, 1'b1}; // <table>, appear at cond-1, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0};   // ^name
                            val_cond = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,  // table
                                        `WMU_CODE_CONST_ENU_TAB, 1'b0};
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                    ////////////////////// P4: P4*elaborate*object-on-inplace
                        64'd10: begin   // 0: <s> ^name blocks-world
                            cond_rule_num = 64'd4;
                            cond_num = 64'd0;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd0, 1'b1}; // <s>, appear for the 1st time
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0};   // ^name
                            val_cond = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,  // blocks-world
                                        `WMU_CODE_CONST_ENU_BLK_WRD, 1'b0};
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd11: begin   // 1: <s> ^desired <d>
                            cond_rule_num = 64'd4;
                            cond_num = 64'd1;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd1, 1'b1}; // <s>, appear at cond-0, field-1
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_DSR, 1'b0};    // ^desired
                            val_cond = {64'd0, 2'd0, 1'b1}; // <d>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd12: begin   // 2: <d> ^ontop <ontop-d>
                            cond_rule_num = 64'd4;
                            cond_num = 64'd2;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd1, 2'd3, 1'b1}; // <d>, appear at cond-1, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OT, 1'b0}; // ^ontop
                            val_cond = {64'd0, 2'd0, 1'b1}; // <ontop-d>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd13: begin   // 3: <s> ^inplace-object <blockB>
                            cond_rule_num = 64'd4;
                            cond_num = 64'd3;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd1, 1'b1}; // <s>, appear at cond-0, field-1
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_INP_OBJ, 1'b0};    // ^inplace-object
                            val_cond = {64'd0, 2'd0, 1'b1}; // <blockB>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd14: begin   // 4: <ontop-d> ^bottom-block <blockB>
                            cond_rule_num = 64'd4;
                            cond_num = 64'd4;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd2, 2'd3, 1'b1}; // <ontop-d>, appear at cond-2, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_BOT_BLK, 1'b0};    // ^bottom-block
                            val_cond = {64'd3, 2'd3, 1'b1}; // <blockB>, appear at cond-3, field-3
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd15: begin   // 5: <ontop-d> ^top-block <blockA>
                            cond_rule_num = 64'd4;
                            cond_num = 64'd5;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd2, 2'd3, 1'b1}; // <ontop-d>, appear at cond-2, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_TOP_BLK, 1'b0};    // ^top-block
                            val_cond = {64'd0, 2'd0, 1'b1}; // <blockA>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd16: begin   // 6: <s> ^ontop <ontop-s>
                            cond_rule_num = 64'd4;
                            cond_num = 64'd6;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd1, 1'b1}; // <s>, appear at cond-0, field-1
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OT, 1'b0}; // ^ontop
                            val_cond = {64'd0, 2'd0, 1'b1}; // <ontop-s>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd17: begin   // 7: <ontop-s> ^top-block <blockA>
                            cond_rule_num = 64'd4;
                            cond_num = 64'd7;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd4, 2'd3, 1'b1}; // <ontop-s>, appear at cond-4, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_TOP_BLK, 1'b0};    // ^top-block
                            val_cond = {64'd5, 2'd3, 1'b1}; // <blockA>, appear at cond-5, field-3
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd18: begin   // 8: <ontop-s> ^bottom-block <blockB>
                            cond_rule_num = 64'd4;
                            cond_num = 64'd8;
                            last_cond = 1'b1;

                            neg_cond = 1'b0;
                            ide_cond = {64'd4, 2'd3, 1'b1}; // <ontop-s>, appear at cond-4, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_BOT_BLK, 1'b0};    // ^bottom-block
                            val_cond = {64'd3, 2'd3, 1'b1}; // <blockB>, appear at cond-3, field-3
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                    ////////////////////// P5: P5*propose*move-block
                        64'd19: begin   // 0: <s> ^name blocks-world
                            cond_rule_num = 64'd5;
                            cond_num = 64'd0;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd0, 1'b1}; // <s>, appear for the 1st time
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0};   // ^name
                            val_cond = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,  // blocks-world
                                        `WMU_CODE_CONST_ENU_BLK_WRD, 1'b0};
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd20: begin   // 1: <s> ^clear <blockA>
                            cond_rule_num = 64'd5;
                            cond_num = 64'd1;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd1, 1'b1}; // <s>, appear at cond-0, field-1
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_CLR, 1'b0};    // ^clear
                            val_cond = {64'd0, 2'd0, 1'b1}; // <blockA>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd21: begin   // 2: <s> ^clear {<object> <> <blockA>}
                            cond_rule_num = 64'd5;
                            cond_num = 64'd2;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd1, 1'b1}; // <s>, appear at cond-0, field-1
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_CLR, 1'b0};    // ^clear
                            val_cond = {64'd0, 2'd0, 1'b1}; // <object>, appear for the 1st time
                            ext_cond_id = `EXTEND_COND_ID_NE;   // !=
                            ext_cond_wmu = {64'd1, 2'd3, 1'b1}; // <blockA>, appear at cond-1, field-3
                        end
                        64'd22: begin   // 3: <ontop> ^top-block <blockA>
                            cond_rule_num = 64'd5;
                            cond_num = 64'd3;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd0, 1'b1}; // <ontop>, appear for the 1st time
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_TOP_BLK, 1'b0};    // ^top-block
                            val_cond = {64'd1, 2'd3, 1'b1}; // <blockA>, appear at cond-1, field-3
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd23: begin   // 4: <blockA> ^type block
                            cond_rule_num = 64'd5;
                            cond_num = 64'd4;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd1, 2'd3, 1'b1}; // <blockA>, appear at cond-1, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_TYP, 1'b0};    // ^type
                            val_cond = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,  // block
                                        `WMU_CODE_CONST_ENU_BLK, 1'b0};
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd24: begin   // 5: <s> ^ontop <ontop>
                            cond_rule_num = 64'd5;
                            cond_num = 64'd5;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd1, 1'b1}; // <s>, appear at cond-0, field-1
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OT, 1'b0}; // ^ontop
                            val_cond = {64'd3, 2'd1, 1'b1}; // <ontop>, appear at cond-3, field-1
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd25: begin   // 6: <ontop> ^bottom-block {<object1> <> <object>}
                            cond_rule_num = 64'd5;
                            cond_num = 64'd6;
                            last_cond = 1'b1;

                            neg_cond = 1'b0;
                            ide_cond = {64'd3, 2'd1, 1'b1}; // <ontop>, appear at cond-3, field-1
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_BOT_BLK, 1'b0};    // ^bottom-block
                            val_cond = {64'd0, 2'd0, 1'b1}; // <object1>, appear for the 1st time
                            ext_cond_id = `EXTEND_COND_ID_NE;   // !=
                            ext_cond_wmu = {64'd2, 2'd3, 1'b1}; // <object>, appear at cond-2, field-3
                        end
                    ////////////////////// P6: blocks-world*propose*initialize-blocks-world
                        64'd26: begin   // 0: <s> ^superstate nil
                            cond_rule_num = 64'd6;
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
                        64'd27: begin   // 1: - <s> ^name <n>
                            cond_rule_num = 64'd6;
                            cond_num = 64'd1;
                            last_cond = 1'b1;

                            neg_cond = 1'b1;
                            ide_cond = {64'd0, 2'd1, 1'b1};  // <s>, appear at cond-0, field-1
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0};    // ^name
                            val_cond = {64'd0, 2'd0, 1'b1};  // <n>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};    // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                    ////////////////////// P7: blocks-world*apply*initialize
                        64'd28: begin   // 0: <s> ^operator <o>
                            cond_rule_num = 64'd7;
                            cond_num = 64'd0;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd0, 1'b1};  // <s>, appear for the 1st time
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OPR, 1'b0};    // ^operator
                            val_cond = {64'd0, 2'd0, 1'b1};  // <o>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};    // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd29: begin   // 1: <o> ^name initialize-blocks-world
                            cond_rule_num = 64'd7;
                            cond_num = 64'd1;
                            last_cond = 1'b1;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd3, 1'b1};  // <o>, appear at cond-0, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0};    // ^name
                            val_cond = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,   // initialize-blocks-world
                                        `WMU_CODE_CONST_ENU_INIT, 1'b0};
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};    // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                    ////////////////////// P8: blocks-world*elaborate*clear
                        64'd30: begin   // 0: <s> ^name blocks-world
                            cond_rule_num = 64'd8;
                            cond_num = 64'd0;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd0, 1'b1}; // <s>, appear for the 1st time
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0};   // ^name
                            val_cond = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,  // blocks-world
                                        `WMU_CODE_CONST_ENU_BLK_WRD, 1'b0};
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd31: begin   // 1: <s> ^ontop <ontop>
                            cond_rule_num = 64'd8;
                            cond_num = 64'd1;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd1, 1'b1}; // <s>, appear at cond-0, field-1
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OT, 1'b0}; // ^ontop
                            val_cond = {64'd0, 2'd0, 1'b1}; // <ontop>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd32: begin   // 2: <ontop> ^bottom-block <block>
                            cond_rule_num = 64'd8;
                            cond_num = 64'd2;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd1, 2'd3, 1'b1}; // <ontop>, appear at cond-1, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_BOT_BLK, 1'b0}; // ^bottom-block
                            val_cond = {64'd0, 2'd0, 1'b1}; // <block>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd33: begin   // 3: <block> ^type block
                            cond_rule_num = 64'd8;
                            cond_num = 64'd3;
                            last_cond = 1'b1;

                            neg_cond = 1'b0;
                            ide_cond = {64'd2, 2'd3, 1'b1}; // <block>, appear at cond-2, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_TYP, 1'b0};    // ^type
                            val_cond = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,  // block
                                        `WMU_CODE_CONST_ENU_BLK, 1'b0};
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};   // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                    ////////////////////// P10: P10*apply*move-block*internal
                        64'd34: begin   // 0: <s> ^operator <o>
                            cond_rule_num = 64'd0;
                            cond_num = 64'd0;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd0, 1'b1};  // <s>, appear for the 1st time
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OPR, 1'b0};    // ^operator
                            val_cond = {64'd0, 2'd0, 1'b1};  // <o>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};    // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd35: begin   // 1: <s> ^ontop <ontop>
                            cond_rule_num = 64'd0;
                            cond_num = 64'd1;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd1, 1'b1};  // <s>, appear at cond-0, field-1
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OT, 1'b0}; // ^ontop
                            val_cond = {64'd0, 2'd0, 1'b1};  // <ontop>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};    // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd36: begin   // 2: <o> ^moving-block <mblock>
                            cond_rule_num = 64'd0;
                            cond_num = 64'd2;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd3, 1'b1};  // <o>, appear at cond-0, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_MOV_BLK, 1'b0}; // ^moving-block
                            val_cond = {64'd0, 2'd0, 1'b1};  // <mblock>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};    // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd37: begin   // 3: <o> ^destination <tblock>
                            cond_rule_num = 64'd0;
                            cond_num = 64'd3;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd0, 2'd3, 1'b1};  // <o>, appear at cond-0, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_DST, 1'b0};    // ^destination
                            val_cond = {64'd0, 2'd0, 1'b1};  // <tblock>, appear for the 1st time
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};    // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd38: begin   // 4: <ontop> ^top-block <mblock>
                            cond_rule_num = 64'd0;
                            cond_num = 64'd4;
                            last_cond = 1'b0;

                            neg_cond = 1'b0;
                            ide_cond = {64'd1, 2'd3, 1'b1};  // <ontop>, appear at cond-1, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_TOP_BLK, 1'b0};    // ^top-block
                            val_cond = {64'd2, 2'd3, 1'b1};  // <mblock>, appear at cond-2, field-3
                            ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};    // no extend condition
                            ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                        end
                        64'd39: begin   // 5: <ontop> ^bottom-block {<object> <> <tblock>}
                            cond_rule_num = 64'd0;
                            cond_num = 64'd5;
                            last_cond = 1'b1;

                            neg_cond = 1'b0;
                            ide_cond = {64'd1, 2'd3, 1'b1};  // <ontop>, appear at cond-1, field-3
                            att_cond = {`WMU_FLAG_ATT, `WMU_CODE_ATT_BOT_BLK, 1'b0};    // ^bottom-block
                            val_cond = {64'd0, 2'd0, 1'b1};  // <object>, appear for the 1st time
                            ext_cond_id = `EXTEND_COND_ID_NE;   // !=
                            ext_cond_wmu = {64'd3, 2'd3, 1'b1}; // <tblock>, appear at cond-3, field-3
                        end
                    default: begin
                        cond_rule_num = {`LOG2_MAX_RULE_NUM{1'b0}};
                        cond_num = 64'd1;
                        last_cond = 1'b0;
                        neg_cond = 1'b0;
                        ide_cond = {(`WMU_WL+1){1'b1}};
                        att_cond = {(`WMU_WL+1){1'b1}};
                        val_cond = {(`WMU_WL+1){1'b1}};
                        ext_cond_id = {`EXTEND_COND_ID_WL{1'b0}};    // no extend condition
                        ext_cond_wmu = {(`WMU_WL+1){1'b0}};
                    end
                endcase
            end else if (STATE_NAME == "loop") begin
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
            if (STATE_NAME == "water-jug") begin
                case (act_cnt)
                    // P1(P3 in Soar): elaborations*elaborate*empty
                        64'd0: begin    // 0: + <j> ^empty (- <v> <c>)
                            act_rule_num = 64'd1;
                            act_num = 64'd0;
                            last_act = 1'b1;

                            action_add = 1'b1;   // +
                            ide_action = {64'd1, 2'd3, 1'b1};   // <j>, appear at cond-1, field-3
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_EMP, 1'b0};  // ^empty
                            val_action = {64'd2, 2'd3, 1'b1};   // <v>, appear at cond-2, field-3
                            math = `MATH_FLAG_MINUS;
                            oprd2_action = {64'd3, 2'd3, 1'b1};   // <c>, appear at cond-3, field-3
                        end
                    // P2(P10 in Soar): water-jug*propose*empty
                        64'd1: begin    // 0: + <s> ^operator <o>
                            act_rule_num = 64'd2;
                            act_num = 64'd0;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {64'd0, 2'd1, 1'b1}; // <s>, appear at cond-0, field-1
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OPR, 1'b0};   // ^operator
                            val_action = {`WMU_FLAG_OPR, 11'd0, 2'd0, 1'b1};   // <o>, 0th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd2: begin    // 1: + <o> ^name empty
                            act_rule_num = 64'd2;
                            act_num = 64'd1;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_OPR, 11'd0, 2'd0, 1'b1};   // <o>, 0th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0}; // ^name
                            val_action = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,    // empty
                                        `WMU_CODE_CONST_ENU_EMP, 1'b0};
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd3: begin    // 2: + <o> ^empty-jug <j>
                            act_rule_num = 64'd2;
                            act_num = 64'd2;
                            last_act = 1'b1;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_OPR, 11'd0, 2'd0, 1'b1};   // <o>, 0th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_EMP_JUG, 1'b0};  // ^empty-jug
                            val_action = {64'd1, 2'd3, 1'b1}; // <j>, appear at cond-1, field-3
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                    // P3(P11 in Soar): water-jug*apply*empty
                        64'd4: begin    // 0: + <j> ^contents 0
                            act_rule_num = 64'd3;
                            act_num = 64'd0;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {64'd2, 2'd3, 1'b1}; // <j>, appear at cond-2, field-3
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_CON, 1'b0};   // ^contents
                            val_action = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_INT, 11'd0, 1'b0};  // 0
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd5: begin    // 1: - <j> ^contents <contents>
                            act_rule_num = 64'd3;
                            act_num = 64'd1;
                            last_act = 1'b1;

                            action_add = 1'b0;   // -
                            ide_action = {64'd2, 2'd3, 1'b1}; // <j>, appear at cond-2, field-3
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_CON, 1'b0};   // ^contents
                            val_action = {64'd6, 2'd3, 1'b1}; // <contents>, appear at cond-6, field-3
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                    // P4(P12 in Soar): water-jug*propose*fill
                        64'd6: begin    // 0: + <s> ^operator <o>
                            act_rule_num = 64'd4;
                            act_num = 64'd0;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {64'd0, 2'd1, 1'b1}; // <s>, appear at cond-0, field-1
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OPR, 1'b0};   // ^operator
                            val_action = {`WMU_FLAG_OPR, 11'd0, 2'd0, 1'b1};   // <o>, 0th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd7: begin    // 1: + <o> ^name fill
                            act_rule_num = 64'd4;
                            act_num = 64'd1;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_OPR, 11'd0, 2'd0, 1'b1};   // <o>, 0th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0}; // ^name
                            val_action = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,    // fill
                                        `WMU_CODE_CONST_ENU_FILL, 1'b0};
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd8: begin    // 2: + <o> ^fill-jug <j>
                            act_rule_num = 64'd4;
                            act_num = 64'd2;
                            last_act = 1'b1;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_OPR, 11'd0, 2'd0, 1'b1};   // <o>, 0th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_FILL_JUG, 1'b0};  // ^fill-jug
                            val_action = {64'd1, 2'd3, 1'b1}; // <j>, appear at cond-1, field-3
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                    // P5(P13 in Soar): water-jug*apply*fill
                        64'd9: begin    // 0: + <j> ^contents <volume>
                            act_rule_num = 64'd5;
                            act_num = 64'd0;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {64'd2, 2'd3, 1'b1}; // <j>, appear at cond-2, field-3
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_CON, 1'b0};   // ^contents
                            val_action = {64'd5, 2'd3, 1'b1}; // <volume>, appear at cond-5, field-3
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd10: begin   // 1: - <j> ^contents <contents>
                            act_rule_num = 64'd5;
                            act_num = 64'd1;
                            last_act = 1'b1;

                            action_add = 1'b0;   // -
                            ide_action = {64'd2, 2'd3, 1'b1}; // <j>, appear at cond-2, field-3
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_CON, 1'b0};   // ^contents
                            val_action = {64'd6, 2'd3, 1'b1}; // <contents>, appear at cond-6, field-3
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                    // P6(P14 in Soar): propose*initialize-water-jug
                        64'd11: begin   // <s> ^operator <o>
                            act_rule_num = 64'd6;
                            act_num = 64'd0;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {64'd0, 2'd1, 1'b1}; // <s>, appear at cond-0, field-1
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OPR, 1'b0};   // ^operator
                            val_action = {`WMU_FLAG_OPR, 11'd0, 2'd0, 1'b1};   // <o>, 0th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd12: begin   // <o> ^name initialize-water-jug
                            act_rule_num = 64'd6;
                            act_num = 64'd1;
                            last_act = 1'b1;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_OPR, 11'd0, 2'd0, 1'b1};   // <o>, 0th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0}; // ^name
                            val_action = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,    // initialize-water-jug
                                          `WMU_CODE_CONST_ENU_INIT, 1'b0};
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                    // P7(P15 in Soar): apply*initialize-water-jug
                        64'd13: begin   // 0 : + <s> ^name water-jug
                            act_rule_num = 64'd7;
                            act_num = 64'd0;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {64'd0, 2'd1, 1'b1};    // <s>, appear at cond-0, field-1
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0};  // ^name
                            val_action = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU, // water-jug
                                                `WMU_CODE_CONST_ENU_JUG, 1'b0};
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd14: begin   // 1 : + <s> ^jug <j1>
                            act_rule_num = 64'd7;
                            act_num = 64'd1;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {64'd0, 2'd1, 1'b1};    // <s>, appear at cond-0, field-1
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_JUG, 1'b0};   // ^jug
                            val_action = {`WMU_FLAG_VAR, 11'd0, 2'd0, 1'b1}; // <j1>, 0th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd15: begin   // 2 : + <s> ^jug <j2>
                            act_rule_num = 64'd7;
                            act_num = 64'd2;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {64'd0, 2'd1, 1'b1};    // <s>, appear at cond-0, field-1
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_JUG, 1'b0};   // ^jug
                            val_action = {`WMU_FLAG_VAR, 11'd1, 2'd0, 1'b1}; // <j2>, 1st var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd16: begin   // 3 : + <s> ^desired <d>
                            act_rule_num = 64'd7;
                            act_num = 64'd3;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {64'd0, 2'd1, 1'b1};    // <s>, appear at cond-0, field-1
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_DSR, 1'b0};   // ^desired
                            val_action = {`WMU_FLAG_VAR, 11'd2, 2'd0, 1'b1}; // <d>, 2nd var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd17: begin   // 4 : + <d> ^jug <k>
                            act_rule_num = 64'd7;
                            act_num = 64'd4;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd2, 2'd0, 1'b1}; // <d>, 2nd var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_JUG, 1'b0};   // ^jug
                            val_action = {`WMU_FLAG_VAR, 11'd3, 2'd0, 1'b1}; // <k>, 3rd var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd18: begin   // 5 : + <j1> ^volume 5
                            act_rule_num = 64'd7;
                            act_num = 64'd5;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd0, 2'd0, 1'b1}; // <j1>, 0th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_VOL, 1'b0};   // ^volume
                            val_action = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_INT, 11'd5, 1'b0};   // 5
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd19: begin   // 6 : + <j1> ^contents 0
                            act_rule_num = 64'd7;
                            act_num = 64'd6;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd0, 2'd0, 1'b1}; // <j1>, 0th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_CON, 1'b0};   // ^contents
                            val_action = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_INT, 11'd0, 1'b0};   // 0
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd20: begin   // 7 : + <j2> ^volume 3
                            act_rule_num = 64'd7;
                            act_num = 64'd7;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd1, 2'd0, 1'b1}; // <j2>, 1st var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_VOL, 1'b0};   // ^volume
                            val_action = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_INT, 11'd3, 1'b0};   // 3
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd21: begin   // 8 : + <j2> ^contents 0
                            act_rule_num = 64'd7;
                            act_num = 64'd8;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd1, 2'd0, 1'b1}; // <j2>, 1st var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_CON, 1'b0};   // ^contents
                            val_action = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_INT, 11'd0, 1'b0};   // 0
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd22: begin   // 9 : + <k> ^volume 3
                            act_rule_num = 64'd7;
                            act_num = 64'd9;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd3, 2'd0, 1'b1}; // <k>, 3rd var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_VOL, 1'b0};   // ^volume
                            val_action = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_INT, 11'd3, 1'b0};   // 3
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd23: begin   // 10 : + <k> ^contents 1
                            act_rule_num = 64'd7;
                            act_num = 64'd10;
                            last_act = 1'b1;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd3, 2'd0, 1'b1}; // <k>, 3rd var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_CON, 1'b0};   // ^contents
                            val_action = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_INT, 11'd1, 1'b0};   // 1
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                    // P8(P16 in Soar): water-jug*propose*pour
                        64'd24: begin   // 0: + <s> ^operator <o>
                            act_rule_num = 64'd8;
                            act_num = 64'd0;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {64'd0, 2'd1, 1'b1}; // <s>, appear at cond-0, field-1
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OPR, 1'b0};  // ^operator
                            val_action = {`WMU_FLAG_OPR, 11'd0, 2'd0, 1'b1};    // <o>, 0th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd25: begin   // 1: + <o> ^name pour
                            act_rule_num = 64'd8;
                            act_num = 64'd1;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_OPR, 11'd0, 2'd0, 1'b1};   // <o>, 0th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0}; // ^name
                            val_action = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,    // pour
                                        `WMU_CODE_CONST_ENU_POU, 1'b0};
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd26: begin   // 2: + <o> ^empty-jug <i>
                            act_rule_num = 64'd8;
                            act_num = 64'd2;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_OPR, 11'd0, 2'd0, 1'b1};   // <o>, 0th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_EMP_JUG, 1'b0};  // ^empty-jug
                            val_action = {64'd1, 2'd3, 1'b1}; // <i>, appear at cond-1, field-3
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd27: begin   // 3: + <o> ^fill-jug <j>
                            act_rule_num = 64'd8;
                            act_num = 64'd3;
                            last_act = 1'b1;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_OPR, 11'd0, 2'd0, 1'b1};   // <o>, 0th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_FILL_JUG, 1'b0};  // ^fill-jug
                            val_action = {64'd2, 2'd3, 1'b1}; // <j>, appear at cond-2, field-3
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                    // P9(P17 in Soar): water-jug*apply*pour*will-empty-empty-jug
                        64'd28: begin   // 0: + <i> ^contents 0
                            act_rule_num = 64'd9;
                            act_num = 64'd0;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {64'd3, 2'd3, 1'b1}; // <i>, appear at cond-3, field-3
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_CON, 1'b0};   // ^contents
                            val_action = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_INT, 11'd0, 1'b0};  // 0
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd29: begin   // 1: - <i> ^contents <i_contents>
                            act_rule_num = 64'd9;
                            act_num = 64'd1;
                            last_act = 1'b0;

                            action_add = 1'b0;   // -
                            ide_action = {64'd3, 2'd3, 1'b1}; // <i>, appear at cond-3, field-3
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_CON, 1'b0};   // ^contents
                            val_action = {64'd9, 2'd3, 1'b1}; // <contents>, appear at cond-9, field-3
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd30: begin   // 2: + <j> ^contents (+ <j_contents> <i_contents>)
                            act_rule_num = 64'd9;
                            act_num = 64'd2;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {64'd4, 2'd3, 1'b1}; // <j>, appear at cond-4, field-3
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_CON, 1'b0};   // ^contents
                            val_action = {64'd6, 2'd3, 1'b1}; // <j_contents>, appear at cond-6, field-3
                            math = `MATH_FLAG_PLUS;
                            oprd2_action = {64'd9, 2'd3, 1'b1}; // <i_contents>, appear at cond-9, field-3
                        end
                        64'd31: begin   // 3: - <j> ^contents <j_contents>
                            act_rule_num = 64'd9;
                            act_num = 64'd3;
                            last_act = 1'b1;

                            action_add = 1'b0;   // -
                            ide_action = {64'd4, 2'd3, 1'b1}; // <j>, appear at cond-4, field-3
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_CON, 1'b0};   // ^contents
                            val_action = {64'd6, 2'd3, 1'b1}; // <j_contents>, appear at cond-6, field-3
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                    // P0(P18 in Soar): water-jug*apply*pour*will-not-empty-empty-jug
                        64'd32: begin   // 0: + <i> ^contents (- <i_contents> <j_empty>)
                            act_rule_num = 64'd0;
                            act_num = 64'd0;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {64'd3, 2'd3, 1'b1}; // <i>, appear at cond-3, field-3
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_CON, 1'b0};   // ^contents
                            val_action = {64'd9, 2'd3, 1'b1}; // <i_contents>, appear at cond-9, field-3
                            math = `MATH_FLAG_MINUS;
                            oprd2_action = {64'd7, 2'd3, 1'b1}; // <j_empty>, appear at cond-7, field-3
                        end
                        64'd33: begin   // 1: - <i> ^contents <i_contents>
                            act_rule_num = 64'd0;
                            act_num = 64'd1;
                            last_act = 1'b0;

                            action_add = 1'b0;   // -
                            ide_action = {64'd3, 2'd3, 1'b1}; // <i>, appear at cond-3, field-3
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_CON, 1'b0};   // ^contents
                            val_action = {64'd9, 2'd3, 1'b1}; // <i_contents>, appear at cond-9, field-3
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd34: begin   // 2: + <j> ^contents <j_volume>
                            act_rule_num = 64'd0;
                            act_num = 64'd2;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {64'd4, 2'd3, 1'b1}; // <j>, appear at cond-4, field-3
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_CON, 1'b0};   // ^contents
                            val_action = {64'd5, 2'd3, 1'b1}; // <j_volume>, appear at cond-5, field-3
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd35: begin   // 3: - <j> ^contents <j_contents>
                            act_rule_num = 64'd0;
                            act_num = 64'd3;
                            last_act = 1'b1;

                            action_add = 1'b0;   // -
                            ide_action = {64'd4, 2'd3, 1'b1}; // <j>, appear at cond-4, field-3
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_CON, 1'b0};   // ^contents
                            val_action = {64'd6, 2'd3, 1'b1}; // <j_contents>, appear at cond-6, field-3
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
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
                elab_appl = (act_rule_num == 64'd3 |
                             act_rule_num == 64'd5 |
                             act_rule_num == 64'd7 |
                             act_rule_num == 64'd9 |
                             act_rule_num == 64'd0);
            end else if (STATE_NAME == "blocks-world") begin
                case (act_cnt)
                    // P1: P1*elaborate*block*clear
                        64'd0: begin    // 0: + <s> ^clear <block>
                            act_rule_num = 64'd1;
                            act_num = 64'd0;
                            last_act = 1'b1;

                            action_add = 1'b1;   // +
                            ide_action = {64'd0, 2'd1, 1'b1};   // <s>, appear at cond-0, field-1
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_CLR, 1'b0};  // ^clear
                            val_action = {64'd1, 2'd3, 1'b1};   // <block>, appear at cond-1, field-3
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                    // P2: P2*elaborate*table*clear
                        64'd1: begin    // 0: + <s> ^clear <object>
                            act_rule_num = 64'd2;
                            act_num = 64'd0;
                            last_act = 1'b1;

                            action_add = 1'b1;   // +
                            ide_action = {64'd0, 2'd1, 1'b1};   // <s>, appear at cond-0, field-1
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_CLR, 1'b0};  // ^clear
                            val_action = {64'd1, 2'd3, 1'b1};   // <object>, appear at cond-1, field-3
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                    // P3: P3*elaborate*object-on-table
                        64'd2: begin    // 0: + <s> ^inplace-object <table>
                            act_rule_num = 64'd3;
                            act_num = 64'd0;
                            last_act = 1'b1;

                            action_add = 1'b1;   // +
                            ide_action = {64'd0, 2'd1, 1'b1};   // <s>, appear at cond-0, field-1
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_INP_OBJ, 1'b0};  // ^inplace-object
                            val_action = {64'd1, 2'd3, 1'b1};   // <table>, appear at cond-1, field-3
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                    // P4: P4*elaborate*object-on-inplace
                        64'd3: begin    // 0: + <s> ^inplace-object <blockA>
                            act_rule_num = 64'd4;
                            act_num = 64'd0;
                            last_act = 1'b1;

                            action_add = 1'b1;   // +
                            ide_action = {64'd0, 2'd1, 1'b1};   // <s>, appear at cond-0, field-1
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_INP_OBJ, 1'b0};  // ^inplace-object
                            val_action = {64'd5, 2'd3, 1'b1};   // <blockA>, appear at cond-5, field-3
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                    // P5: P5*propose*move-block
                        64'd4: begin    // 0: + <s> ^operator <o>
                            act_rule_num = 64'd5;
                            act_num = 64'd0;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {64'd0, 2'd1, 1'b1};   // <s>, appear at cond-0, field-1
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OPR, 1'b0};  // ^operator
                            val_action = {`WMU_FLAG_OPR, 11'd0, 2'd0, 1'b1};    // <o>, 0th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd5: begin    // 1: + <o> ^name move-block
                            act_rule_num = 64'd5;
                            act_num = 64'd1;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_OPR, 11'd0, 2'd0, 1'b1};   // <o>, 0th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0}; // ^name
                            val_action = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,    // move-block
                                          `WMU_CODE_CONST_ENU_MOV_BLK, 1'b0};
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd6: begin    // 2: + <o> ^moving-block <blockA>
                            act_rule_num = 64'd5;
                            act_num = 64'd2;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_OPR, 11'd0, 2'd0, 1'b1};   // <o>, 0th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_MOV_BLK, 1'b0};  // ^moving-block
                            val_action = {64'd1, 2'd3, 1'b1};    // <blockA>, appear at cond-1, field-3
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd7: begin    // 3: + <o> ^destination <object>
                            act_rule_num = 64'd5;
                            act_num = 64'd3;
                            last_act = 1'b1;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_OPR, 11'd0, 2'd0, 1'b1};   // <o>, 0th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_DST, 1'b0};  // ^destination
                            val_action = {64'd2, 2'd3, 1'b1};    // <object>, appear at cond-2, field-3
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                    // P6: blocks-world*propose*initialize-blocks-world
                        64'd8: begin    // 0: + <s> ^operator <o>
                            act_rule_num = 64'd6;
                            act_num = 64'd0;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {64'd0, 2'd1, 1'b1};   // <s>, appear at cond-0, field-1
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OPR, 1'b0};  // ^operator
                            val_action = {`WMU_FLAG_OPR, 11'd0, 2'd0, 1'b1};    // <o>, 0th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd9: begin    // 1: + <o> ^name initialize-blocks-world
                            act_rule_num = 64'd6;
                            act_num = 64'd1;
                            last_act = 1'b1;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_OPR, 11'd0, 2'd0, 1'b1};   // <o>, 0th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0}; // ^name
                            val_action = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,    // initialize-blocks-world
                                          `WMU_CODE_CONST_ENU_INIT, 1'b0};
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                    // P7: blocks-world*apply*initialize
                        64'd10: begin   // 0: + <s> ^name blocks-world
                            act_rule_num = 64'd7;
                            act_num = 64'd0;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {64'd0, 2'd1, 1'b1};   // <s>, appear at cond-0, field-1
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0}; // ^name
                            val_action = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,    // blocks-world
                                          `WMU_CODE_CONST_ENU_BLK_WRD, 1'b0};
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd11: begin   // 1: + <s> ^ontop <ontop1>
                            act_rule_num = 64'd7;
                            act_num = 64'd1;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {64'd0, 2'd1, 1'b1};   // <s>, appear at cond-0, field-1
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OT, 1'b0};   // ^ontop
                            val_action = {`WMU_FLAG_VAR, 11'd0, 2'd0, 1'b1};    // <ontop1>, 0th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd12: begin   // 2: + <s> ^ontop <ontop2>
                            act_rule_num = 64'd7;
                            act_num = 64'd2;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {64'd0, 2'd1, 1'b1};   // <s>, appear at cond-0, field-1
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OT, 1'b0};   // ^ontop
                            val_action = {`WMU_FLAG_VAR, 11'd1, 2'd0, 1'b1};    // <ontop2>, 1st var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd13: begin   // 3: + <s> ^ontop <ontop3>
                            act_rule_num = 64'd7;
                            act_num = 64'd3;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {64'd0, 2'd1, 1'b1};   // <s>, appear at cond-0, field-1
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OT, 1'b0};   // ^ontop
                            val_action = {`WMU_FLAG_VAR, 11'd2, 2'd0, 1'b1};    // <ontop3>, 2nd var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd14: begin   // 4: + <s> ^ontop <ontop4>
                            act_rule_num = 64'd7;
                            act_num = 64'd4;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {64'd0, 2'd1, 1'b1};   // <s>, appear at cond-0, field-1
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OT, 1'b0};   // ^ontop
                            val_action = {`WMU_FLAG_VAR, 11'd3, 2'd0, 1'b1};    // <ontop4>, 3rd var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd15: begin   // 5: + <s> ^ontop <ontop5>
                            act_rule_num = 64'd7;
                            act_num = 64'd5;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {64'd0, 2'd1, 1'b1};   // <s>, appear at cond-0, field-1
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OT, 1'b0};   // ^ontop
                            val_action = {`WMU_FLAG_VAR, 11'd4, 2'd0, 1'b1};    // <ontop5>, 4th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd16: begin   // 6: + <s> ^object <blockA>
                            act_rule_num = 64'd7;
                            act_num = 64'd6;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {64'd0, 2'd1, 1'b1};   // <s>, appear at cond-0, field-1
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OBJ, 1'b0};   // ^object
                            val_action = {`WMU_FLAG_VAR, 11'd5, 2'd0, 1'b1};    // <blockA>, 5th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd17: begin   // 7: + <s> ^object <blockB>
                            act_rule_num = 64'd7;
                            act_num = 64'd7;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {64'd0, 2'd1, 1'b1};   // <s>, appear at cond-0, field-1
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OBJ, 1'b0};   // ^object
                            val_action = {`WMU_FLAG_VAR, 11'd6, 2'd0, 1'b1};    // <blockB>, 6th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd18: begin   // 8: + <s> ^object <blockC>
                            act_rule_num = 64'd7;
                            act_num = 64'd8;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {64'd0, 2'd1, 1'b1};   // <s>, appear at cond-0, field-1
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OBJ, 1'b0};   // ^object
                            val_action = {`WMU_FLAG_VAR, 11'd7, 2'd0, 1'b1};    // <blockC>, 7th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd19: begin   // 9: + <s> ^object <blockD>
                            act_rule_num = 64'd7;
                            act_num = 64'd9;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {64'd0, 2'd1, 1'b1};   // <s>, appear at cond-0, field-1
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OBJ, 1'b0};   // ^object
                            val_action = {`WMU_FLAG_VAR, 11'd8, 2'd0, 1'b1};    // <blockD>, 8th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd20: begin   // 10: + <s> ^object <blockE>
                            act_rule_num = 64'd7;
                            act_num = 64'd10;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {64'd0, 2'd1, 1'b1};   // <s>, appear at cond-0, field-1
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OBJ, 1'b0};   // ^object
                            val_action = {`WMU_FLAG_VAR, 11'd9, 2'd0, 1'b1};    // <blockE>, 9th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd21: begin   // 11: + <s> ^object <table>
                            act_rule_num = 64'd7;
                            act_num = 64'd11;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {64'd0, 2'd1, 1'b1};   // <s>, appear at cond-0, field-1
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OBJ, 1'b0};   // ^object
                            val_action = {`WMU_FLAG_VAR, 11'd10, 2'd0, 1'b1};    // <table>, 10th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd22: begin   // 12: + <s> ^desired <d>
                            act_rule_num = 64'd7;
                            act_num = 64'd12;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {64'd0, 2'd1, 1'b1};   // <s>, appear at cond-0, field-1
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_DSR, 1'b0};   // ^desired
                            val_action = {`WMU_FLAG_VAR, 11'd11, 2'd0, 1'b1};   // <d>, 11th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd23: begin   // 13: + <ontop1> ^top-block <blockC>
                            act_rule_num = 64'd7;
                            act_num = 64'd13;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd0, 2'd0, 1'b1};    // <ontop1>, 0th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_TOP_BLK, 1'b0};  // ^top-block
                            val_action = {`WMU_FLAG_VAR, 11'd7, 2'd0, 1'b1};    // <blockC>, 7th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd24: begin   // 14: + <ontop1> ^bottom-block <blockA>
                            act_rule_num = 64'd7;
                            act_num = 64'd14;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd0, 2'd0, 1'b1};    // <ontop1>, 0th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_BOT_BLK, 1'b0};  // ^bottom-block
                            val_action = {`WMU_FLAG_VAR, 11'd5, 2'd0, 1'b1};    // <blockA>, 5th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd25: begin   // 15: + <ontop2> ^top-block <blockA>
                            act_rule_num = 64'd7;
                            act_num = 64'd15;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd1, 2'd0, 1'b1};    // <ontop2>, 1st var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_TOP_BLK, 1'b0};  // ^top-block
                            val_action = {`WMU_FLAG_VAR, 11'd5, 2'd0, 1'b1};    // <blockA>, 5th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd26: begin   // 16: + <ontop2> ^bottom-block <table>
                            act_rule_num = 64'd7;
                            act_num = 64'd16;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd1, 2'd0, 1'b1};    // <ontop2>, 1st var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_BOT_BLK, 1'b0};  // ^bottom-block
                            val_action = {`WMU_FLAG_VAR, 11'd10, 2'd0, 1'b1};   // <table>, 10th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd27: begin   // 17: + <ontop3> ^top-block <blockB>
                            act_rule_num = 64'd7;
                            act_num = 64'd17;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd2, 2'd0, 1'b1};    // <ontop3>, 2nd var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_TOP_BLK, 1'b0};  // ^top-block
                            val_action = {`WMU_FLAG_VAR, 11'd6, 2'd0, 1'b1};    // <blockB>, 6th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd28: begin   // 18: + <ontop3> ^bottom-block <blockE>
                            act_rule_num = 64'd7;
                            act_num = 64'd18;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd2, 2'd0, 1'b1};    // <ontop3>, 2nd var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_BOT_BLK, 1'b0};  // ^bottom-block
                            val_action = {`WMU_FLAG_VAR, 11'd9, 2'd0, 1'b1};    // <blockE>, 9th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd29: begin   // 19: + <ontop4> ^top-block <blockD>
                            act_rule_num = 64'd7;
                            act_num = 64'd19;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd3, 2'd0, 1'b1};    // <ontop4>, 3rd var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_TOP_BLK, 1'b0};  // ^top-block
                            val_action = {`WMU_FLAG_VAR, 11'd8, 2'd0, 1'b1};    // <blockD>, 8th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd30: begin   // 20: + <ontop4> ^bottom-block <table>
                            act_rule_num = 64'd7;
                            act_num = 64'd20;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd3, 2'd0, 1'b1};    // <ontop4>, 3rd var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_BOT_BLK, 1'b0};  // ^bottom-block
                            val_action = {`WMU_FLAG_VAR, 11'd10, 2'd0, 1'b1};   // <table>, 10th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd31: begin   // 21: + <ontop5> ^top-block <blockE>
                            act_rule_num = 64'd7;
                            act_num = 64'd21;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd4, 2'd0, 1'b1};    // <ontop5>, 4th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_TOP_BLK, 1'b0};  // ^top-block
                            val_action = {`WMU_FLAG_VAR, 11'd9, 2'd0, 1'b1};    // <blockE>, 9th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd32: begin   // 22: + <ontop5> ^bottom-block <blockD>
                            act_rule_num = 64'd7;
                            act_num = 64'd22;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd4, 2'd0, 1'b1};    // <ontop5>, 4th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_BOT_BLK, 1'b0};  // ^bottom-block
                            val_action = {`WMU_FLAG_VAR, 11'd8, 2'd0, 1'b1};    // <blockD>, 8th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd33: begin   // 23: + <blockA> ^name A
                            act_rule_num = 64'd7;
                            act_num = 64'd23;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd5, 2'd0, 1'b1};    // <blockA>, 5th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0}; // ^name
                            val_action = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_INT, 11'd0, 1'b0};  // A
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd34: begin   // 24: + <blockA> ^type block
                            act_rule_num = 64'd7;
                            act_num = 64'd24;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd5, 2'd0, 1'b1};    // <blockA>, 5th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_TYP, 1'b0};  // ^type
                            val_action = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,    // block
                                          `WMU_CODE_CONST_ENU_BLK, 1'b0};
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd35: begin   // 25: + <blockB> ^name B
                            act_rule_num = 64'd7;
                            act_num = 64'd25;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd6, 2'd0, 1'b1};    // <blockB>, 6th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0}; // ^name
                            val_action = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_INT, 11'd1, 1'b0};  // B
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd36: begin   // 26: + <blockB> ^type block
                            act_rule_num = 64'd7;
                            act_num = 64'd26;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd6, 2'd0, 1'b1};    // <blockB>, 6th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_TYP, 1'b0};  // ^type
                            val_action = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,    // block
                                          `WMU_CODE_CONST_ENU_BLK, 1'b0};
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd37: begin   // 27: + <blockC> ^name C
                            act_rule_num = 64'd7;
                            act_num = 64'd27;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd7, 2'd0, 1'b1};    // <blockC>, 7th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0}; // ^name
                            val_action = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_INT, 11'd2, 1'b0};  // C
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd38: begin   // 28: + <blockC> ^type block
                            act_rule_num = 64'd7;
                            act_num = 64'd28;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd7, 2'd0, 1'b1};    // <blockC>, 7th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_TYP, 1'b0};  // ^type
                            val_action = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,    // block
                                          `WMU_CODE_CONST_ENU_BLK, 1'b0};
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd39: begin   // 29: + <blockD> ^name D
                            act_rule_num = 64'd7;
                            act_num = 64'd29;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd8, 2'd0, 1'b1};    // <blockD>, 8th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0}; // ^name
                            val_action = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_INT, 11'd3, 1'b0};  // D
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd40: begin   // 30: + <blockD> ^type block
                            act_rule_num = 64'd7;
                            act_num = 64'd30;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd8, 2'd0, 1'b1};    // <blockD>, 8th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_TYP, 1'b0};  // ^type
                            val_action = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,    // block
                                          `WMU_CODE_CONST_ENU_BLK, 1'b0};
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd41: begin   // 31: + <blockE> ^name E
                            act_rule_num = 64'd7;
                            act_num = 64'd31;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd9, 2'd0, 1'b1};    // <blockE>, 9th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0}; // ^name
                            val_action = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_INT, 11'd4, 1'b0};  // E
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd42: begin   // 32: + <blockE> ^type block
                            act_rule_num = 64'd7;
                            act_num = 64'd32;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd9, 2'd0, 1'b1};    // <blockE>, 9th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_TYP, 1'b0};  // ^type
                            val_action = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,    // block
                                          `WMU_CODE_CONST_ENU_BLK, 1'b0};
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd43: begin   // 33: + <table> ^name table
                            act_rule_num = 64'd7;
                            act_num = 64'd33;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd10, 2'd0, 1'b1};    // <table>, 10th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_NAME, 1'b0}; // ^name
                            val_action = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,    // table
                                          `WMU_CODE_CONST_ENU_TAB, 1'b0};
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd44: begin   // 34: + <table> ^type table
                            act_rule_num = 64'd7;
                            act_num = 64'd34;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd10, 2'd0, 1'b1};    // <table>, 10th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_TYP, 1'b0};  // ^type
                            val_action = {`WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU,    // table
                                          `WMU_CODE_CONST_ENU_TAB, 1'b0};
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd45: begin   // 35: + <d> ^ontop <dontop1>
                            act_rule_num = 64'd7;
                            act_num = 64'd35;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd11, 2'd0, 1'b1};   // <d>, 11th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OT, 1'b0};   // ^ontop
                            val_action = {`WMU_FLAG_VAR, 11'd12, 2'd0, 1'b1};   // <dontop1>, 12th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd46: begin   // 36: + <d> ^ontop <dontop2>
                            act_rule_num = 64'd7;
                            act_num = 64'd36;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd11, 2'd0, 1'b1};   // <d>, 11th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OT, 1'b0};   // ^ontop
                            val_action = {`WMU_FLAG_VAR, 11'd13, 2'd0, 1'b1};   // <dontop2>, 13th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd47: begin   // 37: + <d> ^ontop <dontop3>
                            act_rule_num = 64'd7;
                            act_num = 64'd37;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd11, 2'd0, 1'b1};   // <d>, 11th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OT, 1'b0};   // ^ontop
                            val_action = {`WMU_FLAG_VAR, 11'd14, 2'd0, 1'b1};   // <dontop3>, 14th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd48: begin   // 38: + <d> ^ontop <dontop4>
                            act_rule_num = 64'd7;
                            act_num = 64'd38;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd11, 2'd0, 1'b1};   // <d>, 11th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OT, 1'b0};   // ^ontop
                            val_action = {`WMU_FLAG_VAR, 11'd15, 2'd0, 1'b1};   // <dontop4>, 15th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd49: begin   // 39: + <d> ^ontop <dontop5>
                            act_rule_num = 64'd7;
                            act_num = 64'd39;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd11, 2'd0, 1'b1};   // <d>, 11th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OT, 1'b0};   // ^ontop
                            val_action = {`WMU_FLAG_VAR, 11'd16, 2'd0, 1'b1};   // <dontop5>, 16th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd50: begin   // 40: + <dontop1> ^top-block <blockA>
                            act_rule_num = 64'd7;
                            act_num = 64'd40;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd12, 2'd0, 1'b1};   // <dontop1>, 12th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_TOP_BLK, 1'b0};  // ^top-block
                            val_action = {`WMU_FLAG_VAR, 11'd5, 2'd0, 1'b1};    // <blockA>, 5th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd51: begin   // 41: + <dontop1> ^bottom-block <blockB>
                            act_rule_num = 64'd7;
                            act_num = 64'd41;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd12, 2'd0, 1'b1};   // <dontop1>, 12th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_BOT_BLK, 1'b0};  // ^bottom-block
                            val_action = {`WMU_FLAG_VAR, 11'd6, 2'd0, 1'b1};    // <blockB>, 6th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd52: begin   // 42: + <dontop2> ^top-block <blockB>
                            act_rule_num = 64'd7;
                            act_num = 64'd42;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd13, 2'd0, 1'b1};   // <dontop2>, 13th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_TOP_BLK, 1'b0};  // ^top-block
                            val_action = {`WMU_FLAG_VAR, 11'd6, 2'd0, 1'b1};    // <blockB>, 6th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd53: begin   // 43: + <dontop2> ^bottom-block <blockC>
                            act_rule_num = 64'd7;
                            act_num = 64'd43;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd13, 2'd0, 1'b1};   // <dontop2>, 13th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_BOT_BLK, 1'b0};  // ^bottom-block
                            val_action = {`WMU_FLAG_VAR, 11'd7, 2'd0, 1'b1};    // <blockC>, 7th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd54: begin   // 44: + <dontop3> ^top-block <blockC>
                            act_rule_num = 64'd7;
                            act_num = 64'd44;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd14, 2'd0, 1'b1};   // <dontop3>, 14th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_TOP_BLK, 1'b0};  // ^top-block
                            val_action = {`WMU_FLAG_VAR, 11'd7, 2'd0, 1'b1};    // <blockC>, 7th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd55: begin   // 45: + <dontop3> ^bottom-block <blockD>
                            act_rule_num = 64'd7;
                            act_num = 64'd45;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd14, 2'd0, 1'b1};   // <dontop3>, 14th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_BOT_BLK, 1'b0};  // ^bottom-block
                            val_action = {`WMU_FLAG_VAR, 11'd8, 2'd0, 1'b1};    // <blockD>, 8th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd56: begin   // 46: + <dontop4> ^top-block <blockD>
                            act_rule_num = 64'd7;
                            act_num = 64'd46;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd15, 2'd0, 1'b1};   // <dontop4>, 15th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_TOP_BLK, 1'b0};  // ^top-block
                            val_action = {`WMU_FLAG_VAR, 11'd8, 2'd0, 1'b1};    // <blockD>, 8th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd57: begin   // 47: + <dontop4> ^bottom-block <blockE>
                            act_rule_num = 64'd7;
                            act_num = 64'd47;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd15, 2'd0, 1'b1};   // <dontop4>, 15th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_BOT_BLK, 1'b0};  // ^bottom-block
                            val_action = {`WMU_FLAG_VAR, 11'd9, 2'd0, 1'b1};    // <blockE>, 9th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd58: begin   // 48: + <dontop5> ^top-block <blockE>
                            act_rule_num = 64'd7;
                            act_num = 64'd48;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd16, 2'd0, 1'b1};   // <dontop5>, 16th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_TOP_BLK, 1'b0};  // ^top-block
                            val_action = {`WMU_FLAG_VAR, 11'd9, 2'd0, 1'b1};    // <blockE>, 9th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd59: begin   // 49: + <dontop5> ^bottom-block <table>
                            act_rule_num = 64'd7;
                            act_num = 64'd49;
                            last_act = 1'b1;

                            action_add = 1'b1;   // +
                            ide_action = {`WMU_FLAG_VAR, 11'd16, 2'd0, 1'b1};   // <dontop5>, 16th var only appear at action
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_BOT_BLK, 1'b0};  // ^bottom-block
                            val_action = {`WMU_FLAG_VAR, 11'd10, 2'd0, 1'b1};   // <table>, 10th var only appear at action
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                    // P8: blocks-world*elaborate*clear
                        64'd60: begin   // 0: + <block> ^clear <ontop>
                            act_rule_num = 64'd8;
                            act_num = 64'd0;
                            last_act = 1'b1;

                            action_add = 1'b1;   // +
                            ide_action = {64'd2, 2'd3, 1'b1};   // <block>, appear at cond-2, field-3
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_CLR, 1'b0};  // ^clear
                            val_action = {64'd1, 2'd3, 1'b1};   // <ontop>, appear at cond-1, field-3
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                    // P10: P10*apply*move-block*internal
                        64'd61: begin   // 0: + <ontop> ^bottom-block <tblock>
                            act_rule_num = 64'd0;
                            act_num = 64'd0;
                            last_act = 1'b0;

                            action_add = 1'b1;   // +
                            ide_action = {64'd1, 2'd3, 1'b1};   // <ontop>, appear at cond-1, field-3
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_BOT_BLK, 1'b0};  // ^bottom-block
                            val_action = {64'd3, 2'd3, 1'b1};   // <tblock>, appear at cond-3, field-3
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
                        end
                        64'd62: begin   // 1: - <ontop> ^bottom-block <object>
                            act_rule_num = 64'd0;
                            act_num = 64'd1;
                            last_act = 1'b1;

                            action_add = 1'b0;   // -
                            ide_action = {64'd1, 2'd3, 1'b1};   // <ontop>, appear at cond-1, field-3
                            att_action = {`WMU_FLAG_ATT, `WMU_CODE_ATT_BOT_BLK, 1'b0};  // ^bottom-block
                            val_action = {64'd5, 2'd3, 1'b1};   // <object>, appear at cond-5, field-3
                            math = `MATH_FLAG_NOP;
                            oprd2_action = {(`WMU_WL+1){1'b0}};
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
                elab_appl = (act_rule_num == 64'd7 |
                             act_rule_num == 64'd0);
            end else if (STATE_NAME == "loop") begin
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
        end

    // display simulation time
        reg [63:0] clk_cnt;
        always @(posedge clk) begin
            if (~rstn) begin
                clk_cnt <= 64'd0;
            end else begin
                clk_cnt <= clk_cnt + 1'b1;
            end
            if (clk_cnt % 10000 == 64'd0) begin
                $display("Current Clock Period Number: %d", clk_cnt);
            end
        end
    // record wme
        reg [2:0] last_phase;
        reg [31:0] cycle_cnt;   // the number of cycle Soar has operated
        integer file_wme;
        initial begin
            file_wme = $fopen("../result/wme.txt","w");
            #(CLK_PERIOD*TOTAL_CLK_PERIOD_NUM) $fclose(file_wme);
        end
        always @(negedge rstn) begin
            $fdisplay(file_wme, "STATE_NAME: %s\n", STATE_NAME);
        end
        // integer file_rand;
        // initial begin
        //     file_rand = $fopen("../result/random.txt","w");
        //     #(CLK_PERIOD*RUN_CLK_PERIOD_NUM) $fclose(file_rand);
        // end
        // always @(posedge clk) begin
        //     $fdisplay(file_rand, "%b", u_State_Monitor.random);
        // end
        `ifdef IO
            always @(posedge clk) begin
                if (~rstn) begin
                    cycle_cnt <= 32'd1;
                    last_phase <= INIT;
                end else begin
                    last_phase <= core_o_phase;
                end
                if (last_phase == INIT & core_o_phase != INIT) begin
                    $display("Soar running...");
                end
                if (last_phase == ELA1 & core_o_phase != ELA1) begin: write_wme_ela1
                    reg [`WME_ADDR_WIDTH : 0] i;
                    $fdisplay(file_wme, "WME After Elaboration1%d:", cycle_cnt);
                    for (i = 0; i[`WME_ADDR_WIDTH] == 1'b0; i = i + 1) begin
                        $fdisplay(file_wme, "\t%d: %h %h %h", i, u_Soar_Core.u_Chip_Top.u_Working_Memory.Memory[i][3*`WMU_WL-1 : 2*`WMU_WL],
                                                                 u_Soar_Core.u_Chip_Top.u_Working_Memory.Memory[i][2*`WMU_WL-1 : `WMU_WL],
                                                                 u_Soar_Core.u_Chip_Top.u_Working_Memory.Memory[i][`WMU_WL-1 : 0]);
                    end
                    $fdisplay(file_wme, "");
                end else if (last_phase == DECI & core_o_phase != DECI) begin: write_wme_deci
                    reg [`WME_ADDR_WIDTH : 0] i;
                    $fdisplay(file_wme, "WME After Decision%d:", cycle_cnt);
                    for (i = 0; i[`WME_ADDR_WIDTH] == 1'b0; i = i + 1) begin
                        $fdisplay(file_wme, "\t%d: %h %h %h", i, u_Soar_Core.u_Chip_Top.u_Working_Memory.Memory[i][3*`WMU_WL-1 : 2*`WMU_WL],
                                                                 u_Soar_Core.u_Chip_Top.u_Working_Memory.Memory[i][2*`WMU_WL-1 : `WMU_WL],
                                                                 u_Soar_Core.u_Chip_Top.u_Working_Memory.Memory[i][`WMU_WL-1 : 0]);
                    end
                    $fdisplay(file_wme, "");
                end else if (last_phase == ELA2 & core_o_phase != ELA2) begin: write_wme_ela2
                    reg [`WME_ADDR_WIDTH : 0] i;
                    $fdisplay(file_wme, "WME After Elaboration2%d:", cycle_cnt);
                    for (i = 0; i[`WME_ADDR_WIDTH] == 1'b0; i = i + 1) begin
                        $fdisplay(file_wme, "\t%d: %h %h %h", i, u_Soar_Core.u_Chip_Top.u_Working_Memory.Memory[i][3*`WMU_WL-1 : 2*`WMU_WL],
                                                                 u_Soar_Core.u_Chip_Top.u_Working_Memory.Memory[i][2*`WMU_WL-1 : `WMU_WL],
                                                                 u_Soar_Core.u_Chip_Top.u_Working_Memory.Memory[i][`WMU_WL-1 : 0]);
                    end
                    $fdisplay(file_wme, "");
                end else if (last_phase == APPL & core_o_phase != APPL) begin: write_wme_appl
                    reg [`WME_ADDR_WIDTH : 0] i;
                    $fdisplay(file_wme, "WME After Application%d:", cycle_cnt);
                    for (i = 0; i[`WME_ADDR_WIDTH] == 1'b0; i = i + 1) begin
                        $fdisplay(file_wme, "\t%d: %h %h %h", i, u_Soar_Core.u_Chip_Top.u_Working_Memory.Memory[i][3*`WMU_WL-1 : 2*`WMU_WL],
                                                                 u_Soar_Core.u_Chip_Top.u_Working_Memory.Memory[i][2*`WMU_WL-1 : `WMU_WL],
                                                                 u_Soar_Core.u_Chip_Top.u_Working_Memory.Memory[i][`WMU_WL-1 : 0]);
                    end
                    $fdisplay(file_wme, "");
                end else if (last_phase == OUTPUT & core_o_phase != OUTPUT) begin: write_wme_out
                    reg [`WME_ADDR_WIDTH : 0] i;
                    cycle_cnt <= cycle_cnt + 1;
                    $fdisplay(file_wme, "WME After Output%d:", cycle_cnt);
                    for (i = 0; i[`WME_ADDR_WIDTH] == 1'b0; i = i + 1) begin
                        $fdisplay(file_wme, "\t%d: %h %h %h", i, u_Soar_Core.u_Chip_Top.u_Working_Memory.Memory[i][3*`WMU_WL-1 : 2*`WMU_WL],
                                                                 u_Soar_Core.u_Chip_Top.u_Working_Memory.Memory[i][2*`WMU_WL-1 : `WMU_WL],
                                                                 u_Soar_Core.u_Chip_Top.u_Working_Memory.Memory[i][`WMU_WL-1 : 0]);
                    end
                    $fdisplay(file_wme, "");
                end
                // if (last_phase == OUTPUT & core_o_phase != OUTPUT) begin: write_wme
                //     reg [`WME_ADDR_WIDTH : 0] i;
                //     cycle_cnt <= cycle_cnt + 1;
                //     $fdisplay(file_wme, "WME After Output%d:", cycle_cnt);
                //     for (i = 0; i[`WME_ADDR_WIDTH] == 1'b0; i = i + 1) begin
                //         $fdisplay(file_wme, "\t%d: %h %h %h", i, u_Soar_Core.u_Chip_Top.u_Working_Memory.Memory[i][3*`WMU_WL-1 : 2*`WMU_WL],
                //                                                  u_Soar_Core.u_Chip_Top.u_Working_Memory.Memory[i][2*`WMU_WL-1 : `WMU_WL],
                //                                                  u_Soar_Core.u_Chip_Top.u_Working_Memory.Memory[i][`WMU_WL-1 : 0]);
                //     end
                //     $fdisplay(file_wme, "");
                // end
            end
        `else
            always @(posedge clk) begin
                if (~rstn) begin
                    cycle_cnt <= 32'd1;
                    last_phase <= INIT;
                end else begin
                    last_phase <= core_o_phase;
                end
                if (last_phase == INIT & core_o_phase != INIT) begin
                    $display("Soar running...");
                end
                if (last_phase == ELA1 & core_o_phase != ELA1) begin: write_wme_ela1
                    reg [`WME_ADDR_WIDTH : 0] i;
                    $fdisplay(file_wme, "WME After Elaboration1%d:", cycle_cnt);
                    for (i = 0; i[`WME_ADDR_WIDTH] == 1'b0; i = i + 1) begin
                        $fdisplay(file_wme, "\t%d: %h %h %h", i, u_Soar_Core.u_Working_Memory.Memory[i][3*`WMU_WL-1 : 2*`WMU_WL],
                                                                 u_Soar_Core.u_Working_Memory.Memory[i][2*`WMU_WL-1 : `WMU_WL],
                                                                 u_Soar_Core.u_Working_Memory.Memory[i][`WMU_WL-1 : 0]);
                    end
                    $fdisplay(file_wme, "");
                end else if (last_phase == DECI & core_o_phase != DECI) begin: write_wme_deci
                    reg [`WME_ADDR_WIDTH : 0] i;
                    $fdisplay(file_wme, "WME After Decision%d:", cycle_cnt);
                    for (i = 0; i[`WME_ADDR_WIDTH] == 1'b0; i = i + 1) begin
                        $fdisplay(file_wme, "\t%d: %h %h %h", i, u_Soar_Core.u_Working_Memory.Memory[i][3*`WMU_WL-1 : 2*`WMU_WL],
                                                                 u_Soar_Core.u_Working_Memory.Memory[i][2*`WMU_WL-1 : `WMU_WL],
                                                                 u_Soar_Core.u_Working_Memory.Memory[i][`WMU_WL-1 : 0]);
                    end
                    $fdisplay(file_wme, "");
                end else if (last_phase == ELA2 & core_o_phase != ELA2) begin: write_wme_ela2
                    reg [`WME_ADDR_WIDTH : 0] i;
                    $fdisplay(file_wme, "WME After Elaboration2%d:", cycle_cnt);
                    for (i = 0; i[`WME_ADDR_WIDTH] == 1'b0; i = i + 1) begin
                        $fdisplay(file_wme, "\t%d: %h %h %h", i, u_Soar_Core.u_Working_Memory.Memory[i][3*`WMU_WL-1 : 2*`WMU_WL],
                                                                 u_Soar_Core.u_Working_Memory.Memory[i][2*`WMU_WL-1 : `WMU_WL],
                                                                 u_Soar_Core.u_Working_Memory.Memory[i][`WMU_WL-1 : 0]);
                    end
                    $fdisplay(file_wme, "");
                end else if (last_phase == APPL & core_o_phase != APPL) begin: write_wme_appl
                    reg [`WME_ADDR_WIDTH : 0] i;
                    $fdisplay(file_wme, "WME After Application%d:", cycle_cnt);
                    for (i = 0; i[`WME_ADDR_WIDTH] == 1'b0; i = i + 1) begin
                        $fdisplay(file_wme, "\t%d: %h %h %h", i, u_Soar_Core.u_Working_Memory.Memory[i][3*`WMU_WL-1 : 2*`WMU_WL],
                                                                 u_Soar_Core.u_Working_Memory.Memory[i][2*`WMU_WL-1 : `WMU_WL],
                                                                 u_Soar_Core.u_Working_Memory.Memory[i][`WMU_WL-1 : 0]);
                    end
                    $fdisplay(file_wme, "");
                end else if (last_phase == OUTPUT & core_o_phase != OUTPUT) begin: write_wme_out
                    reg [`WME_ADDR_WIDTH : 0] i;
                    cycle_cnt <= cycle_cnt + 1;
                    $fdisplay(file_wme, "WME After Output%d:", cycle_cnt);
                    for (i = 0; i[`WME_ADDR_WIDTH] == 1'b0; i = i + 1) begin
                        $fdisplay(file_wme, "\t%d: %h %h %h", i, u_Soar_Core.u_Working_Memory.Memory[i][3*`WMU_WL-1 : 2*`WMU_WL],
                                                                 u_Soar_Core.u_Working_Memory.Memory[i][2*`WMU_WL-1 : `WMU_WL],
                                                                 u_Soar_Core.u_Working_Memory.Memory[i][`WMU_WL-1 : 0]);
                    end
                    $fdisplay(file_wme, "");
                end
                // if (last_phase == OUTPUT & core_o_phase != OUTPUT) begin: write_wme
                //     reg [`WME_ADDR_WIDTH : 0] i;
                //     cycle_cnt <= cycle_cnt + 1;
                //     $fdisplay(file_wme, "WME After Output%d:", cycle_cnt);
                //     for (i = 0; i[`WME_ADDR_WIDTH] == 1'b0; i = i + 1) begin
                //         $fdisplay(file_wme, "\t%d: %h %h %h", i, u_Soar_Core.u_Working_Memory.Memory[i][3*`WMU_WL-1 : 2*`WMU_WL],
                //                                                  u_Soar_Core.u_Working_Memory.Memory[i][2*`WMU_WL-1 : `WMU_WL],
                //                                                  u_Soar_Core.u_Working_Memory.Memory[i][`WMU_WL-1 : 0]);
                //     end
                //     $fdisplay(file_wme, "");
                // end
            end
        `endif

    // connect ports
        `ifdef PG
            assign {top_vdd, top_vddio, top_vss, top_vssio} = {`ALL1(PG_NUM), `ALL1(PG_NUM), `ZERO(PG_NUM), `ZERO(PG_NUM)};
        `endif
        // Soar_Core
            `ifdef POST_LAYOUT_SIM
                assign core_i_rule_init           = cond_init | act_init;
                assign core_i_prc_next_wme        = prc_o_next_wme;
                assign core_i_prc_wme_chng        = prc_o_wme_chng;
                assign core_i_prc_del_add_X_ram_d = (core_i_mode == MODE_SC)     ? prc_o_del_add :
                                                    (core_i_mode == MODE_RD_BUF) ? buf_i_data[3*`WMU_WL] : 1'b0;
                assign core_i_prc_wme_X_ram_d     = (core_i_mode == MODE_SC)     ? prc_o_wme :
                                                    (core_i_mode == MODE_RD_BUF) ? buf_i_data[3*`WMU_WL-1:0] :
                                                    (core_i_mode == MODE_RD_WME) ? wm_i_wme : 1'b0;
                assign core_i_sel_done_X_ram_w    = (core_i_mode == MODE_SC)     ? mnt_o_sel_done :
                                                    (core_i_mode == MODE_RD_BUF) ? buf_i_wrn :
                                                    (core_i_mode == MODE_RD_WME) ? wm_i_wrn : 1'b1;
                assign core_i_sel_opr_num_X_ram_a = (core_i_mode == MODE_SC)     ? mnt_o_sel_opr_num :
                                                    (core_i_mode == MODE_RD_BUF) ? {`ZERO(`OPR_NUM_WL-BUF_ADDR_WIDTH), buf_i_addr} :
                                                    (core_i_mode == MODE_RD_WME) ? {`ZERO(`OPR_NUM_WL-`WME_ADDR_WIDTH), wm_i_addr} :
                                                    `ZERO(`OPR_NUM_WL);
                assign core_i_wme_chng            = 1'b0;
                assign core_i_del_add             = 1'b0;
                assign core_i_wme                 = {(3*`WMU_WL){1'b0}};
                assign core_i_input_done          = 1'b1;
                assign core_i_next_wme            = 1'b0;
            `else
                `ifdef POST_SYN_SIM
                    assign core_i_rule_init           = cond_init | act_init;
                    assign core_i_prc_next_wme        = prc_o_next_wme;
                    assign core_i_prc_wme_chng        = prc_o_wme_chng;
                    assign core_i_prc_del_add_X_ram_d = (core_i_mode == MODE_SC)     ? prc_o_del_add :
                                                        (core_i_mode == MODE_RD_BUF) ? buf_i_data[3*`WMU_WL] : 1'b0;
                    assign core_i_prc_wme_X_ram_d     = (core_i_mode == MODE_SC)     ? prc_o_wme :
                                                        (core_i_mode == MODE_RD_BUF) ? buf_i_data[3*`WMU_WL-1:0] :
                                                        (core_i_mode == MODE_RD_WME) ? wm_i_wme : 1'b0;
                    assign core_i_sel_done_X_ram_w    = (core_i_mode == MODE_SC)     ? mnt_o_sel_done :
                                                        (core_i_mode == MODE_RD_BUF) ? buf_i_wrn :
                                                        (core_i_mode == MODE_RD_WME) ? wm_i_wrn : 1'b1;
                    assign core_i_sel_opr_num_X_ram_a = (core_i_mode == MODE_SC)     ? mnt_o_sel_opr_num :
                                                        (core_i_mode == MODE_RD_BUF) ? {`ZERO(`OPR_NUM_WL-BUF_ADDR_WIDTH), buf_i_addr} :
                                                        (core_i_mode == MODE_RD_WME) ? {`ZERO(`OPR_NUM_WL-`WME_ADDR_WIDTH), wm_i_addr} :
                                                        `ZERO(`OPR_NUM_WL);
                    assign core_i_wme_chng            = 1'b0;
                    assign core_i_del_add             = 1'b0;
                    assign core_i_wme                 = {(3*`WMU_WL){1'b0}};
                    assign core_i_input_done          = 1'b1;
                    assign core_i_next_wme            = 1'b0;
                `else
                    assign #(CLK_PERIOD/5) core_i_rule_init           = cond_init | act_init;
                    assign #(CLK_PERIOD/5) core_i_prc_next_wme        = prc_o_next_wme;
                    assign #(CLK_PERIOD/5) core_i_prc_wme_chng        = prc_o_wme_chng;
                    assign #(CLK_PERIOD/5) core_i_prc_del_add_X_ram_d = (core_i_mode == MODE_SC)     ? prc_o_del_add :
                                                                        (core_i_mode == MODE_RD_BUF) ? buf_i_data[3*`WMU_WL] : 1'b0;
                    assign #(CLK_PERIOD/5) core_i_prc_wme_X_ram_d     = (core_i_mode == MODE_SC)     ? prc_o_wme :
                                                                        (core_i_mode == MODE_RD_BUF) ? buf_i_data[3*`WMU_WL-1:0] :
                                                                        (core_i_mode == MODE_RD_WME) ? wm_i_wme : 1'b0;
                    assign #(CLK_PERIOD/5) core_i_sel_done_X_ram_w    = (core_i_mode == MODE_SC)     ? mnt_o_sel_done :
                                                                        (core_i_mode == MODE_RD_BUF) ? buf_i_wrn :
                                                                        (core_i_mode == MODE_RD_WME) ? wm_i_wrn : 1'b1;
                    assign #(CLK_PERIOD/5) core_i_sel_opr_num_X_ram_a = (core_i_mode == MODE_SC)     ? mnt_o_sel_opr_num :
                                                                        (core_i_mode == MODE_RD_BUF) ? {`ZERO(`OPR_NUM_WL-BUF_ADDR_WIDTH), buf_i_addr} :
                                                                        (core_i_mode == MODE_RD_WME) ? {`ZERO(`OPR_NUM_WL-`WME_ADDR_WIDTH), wm_i_addr} :
                                                                        `ZERO(`OPR_NUM_WL);
                    assign #(CLK_PERIOD/5) core_i_wme_chng            = 1'b0;
                    assign #(CLK_PERIOD/5) core_i_del_add             = 1'b0;
                    assign #(CLK_PERIOD/5) core_i_wme                 = {(3*`WMU_WL){1'b0}};
                    assign #(CLK_PERIOD/5) core_i_input_done          = 1'b1;
                    assign #(CLK_PERIOD/5) core_i_next_wme            = 1'b0;
                `endif
            `endif
        // Procedural_Mem
            `ifdef POST_LAYOUT_SIM
                assign prc_i_phase         = core_o_phase;
                assign prc_i_cond_init_spi = cond_init;
                assign prc_i_cond_spi      = condition[SPC_DATA_WIDTH-1-cond_bit_ptr];
                assign prc_i_act_init_spi  = act_init;
                assign prc_i_action_spi    = action[SPA_DATA_WIDTH-1-act_bit_ptr];
                assign prc_i_act           = core_o_prc_act;
                assign prc_i_del_add       = core_o_prc_del_add_X_ram_q;
                assign prc_i_wme           = core_o_prc_wme_X_ram_q;
                assign prc_i_new_round     = core_o_prc_new_round;
                assign prc_i_new_cycle     = core_o_new_cycle;
                assign prc_i_ack           = core_o_prc_ack;
                assign prc_i_mode          = MODE_PM;
            `else
                `ifdef POST_SYN_SIM
                    assign prc_i_phase         = core_o_phase;
                    assign prc_i_cond_init_spi = cond_init;
                    assign prc_i_cond_spi      = condition[SPC_DATA_WIDTH-1-cond_bit_ptr];
                    assign prc_i_act_init_spi  = act_init;
                    assign prc_i_action_spi    = action[SPA_DATA_WIDTH-1-act_bit_ptr];
                    assign prc_i_act           = core_o_prc_act;
                    assign prc_i_del_add       = core_o_prc_del_add_X_ram_q;
                    assign prc_i_wme           = core_o_prc_wme_X_ram_q;
                    assign prc_i_new_round     = core_o_prc_new_round;
                    assign prc_i_new_cycle     = core_o_new_cycle;
                    assign prc_i_ack           = core_o_prc_ack;
                    assign prc_i_mode          = MODE_PM;
                `else
                    assign #(CLK_PERIOD/5) prc_i_phase         = core_o_phase;
                    assign #(CLK_PERIOD/5) prc_i_cond_init_spi = cond_init;
                    assign #(CLK_PERIOD/5) prc_i_cond_spi      = condition[SPC_DATA_WIDTH-1-cond_bit_ptr];
                    assign #(CLK_PERIOD/5) prc_i_act_init_spi  = act_init;
                    assign #(CLK_PERIOD/5) prc_i_action_spi    = action[SPA_DATA_WIDTH-1-act_bit_ptr];
                    assign #(CLK_PERIOD/5) prc_i_act           = core_o_prc_act;
                    assign #(CLK_PERIOD/5) prc_i_del_add       = core_o_prc_del_add_X_ram_q;
                    assign #(CLK_PERIOD/5) prc_i_wme           = core_o_prc_wme_X_ram_q;
                    assign #(CLK_PERIOD/5) prc_i_new_round     = core_o_prc_new_round;
                    assign #(CLK_PERIOD/5) prc_i_new_cycle     = core_o_new_cycle;
                    assign #(CLK_PERIOD/5) prc_i_ack           = core_o_prc_ack;
                    assign #(CLK_PERIOD/5) prc_i_mode          = MODE_PM;
                `endif
            `endif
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
        .state_name    ( STATE_NAME ),
        .i_clk         ( clk ),
        .i_rstn        ( rstn ),
        .i_max_wm_addr ( core_o_max_wm_addr[`WME_ADDR_WIDTH - 1 : 0] ),
        .i_wm_wme      ( mnt_i_wm_wme[3*`WMU_WL - 1 : 0] ),
        .o_wm_addr     ( mnt_o_wm_addr[`WME_ADDR_WIDTH-1 : 0] ),
        .o_sel_done    ( mnt_o_sel_done ),
        .o_sel_opr_num ( mnt_o_sel_opr_num[`OPR_NUM_WL-1:0] )
    );


    `ifdef MULTI_PM // multiple Procedural_Mem
        parameter PM_NUM = 5, LOG2_PM_NUM = 3;
        wire [PM_NUM-1 : 0]           prc_o_next_wme_N;
        wire [PM_NUM-1 : 0]           prc_i_ack_N;
        wire [PM_NUM-1 : 0]           prc_o_wme_chng_N;
        wire [PM_NUM-1 : 0]           prc_o_del_add_N;
        wire [PM_NUM*3*`WMU_WL-1 : 0] prc_o_wme_N;
        wire [PM_NUM*3*`WMU_WL-1 : 0] prc_i_mux_pin_N;
        PM_Interface #(.PM_NUM(PM_NUM), .LOG2_PM_NUM(LOG2_PM_NUM)) u_PM_Interface(
            .i_clk           ( clk ),
            .i_rstn          ( rstn ),
            .i_pm_next_wme_N ( prc_o_next_wme_N[PM_NUM-1 : 0] ),
            .i_pm_wme_chng_N ( prc_o_wme_chng_N[PM_NUM-1 : 0] ),
            .i_pm_del_add_N  ( prc_o_del_add_N[PM_NUM-1 : 0] ),
            .i_pm_wme_N      ( prc_o_wme_N[PM_NUM*3*`WMU_WL-1 : 0] ),
            .o_pm_ack_N      ( prc_i_ack_N[PM_NUM-1 : 0] ),
            .i_sc_ack        ( core_o_prc_ack ),
            .o_pm_next_wme   ( prc_o_next_wme ),
            .o_pm_wme_chng   ( prc_o_wme_chng ),
            .o_pm_del_add    ( prc_o_del_add ),
            .o_pm_wme        ( prc_o_wme[3*`WMU_WL-1 : 0] )
        );

        parameter RULE_NUM = 2, LOG2_RULE_NUM = 1;
        `ifdef IO
            Chip_Top_IO #(.BUF_ADDR_WIDTH  (BUF_ADDR_WIDTH), .PG_NUM(PG_NUM), // act as Procedural_Mem
                          .RULE_NUM        (RULE_NUM),  .LOG2_RULE_NUM  (LOG2_RULE_NUM),
                          .COND_NUM        (COND_NUM),  .LOG2_COND_NUM  (LOG2_COND_NUM),
                          .TOKEN_NUM       (TOKEN_NUM), .LOG2_TOKEN_NUM (LOG2_TOKEN_NUM),
                          .ACT_NUM         (ACT_NUM),   .LOG2_ACT_NUM   (LOG2_ACT_NUM),
                          .AMEM_ADDR_WIDTH (AMEM_ADDR_WIDTH)) u_Procedural_Mem[PM_NUM-1:0](
                .core_i_rule_init_pad           (),
                .core_o_phase_pad               (),
                .core_i_prc_next_wme_pad        (),
                .core_o_prc_act_X_pad           ( prc_o_wme_chng_N[PM_NUM-1 : 0] ),
                .core_o_prc_del_add_X_ram_q_pad ( prc_o_del_add_N[PM_NUM-1 : 0] ),
                .core_o_prc_wme_X_ram_q_pad     ( prc_o_wme_N[PM_NUM*3*`WMU_WL-1 : 0] ),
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
                .core_i_wme_X_pad               ( prc_i_mux_pin_N[PM_NUM*3*`WMU_WL-1 : 0] ),
                .core_i_input_done_pad          (),
                .core_o_next_wme_X_pad          ( prc_o_next_wme_N[PM_NUM-1 : 0] ),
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
                       .AMEM_ADDR_WIDTH (AMEM_ADDR_WIDTH)) u_Procedural_Mem[PM_NUM-1:0](
                .core_i_rule_init           (),
                .core_o_phase               (),
                .core_i_prc_next_wme        (),
                .core_o_prc_act_X           ( prc_o_wme_chng_N[PM_NUM-1 : 0] ),
                .core_o_prc_del_add_X_ram_q ( prc_o_del_add_N[PM_NUM-1 : 0] ),
                .core_o_prc_wme_X_ram_q     ( prc_o_wme_N[PM_NUM*3*`WMU_WL-1 : 0] ),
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
                .core_i_wme_X               ( prc_i_mux_pin_N[PM_NUM*3*`WMU_WL-1 : 0] ),
                .core_i_input_done          (),
                .core_o_next_wme_X          ( prc_o_next_wme_N[PM_NUM-1 : 0] ),
                .core_i_next_wme            (),
                .core_o_wme                 (),
                .core_o_max_wm_addr         (),
                .i_clk  ( clk ),
                .i_rstn ( rstn ),
                .i_mode ( prc_i_mode[1:0] ),
                .o_clk  ()
            );
        `endif
        localparam PRC_I_MIN_RULE_NUM_TAIL = 0;
        localparam PRC_I_MIN_RULE_NUM_HEAD = PRC_I_MIN_RULE_NUM_TAIL + `LOG2_MAX_RULE_NUM - 1;
        localparam PRC_I_PHASE_TAIL        = PRC_I_MIN_RULE_NUM_HEAD + 1;
        localparam PRC_I_PHASE_HEAD        = PRC_I_PHASE_TAIL + 3 - 1;
        localparam PRC_I_COND_INIT_SPI_IDX = PRC_I_PHASE_HEAD + 1;
        localparam PRC_I_COND_SPI_IDX      = PRC_I_COND_INIT_SPI_IDX + 1;
        localparam PRC_I_ACT_INIT_SPI_IDX  = PRC_I_COND_SPI_IDX + 1;
        localparam PRC_I_ACTION_SPI_IDX    = PRC_I_ACT_INIT_SPI_IDX + 1;
        localparam PRC_I_ACT_SPI_IDX       = PRC_I_ACTION_SPI_IDX + 1;
        localparam PRC_I_NEW_ROUND_IDX     = PRC_I_ACT_SPI_IDX + 1;
        localparam PRC_I_NEW_CYCLE_IDX     = PRC_I_NEW_ROUND_IDX + 1;
        localparam PRC_I_ACK_SPI_IDX       = PRC_I_NEW_CYCLE_IDX + 1;
        wire [3*`WMU_WL-1 : 0] prc_i_mux_pin [PM_NUM-1 : 0];
        genvar g3;
        generate
            for (g3 = 0; g3 < PM_NUM; g3 = g3 + 1) begin
                assign prc_i_mux_pin_N[(g3+1)*3*`WMU_WL-1 : g3*3*`WMU_WL] = prc_i_mux_pin[g3];

                assign prc_i_mux_pin[g3][PRC_I_MIN_RULE_NUM_HEAD:PRC_I_MIN_RULE_NUM_TAIL] = 2*g3;
                assign prc_i_mux_pin[g3][PRC_I_PHASE_HEAD:PRC_I_PHASE_TAIL] = prc_i_phase;
                assign prc_i_mux_pin[g3][PRC_I_COND_INIT_SPI_IDX] = prc_i_cond_init_spi;
                assign prc_i_mux_pin[g3][PRC_I_COND_SPI_IDX]      = prc_i_cond_spi;
                assign prc_i_mux_pin[g3][PRC_I_ACT_INIT_SPI_IDX]  = prc_i_act_init_spi;
                assign prc_i_mux_pin[g3][PRC_I_ACTION_SPI_IDX]    = prc_i_action_spi;
                assign prc_i_mux_pin[g3][PRC_I_ACT_SPI_IDX]       = prc_i_act;
                assign prc_i_mux_pin[g3][PRC_I_NEW_ROUND_IDX]     = prc_i_new_round;
                assign prc_i_mux_pin[g3][PRC_I_NEW_CYCLE_IDX]     = prc_i_new_cycle;
                assign prc_i_mux_pin[g3][PRC_I_ACK_SPI_IDX]       = prc_i_ack_N[g3];
                assign prc_i_mux_pin[g3][3*`WMU_WL-1:PRC_I_ACK_SPI_IDX+1] = `ZERO(3*`WMU_WL-1-PRC_I_ACK_SPI_IDX);
            end
        endgenerate
    `else // one Procedural_Mem
        localparam RULE_NUM = 16, LOG2_RULE_NUM = 4;
        Chip_Top #( .BUF_ADDR_WIDTH  (BUF_ADDR_WIDTH),
                    .RULE_NUM        (RULE_NUM),     .LOG2_RULE_NUM  (LOG2_RULE_NUM),
                    .COND_NUM        (COND_NUM),     .LOG2_COND_NUM  (LOG2_COND_NUM),
                    .TOKEN_NUM       (TOKEN_NUM),    .LOG2_TOKEN_NUM (LOG2_TOKEN_NUM),
                    .ACT_NUM         (ACT_NUM),      .LOG2_ACT_NUM   (LOG2_ACT_NUM),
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
        assign prc_i_mux_pin[3*`WMU_WL-1:PRC_I_PHASE_HEAD+1] = `ZERO(3*`WMU_WL-1-PRC_I_PHASE_HEAD);
        assign prc_i_mux_pin[PRC_I_PHASE_HEAD:PRC_I_PHASE_TAIL] = prc_i_phase;
        assign prc_i_mux_pin[PRC_I_COND_INIT_SPI_IDX] = prc_i_cond_init_spi;
        assign prc_i_mux_pin[PRC_I_COND_SPI_IDX]      = prc_i_cond_spi;
        assign prc_i_mux_pin[PRC_I_ACT_INIT_SPI_IDX]  = prc_i_act_init_spi;
        assign prc_i_mux_pin[PRC_I_ACTION_SPI_IDX]    = prc_i_action_spi;
        assign prc_i_mux_pin[PRC_I_ACT_SPI_IDX]       = prc_i_act;
        assign prc_i_mux_pin[PRC_I_NEW_ROUND_IDX]     = prc_i_new_round;
        assign prc_i_mux_pin[PRC_I_NEW_CYCLE_IDX]     = prc_i_new_cycle;
        assign prc_i_mux_pin[PRC_I_ACK_SPI_IDX]       = prc_i_ack;
    `endif

    `ifdef DUMP_FSDB
        initial begin
            $fsdbDumpfile("test_Chip_Top.fsdb");
            $fsdbDumpvars(0, "+mda");   // mda = multiple dimension array
        end
    `endif

    // back annotate
    // initial $sdf_annotate("../../DC/Soar_Core/result/mapped/Soar_Core.sdf", u_Soar_Core, , , "MAXIMUM"); // the last parameter can be : MAXIMUM | TYPICAL | MINIMUM | TOOL_CONTROL
    `ifdef POST_LAYOUT_SIM
        `ifdef IO
            initial $sdf_annotate("../../../Back_End/Chip_Top_IO/result/final/Chip_Top_IO.max.sdf", u_Soar_Core, , , "MAXIMUM");
            initial $sdf_annotate("../../../Back_End/Chip_Top/result/final/Chip_Top.max.sdf", u_Soar_Core.u_Chip_Top, , , "MAXIMUM");
            initial $sdf_annotate("../../../Back_End/Soar_Core/result/final/Soar_Core.max.sdf", u_Soar_Core.u_Chip_Top.u_Soar_Core, , , "MAXIMUM");
            initial $sdf_annotate("../../../Back_End/Rete_Rule/result/final/Rete_Rule.max.sdf", u_Soar_Core.u_Chip_Top.u_Procedural_Mem.u_Rete_Rule_0_, , , "MAXIMUM");
            initial $sdf_annotate("../../../Back_End/Rete_Rule/result/final/Rete_Rule.max.sdf", u_Soar_Core.u_Chip_Top.u_Procedural_Mem.u_Rete_Rule_1_, , , "MAXIMUM");
            `ifdef MULTI_PM
                genvar g1;
                generate
                    for (g1 = 0; g1 < PM_NUM; g1 = g1 + 1) begin
                        initial $sdf_annotate("../../../Back_End/Chip_Top_IO/result/final/Chip_Top_IO.max.sdf", u_Procedural_Mem[g1], , , "MAXIMUM");
                        initial $sdf_annotate("../../../Back_End/Chip_Top/result/final/Chip_Top.max.sdf", u_Procedural_Mem[g1].u_Chip_Top, , , "MAXIMUM");
                        initial $sdf_annotate("../../../Back_End/Soar_Core/result/final/Soar_Core.max.sdf", u_Procedural_Mem[g1].u_Chip_Top.u_Soar_Core, , , "MAXIMUM");
                        initial $sdf_annotate("../../../Back_End/Rete_Rule/result/final/Rete_Rule.max.sdf", u_Procedural_Mem[g1].u_Chip_Top.u_Procedural_Mem.u_Rete_Rule_0_, , , "MAXIMUM");
                        initial $sdf_annotate("../../../Back_End/Rete_Rule/result/final/Rete_Rule.max.sdf", u_Procedural_Mem[g1].u_Chip_Top.u_Procedural_Mem.u_Rete_Rule_1_, , , "MAXIMUM");
                    end
                endgenerate
            `else
                genvar g1;
                generate
                    for (g1 = 0; g1 < RULE_NUM; g1 = g1 + 1) begin
                        initial $sdf_annotate("../../../Back_End/Rete_Rule/result/final/Rete_Rule.max.sdf", u_Procedural_Mem.u_Procedural_Mem.u_Rete_Rule[g1], , , "MAXIMUM");
                    end
                endgenerate
            `endif
        `else
            initial $sdf_annotate("../../../Back_End/Chip_Top/result/final/Chip_Top.max.sdf", u_Soar_Core, , , "MAXIMUM");
            initial $sdf_annotate("../../../Back_End/Soar_Core/result/final/Soar_Core.max.sdf", u_Soar_Core.u_Soar_Core, , , "MAXIMUM");
            initial $sdf_annotate("../../../Back_End/Rete_Rule/result/final/Rete_Rule.max.sdf", u_Soar_Core.u_Procedural_Mem.u_Rete_Rule_0_, , , "MAXIMUM");
            initial $sdf_annotate("../../../Back_End/Rete_Rule/result/final/Rete_Rule.max.sdf", u_Soar_Core.u_Procedural_Mem.u_Rete_Rule_1_, , , "MAXIMUM");

            `ifdef MULTI_PM
                genvar g1;
                generate
                    for (g1 = 0; g1 < PM_NUM; g1 = g1 + 1) begin
                        initial $sdf_annotate("../../../Back_End/Chip_Top/result/final/Chip_Top.max.sdf", u_Procedural_Mem[g1], , , "MAXIMUM");
                        initial $sdf_annotate("../../../Back_End/Soar_Core/result/final/Soar_Core.max.sdf", u_Procedural_Mem[g1].u_Soar_Core, , , "MAXIMUM");
                        initial $sdf_annotate("../../../Back_End/Rete_Rule/result/final/Rete_Rule.max.sdf", u_Procedural_Mem[g1].u_Procedural_Mem.u_Rete_Rule_0_, , , "MAXIMUM");
                        initial $sdf_annotate("../../../Back_End/Rete_Rule/result/final/Rete_Rule.max.sdf", u_Procedural_Mem[g1].u_Procedural_Mem.u_Rete_Rule_1_, , , "MAXIMUM");
                    end
                endgenerate
            `else
                initial $sdf_annotate("../../../Back_End/Chip_Top/result/final/Chip_Top.max.sdf", u_Procedural_Mem, , , "MAXIMUM");
                initial $sdf_annotate("../../../Back_End/Soar_Core/result/final/Soar_Core.max.sdf", u_Procedural_Mem.u_Soar_Core, , , "MAXIMUM");
                initial $sdf_annotate("../../../Back_End/Rete_Rule/result/final/Rete_Rule.max.sdf", u_Procedural_Mem.u_Procedural_Mem.u_Rete_Rule_0_, , , "MAXIMUM");
                initial $sdf_annotate("../../../Back_End/Rete_Rule/result/final/Rete_Rule.max.sdf", u_Procedural_Mem.u_Procedural_Mem.u_Rete_Rule_1_, , , "MAXIMUM");
            `endif
        `endif
    `else
        `ifdef POST_SYN_SIM
            `ifdef IO
                initial $sdf_annotate("../../DC/Chip_Top_IO/result/mapped/Chip_Top_IO.sdf", u_Soar_Core, , , "MAXIMUM");
                `ifdef MULTI_PM
                    genvar g1;
                    generate
                        for (g1 = 0; g1 < PM_NUM; g1 = g1 + 1) begin
                            initial $sdf_annotate("../../DC/Chip_Top_IO/result/mapped/Chip_Top_IO.sdf", u_Procedural_Mem[g1], , , "MAXIMUM");
                        end
                    endgenerate
                `else
                    initial $sdf_annotate("../../DC/Chip_Top_IO/result/mapped/Chip_Top_IO.sdf", u_Procedural_Mem, , , "MAXIMUM");
                `endif
            `else
                initial $sdf_annotate("../../DC/Chip_Top/result/mapped/Chip_Top.sdf", u_Soar_Core, , , "MAXIMUM");
                `ifdef MULTI_PM
                    genvar g1;
                    generate
                        for (g1 = 0; g1 < PM_NUM; g1 = g1 + 1) begin
                            initial $sdf_annotate("../../DC/Chip_Top/result/mapped/Chip_Top.sdf", u_Procedural_Mem[g1], , , "MAXIMUM");
                        end
                    endgenerate
                `else
                    initial $sdf_annotate("../../DC/Chip_Top/result/mapped/Chip_Top.sdf", u_Procedural_Mem, , , "MAXIMUM");
                `endif
            `endif
        `endif
    `endif

endmodule
