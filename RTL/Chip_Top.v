`timescale 10ps/1ps
`include "global_param.v"

`define SC TRUE
`define PM TRUE
`define DELAY TRUE // add delay manually for Procedural_Mem and Soar_Core inputs

module Chip_Top #(parameter BUF_ADDR_WIDTH = 8
`ifdef PM
                            , RULE_NUM = 2, LOG2_RULE_NUM = 1,
                            COND_NUM = 16, LOG2_COND_NUM = 4,
                            TOKEN_NUM = 64, LOG2_TOKEN_NUM = 6,
                            ACT_NUM = 64, LOG2_ACT_NUM = 6,
                            AMEM_ADDR_WIDTH = 6
`endif
                            ) (
    input          core_i_rule_init,   // write rules
    output [2:0]   core_o_phase,       // phase of top module
    // for WME Buffer to inform Rete about the change of WME
        input                          core_i_prc_next_wme,        // whether next change of wme can be fed into the rete net
        output                         core_o_prc_act_X,           // whether an activation of alpha node is needed
        output                         core_o_prc_del_add_X_ram_q, // delete or add a WME
        output [3*`WMU_WL-1 : 0]       core_o_prc_wme_X_ram_q,     // the newly added/deleted WME
    // for Action Moduel to inform WME Buffer about the change of WME
        input                          core_i_prc_wme_chng,        // one WME has been added/deleted
        input                          core_i_prc_del_add_X_ram_d, // delete or add a WME
        input  [3*`WMU_WL-1 : 0]       core_i_prc_wme_X_ram_d,     // the newly added/deleted WME
        output                         core_o_prc_new_round,       // if a rule instantiation is retracted in the same round of buffer feed when it is fired, even apply rule should retract
        output                         core_o_new_cycle,           // Soar is entering a new cycle, update opr_num_f
        output                         core_o_prc_ack,             // whether this WME has been buffered
    // for Decision Phase
        input                          core_i_sel_done_X_ram_w,    // if it is '1', then i_sel_opr_index is valid
        input  [`OPR_NUM_WL-1:0]       core_i_sel_opr_num_X_ram_a, // external selection
        output                         core_o_sel_req,             // request external to select one operator
    // for Input Phase: external sensor send change of WME
        input                          core_i_wme_chng,   // one WME has been added/deleted
        input                          core_i_del_add,    // delete or add a WME
        input  [3*`WMU_WL-1 : 0]       core_i_wme_X,      // the newly added/deleted WME
        input                          core_i_input_done, // all WMEs has been input
        output                         core_o_next_wme_X, // tell sensor that this WME has been buffered by Soar_Input
    // for Output Phase: Soar_Output tell external motor about change of WME
        input                          core_i_next_wme,   // whether this WME has been buffered by external motor
        output [3*`WMU_WL-1 : 0]       core_o_wme,        // the WME who needs to be output
    // for state monitor to read WME
        output [`WME_ADDR_WIDTH-1 : 0] core_o_max_wm_addr, // Working_Memory cells are all empty beyond this address
    input       i_clk,
    input       i_rstn,
    input [1:0] i_mode,
    output      o_clk   // test if the chip is successfully power on
    );

    localparam MODE_SC     = 2'b00; // Soar_Core is working, 2 RAMs are connected to Soar_Core
    localparam MODE_RD_BUF = 2'b01; // ports of Buf_RAM are connected to chip IO pins for user to read
    localparam MODE_RD_WME = 2'b10; // ports of WME_RAM are connected to chip IO pins for user to read
    localparam MODE_PM     = 2'b11; // Procedural_Mem is working

    // Serial to Parallel for Condition initialization (SPC) Data Width
    localparam SPC_DATA_WIDTH = `LOG2_MAX_RULE_NUM +          // prc_i_cond_rule_num[`LOG2_MAX_RULE_NUM-1 : 0]
                                LOG2_COND_NUM +               // prc_i_cond_num[LOG2_COND_NUM-1 : 0]
                                1 +                           // prc_i_last_cond
                                1 +                           // prc_i_neg_cond
                                3*(`WMU_WL+1) +               // prc_i_cond[3*(`WMU_WL+1)-1 : 0]
                                `EXTEND_COND_ID_WL+`WMU_WL+1; // prc_i_ext_cond[`EXTEND_COND_ID_WL+`WMU_WL : 0]
    // Serial to Parallel for Action initialization (SPA) Data Width
    localparam SPA_DATA_WIDTH = `LOG2_MAX_RULE_NUM +           // prc_i_act_rule_num[`LOG2_MAX_RULE_NUM-1 : 0]
                                1 +                            // prc_i_elab_appl
                                LOG2_ACT_NUM +                 // prc_i_act_num[LOG2_ACT_NUM-1 : 0]
                                1 +                            // prc_i_last_act
                                4*(`WMU_WL+1)+`MATH_FLAG_WL+1; // prc_i_action[4*(`WMU_WL+1)+`MATH_FLAG_WL : 0]
    localparam SP_DATA_WIDTH = SPA_DATA_WIDTH;
    localparam LOG2_SP_DATA_WIDTH = $clog2(SP_DATA_WIDTH);

    // pin multiplex index
    localparam PRC_I_MIN_RULE_NUM_TAIL = 0;
    localparam PRC_I_MIN_RULE_NUM_HEAD = PRC_I_MIN_RULE_NUM_TAIL + `LOG2_MAX_RULE_NUM - 1; // 4
    localparam PRC_I_PHASE_TAIL        = PRC_I_MIN_RULE_NUM_HEAD + 1;                      // 5
    localparam PRC_I_PHASE_HEAD        = PRC_I_PHASE_TAIL + 3 - 1;                         // 7
    localparam PRC_I_COND_INIT_SPI_IDX = PRC_I_PHASE_HEAD + 1;                             // 8
    localparam PRC_I_COND_SPI_IDX      = PRC_I_COND_INIT_SPI_IDX + 1;                      // 9
    localparam PRC_I_ACT_INIT_SPI_IDX  = PRC_I_COND_SPI_IDX + 1;                           // 10
    localparam PRC_I_ACTION_SPI_IDX    = PRC_I_ACT_INIT_SPI_IDX + 1;                       // 11
    localparam PRC_I_ACT_SPI_IDX       = PRC_I_ACTION_SPI_IDX + 1;                         // 12
    localparam PRC_I_NEW_ROUND_IDX     = PRC_I_ACT_SPI_IDX + 1;                            // 13
    localparam PRC_I_NEW_CYCLE_IDX     = PRC_I_NEW_ROUND_IDX + 1;                          // 14
    localparam PRC_I_ACK_SPI_IDX       = PRC_I_NEW_CYCLE_IDX + 1;                          // 15

    // signal definition
    `ifdef SC
        // for WME Buffer to inform Rete about the change of WME
            wire                         core_o_prc_act;     // whether an activation of alpha node is needed
            wire                         core_o_prc_del_add; // delete or add a WME
            wire [3*`WMU_WL-1 : 0]       core_o_prc_wme;     // the newly added/deleted WME
        // for Action Moduel to inform WME Buffer about the change of WME
            wire                         core_i_prc_del_add; // delete or add a WME
            wire [3*`WMU_WL-1 : 0]       core_i_prc_wme;     // the newly added/deleted WME
        // for Decision Phase
            wire                         core_i_sel_done;    // if it is '1', then i_sel_opr_index is valid
            wire [`OPR_NUM_WL-1:0]       core_i_sel_opr_num; // external selection
        // for Input Phase: external sensor send change of WME
            wire [3*`WMU_WL-1 : 0]       core_i_wme;         // the newly added/deleted WME
            wire                         core_o_next_wme;    // tell sensor that this WME has been buffered by Soar_Input
        // for external RAM (Working Memory)
            wire                         core_wm_i_wrn;
            wire [`WME_ADDR_WIDTH-1 : 0] core_wm_i_addr;
            wire [3*`WMU_WL-1 : 0]       core_wm_i_wme;
            wire [3*`WMU_WL-1 : 0]       core_wm_o_wme;
        // for external RAM (MWE Buffer)
            wire                         core_buf_ram_i_wrn;
            wire [BUF_ADDR_WIDTH-1 : 0]  core_buf_ram_i_addr;
            wire [3*`WMU_WL : 0]         core_buf_ram_i_data;
            wire [3*`WMU_WL : 0]         core_buf_ram_o_data;
        // WME buffer RAM
            wire [3*`WMU_WL : 0]         buf_o_data;
            wire [3*`WMU_WL : 0]         buf_i_data;
            wire [BUF_ADDR_WIDTH-1 : 0]  buf_i_addr;
            wire                         buf_i_wrn;
            wire                         buf_i_csb;
            wire                         buf_i_nap;
            reg                          buf_i_csb_reg;
            reg                          buf_i_nap_reg;
        // working memory RAM
            wire [3*`WMU_WL-1 : 0]       wm_o_wme;
            wire [3*`WMU_WL-1 : 0]       wm_i_wme;
            wire [`WME_ADDR_WIDTH-1 : 0] wm_i_addr;
            wire                         wm_i_wrn;
            wire                         wm_i_csb;
            wire                         wm_i_nap;
            reg                          wm_i_csb_reg;
            reg                          wm_i_nap_reg;
    `endif
    `ifdef PM
        wire [`LOG2_MAX_RULE_NUM-1 : 0] prc_i_min_rule_num;     // rule number in this module begins from this number
        wire [2:0]                      prc_i_phase;            // phase in Soar_Core, to judge if elaboration/application rules can fire
        // for rule initialization
            wire                                   prc_i_cond_init_spi;
            wire                                   prc_i_cond_spi;
            wire                                   prc_i_act_init_spi;
            wire                                   prc_i_action_spi;
            wire                                   prc_i_cond_init;     // write conditions to nodes
            wire [`LOG2_MAX_RULE_NUM-1 : 0]        prc_i_cond_rule_num; // the number of this rule
            wire [LOG2_COND_NUM-1 : 0]             prc_i_cond_num;      // the position of the cond in the rule
            wire                                   prc_i_last_cond;     // whether this condition is the last cond in the rule in initializing
            wire                                   prc_i_neg_cond;      // whether this condition is an negated conditions
            wire [3*(`WMU_WL+1)-1 : 0]             prc_i_cond;          // the condition
            wire [`EXTEND_COND_ID_WL+`WMU_WL : 0]  prc_i_ext_cond;      // the extend condition
            wire                                   prc_i_act_init;      // write actions
            wire [`LOG2_MAX_RULE_NUM-1 : 0]        prc_i_act_rule_num;  // the number of this rule
            wire                                   prc_i_elab_appl;     // 0-elaboration rule, 1-application rule
            wire [LOG2_ACT_NUM-1 : 0]              prc_i_act_num;       // the position of the action in the rule
            wire                                   prc_i_last_act;      // whether this action is the last action in the rule in initializing
            wire [4*(`WMU_WL+1)+`MATH_FLAG_WL : 0] prc_i_action;        // the action
        // for WME Buffer to inform Rete about the change of WME
            wire                   prc_i_act;       // whether an activation of alpha node is needed
            wire                   prc_i_del_add;   // delete or add a WME
            wire [3*`WMU_WL-1 : 0] prc_i_wme;       // the newly added/deleted WME
            wire                   prc_o_next_wme;  // whether next change of wme can be fed into the rete net
        // for Action Moduel to inform WME Buffer about the change of WME
            wire                   prc_i_new_round; // if a rule instantiation is retracted in the same round of buffer feed when it is fired, even apply rule should retract
            wire                   prc_i_new_cycle; // Soar is entering a new cycle, update opr_num_f
            wire                   prc_i_ack;       // whether this WME has been buffered
            wire                   prc_o_wme_chng;  // one WME has been added/deleted
            wire                   prc_o_del_add;   // delete or add a WME
            wire [3*`WMU_WL-1 : 0] prc_o_wme;       // the newly added/deleted WME
        // S2P_COND ports
            wire                            spc_i_ena;
            wire [LOG2_SP_DATA_WIDTH-1 : 0] spc_i_data_len;
            wire                            spc_i_data;
            wire                            spc_o_valid;
            wire [SP_DATA_WIDTH-1 : 0]      spc_o_data;
        // S2P_ACT ports
            wire                            spa_i_ena;
            wire [LOG2_SP_DATA_WIDTH-1 : 0] spa_i_data_len;
            wire                            spa_i_data;
            wire                            spa_o_valid;
            wire [SP_DATA_WIDTH-1 : 0]      spa_o_data;
    `endif

    assign o_clk = ~i_clk;
    // assign o_clk = 1'b0;

    // set buf_i_csb_reg, buf_i_nap_reg, wm_i_csb_reg, wm_i_nap_reg
    always @(posedge i_clk) begin
        if (~i_rstn) begin
            buf_i_csb_reg <= 1'b0;
            buf_i_nap_reg <= 1'b0;
            wm_i_csb_reg  <= 1'b0;
            wm_i_nap_reg  <= 1'b0;
        end else begin
            buf_i_csb_reg <= (i_mode == MODE_PM);
            buf_i_nap_reg <= (i_mode == MODE_PM);
            wm_i_csb_reg  <= (i_mode == MODE_PM);
            wm_i_nap_reg  <= (i_mode == MODE_PM);            
        end
    end

    // connect ports
    assign core_o_prc_act_X  = (i_mode == MODE_PM) ? prc_o_wme_chng : core_o_prc_act;
    assign core_o_next_wme_X = (i_mode == MODE_PM) ? prc_o_next_wme : core_o_next_wme;
    assign {core_o_prc_del_add_X_ram_q, core_o_prc_wme_X_ram_q} = (i_mode == MODE_SC)     ? {core_o_prc_del_add, core_o_prc_wme} :
                                                                  (i_mode == MODE_PM)     ? {prc_o_del_add, prc_o_wme} :
                                                                  (i_mode == MODE_RD_BUF) ? buf_o_data :
                                                                  (i_mode == MODE_RD_WME) ? {1'b0, wm_o_wme} : `ZERO(3*`WMU_WL+1);
    `ifdef SC
        // connect Soar_Core inputs (inputs have been connected by definition)
            `ifdef DELAY
                localparam CLK_PERIOD = 64'd2000;
                assign #(CLK_PERIOD/5) core_i_prc_del_add  = (i_mode == MODE_SC) ? core_i_prc_del_add_X_ram_d : 1'b0;
                assign #(CLK_PERIOD/5) core_i_prc_wme      = (i_mode == MODE_SC) ? core_i_prc_wme_X_ram_d     : `ZERO(3*`WMU_WL);
                assign #(CLK_PERIOD/5) core_i_sel_done     = (i_mode == MODE_SC) ? core_i_sel_done_X_ram_w    : 1'b0;
                assign #(CLK_PERIOD/5) core_i_sel_opr_num  = (i_mode == MODE_SC) ? core_i_sel_opr_num_X_ram_a : `ZERO(`OPR_NUM_WL);
                assign #(CLK_PERIOD/5) core_i_wme          = (i_mode == MODE_SC) ? core_i_wme_X               : `ZERO(3*`WMU_WL);
                assign #(CLK_PERIOD/5) core_wm_o_wme       = (i_mode == MODE_SC) ? wm_o_wme                   : `ZERO(3*`WMU_WL);
                assign #(CLK_PERIOD/5) core_buf_ram_o_data = (i_mode == MODE_SC) ? buf_o_data                 : `ZERO(3*`WMU_WL+1);
            `else
                assign core_i_prc_del_add  = (i_mode == MODE_SC) ? core_i_prc_del_add_X_ram_d : 1'b0;
                assign core_i_prc_wme      = (i_mode == MODE_SC) ? core_i_prc_wme_X_ram_d     : `ZERO(3*`WMU_WL);
                assign core_i_sel_done     = (i_mode == MODE_SC) ? core_i_sel_done_X_ram_w    : 1'b0;
                assign core_i_sel_opr_num  = (i_mode == MODE_SC) ? core_i_sel_opr_num_X_ram_a : `ZERO(`OPR_NUM_WL);
                assign core_i_wme          = (i_mode == MODE_SC) ? core_i_wme_X               : `ZERO(3*`WMU_WL);
                assign core_wm_o_wme       = (i_mode == MODE_SC) ? wm_o_wme                   : `ZERO(3*`WMU_WL);
                assign core_buf_ram_o_data = (i_mode == MODE_SC) ? buf_o_data                 : `ZERO(3*`WMU_WL+1);
            `endif
        // connect WME Buffer RAM inputs (other inputs have been connected by definition)
            `ifdef DELAY
                assign #(CLK_PERIOD/5) buf_i_data = ~i_rstn                 ? `ZERO(3*`WMU_WL+1) :
                                                    (i_mode == MODE_SC)     ? core_buf_ram_i_data :
                                                    (i_mode == MODE_RD_BUF) ? {core_i_prc_del_add_X_ram_d, core_i_prc_wme_X_ram_d} :
                                                    `ZERO(3*`WMU_WL+1);
                assign #(CLK_PERIOD/5) buf_i_addr = ~i_rstn                 ? `ZERO(BUF_ADDR_WIDTH) :
                                                    (i_mode == MODE_SC)     ? core_buf_ram_i_addr :
                                                    (i_mode == MODE_RD_BUF) ? core_i_sel_opr_num_X_ram_a[BUF_ADDR_WIDTH-1 : 0] :
                                                    `ZERO(BUF_ADDR_WIDTH);
                assign #(CLK_PERIOD/5) buf_i_wrn  = ~i_rstn                 ? 1'b1 :
                                                    (i_mode == MODE_SC)     ? core_buf_ram_i_wrn :
                                                    (i_mode == MODE_RD_BUF) ? core_i_sel_done_X_ram_w : 1'b1;
                assign #(CLK_PERIOD/5) buf_i_csb  = buf_i_csb_reg;
                assign #(CLK_PERIOD/5) buf_i_nap  = buf_i_nap_reg;
            `else
                assign buf_i_data = ~i_rstn                 ? `ZERO(3*`WMU_WL+1) :
                                    (i_mode == MODE_SC)     ? core_buf_ram_i_data :
                                    (i_mode == MODE_RD_BUF) ? {core_i_prc_del_add_X_ram_d, core_i_prc_wme_X_ram_d} :
                                    `ZERO(3*`WMU_WL+1);
                assign buf_i_addr = ~i_rstn                 ? `ZERO(BUF_ADDR_WIDTH) :
                                    (i_mode == MODE_SC)     ? core_buf_ram_i_addr :
                                    (i_mode == MODE_RD_BUF) ? core_i_sel_opr_num_X_ram_a[BUF_ADDR_WIDTH-1 : 0] :
                                    `ZERO(BUF_ADDR_WIDTH);
                assign buf_i_wrn  = ~i_rstn                 ? 1'b1 :
                                    (i_mode == MODE_SC)     ? core_buf_ram_i_wrn :
                                    (i_mode == MODE_RD_BUF) ? core_i_sel_done_X_ram_w : 1'b1;
                assign buf_i_csb  = buf_i_csb_reg;
                assign buf_i_nap  = buf_i_nap_reg;
            `endif
        // connect Working Memory RAM inputs (other inputs have been connected by definition)
            `ifdef DELAY
                assign #(CLK_PERIOD/5) wm_i_wme  = ~i_rstn                 ? `ZERO(3*`WMU_WL) :
                                                   (i_mode == MODE_SC)     ? core_wm_i_wme :
                                                   (i_mode == MODE_RD_WME) ? core_i_prc_wme_X_ram_d :
                                                   `ZERO(3*`WMU_WL);
                assign #(CLK_PERIOD/5) wm_i_addr = ~i_rstn                 ? `ZERO(`WME_ADDR_WIDTH) :
                                                   (i_mode == MODE_SC)     ? core_wm_i_addr :
                                                   (i_mode == MODE_RD_WME) ? core_i_sel_opr_num_X_ram_a[`WME_ADDR_WIDTH-1 : 0] :
                                                   `ZERO(`WME_ADDR_WIDTH);
                assign #(CLK_PERIOD/5) wm_i_wrn  = ~i_rstn                 ? 1'b1 :
                                                   (i_mode == MODE_SC)     ? core_wm_i_wrn :
                                                   (i_mode == MODE_RD_WME) ? core_i_sel_done_X_ram_w : 1'b1;
                assign #(CLK_PERIOD/5) wm_i_csb  = wm_i_csb_reg;
                assign #(CLK_PERIOD/5) wm_i_nap  = wm_i_nap_reg;
            `else
                assign wm_i_wme  = ~i_rstn                 ? `ZERO(3*`WMU_WL) :
                                   (i_mode == MODE_SC)     ? core_wm_i_wme :
                                   (i_mode == MODE_RD_WME) ? core_i_prc_wme_X_ram_d :
                                   `ZERO(3*`WMU_WL);
                assign wm_i_addr = ~i_rstn                 ? `ZERO(`WME_ADDR_WIDTH) :
                                   (i_mode == MODE_SC)     ? core_wm_i_addr :
                                   (i_mode == MODE_RD_WME) ? core_i_sel_opr_num_X_ram_a[`WME_ADDR_WIDTH-1 : 0] :
                                   `ZERO(`WME_ADDR_WIDTH);
                assign wm_i_wrn  = ~i_rstn                 ? 1'b1 :
                                   (i_mode == MODE_SC)     ? core_wm_i_wrn :
                                   (i_mode == MODE_RD_WME) ? core_i_sel_done_X_ram_w : 1'b1;
                assign wm_i_csb  = wm_i_csb_reg;
                assign wm_i_nap  = wm_i_nap_reg;
            `endif
    `endif
    `ifdef PM
        // connect Procedural_Mem inputs
            `ifdef DELAY
                assign #(CLK_PERIOD/5) prc_i_min_rule_num = (i_mode == MODE_PM) ? core_i_wme_X[PRC_I_MIN_RULE_NUM_HEAD:PRC_I_MIN_RULE_NUM_TAIL] : `ZERO(`LOG2_MAX_RULE_NUM);
                assign #(CLK_PERIOD/5) prc_i_phase        = (i_mode == MODE_PM) ? core_i_wme_X[PRC_I_PHASE_HEAD:PRC_I_PHASE_TAIL] : `ZERO(3);
                assign #(CLK_PERIOD/5) prc_i_act          = (i_mode == MODE_PM) ? core_i_wme_X[PRC_I_ACT_SPI_IDX] : 1'b0;
                assign #(CLK_PERIOD/5) prc_i_del_add      = (i_mode == MODE_PM) ? core_i_prc_del_add_X_ram_d : 1'b0;
                assign #(CLK_PERIOD/5) prc_i_wme          = (i_mode == MODE_PM) ? core_i_prc_wme_X_ram_d : `ZERO(3*`WMU_WL);
                assign #(CLK_PERIOD/5) prc_i_new_round    = (i_mode == MODE_PM) ? core_i_wme_X[PRC_I_NEW_ROUND_IDX] : 1'b0;
                assign #(CLK_PERIOD/5) prc_i_new_cycle    = (i_mode == MODE_PM) ? core_i_wme_X[PRC_I_NEW_CYCLE_IDX] : 1'b0;
                assign #(CLK_PERIOD/5) prc_i_ack          = (i_mode == MODE_PM) ? core_i_wme_X[PRC_I_ACK_SPI_IDX] : 1'b0;
                assign #(CLK_PERIOD/5) prc_i_cond_init    = spc_o_valid;
                assign #(CLK_PERIOD/5) {prc_i_cond_rule_num,
                                        prc_i_cond_num,
                                        prc_i_last_cond,
                                        prc_i_neg_cond,
                                        prc_i_cond,
                                        prc_i_ext_cond} = spc_o_data[SPC_DATA_WIDTH-1 : 0];
                assign #(CLK_PERIOD/5) prc_i_act_init   = spa_o_valid;
                assign #(CLK_PERIOD/5) {prc_i_act_rule_num,
                                        prc_i_elab_appl,
                                        prc_i_act_num,
                                        prc_i_last_act,
                                        prc_i_action}   = spa_o_data[SPA_DATA_WIDTH-1 : 0];
            `else
                assign prc_i_min_rule_num = (i_mode == MODE_PM) ? core_i_wme_X[PRC_I_MIN_RULE_NUM_HEAD:PRC_I_MIN_RULE_NUM_TAIL] : `ZERO(`LOG2_MAX_RULE_NUM);
                assign prc_i_phase        = (i_mode == MODE_PM) ? core_i_wme_X[PRC_I_PHASE_HEAD:PRC_I_PHASE_TAIL] : `ZERO(3);
                assign prc_i_act          = (i_mode == MODE_PM) ? core_i_wme_X[PRC_I_ACT_SPI_IDX] : 1'b0;
                assign prc_i_del_add      = (i_mode == MODE_PM) ? core_i_prc_del_add_X_ram_d : 1'b0;
                assign prc_i_wme          = (i_mode == MODE_PM) ? core_i_prc_wme_X_ram_d : `ZERO(3*`WMU_WL);
                assign prc_i_new_round    = (i_mode == MODE_PM) ? core_i_wme_X[PRC_I_NEW_ROUND_IDX] : 1'b0;
                assign prc_i_new_cycle    = (i_mode == MODE_PM) ? core_i_wme_X[PRC_I_NEW_CYCLE_IDX] : 1'b0;
                assign prc_i_ack          = (i_mode == MODE_PM) ? core_i_wme_X[PRC_I_ACK_SPI_IDX] : 1'b0;
                assign prc_i_cond_init    = spc_o_valid;
                assign {prc_i_cond_rule_num,
                        prc_i_cond_num,
                        prc_i_last_cond,
                        prc_i_neg_cond,
                        prc_i_cond,
                        prc_i_ext_cond} = spc_o_data[SPC_DATA_WIDTH-1 : 0];
                assign prc_i_act_init   = spa_o_valid;
                assign {prc_i_act_rule_num,
                        prc_i_elab_appl,
                        prc_i_act_num,
                        prc_i_last_act,
                        prc_i_action}   = spa_o_data[SPA_DATA_WIDTH-1 : 0];
            `endif
        // connect S2P_COND inputs
            `ifdef DELAY
                // assign prc_i_cond_init_spi = (i_mode == MODE_PM) ? core_i_wme_X[PRC_I_COND_INIT_SPI_IDX] : 1'b0;
                // assign prc_i_cond_spi      = (i_mode == MODE_PM) ? core_i_wme_X[PRC_I_COND_SPI_IDX] : 1'b0;
                // assign spc_i_ena           = prc_i_cond_init_spi;
                // assign spc_i_data_len      = SPC_DATA_WIDTH;
                // assign spc_i_data          = prc_i_cond_spi;
                assign #(CLK_PERIOD/5) prc_i_cond_init_spi = (i_mode == MODE_PM) ? core_i_wme_X[PRC_I_COND_INIT_SPI_IDX] : 1'b0;
                assign #(CLK_PERIOD/5) prc_i_cond_spi      = (i_mode == MODE_PM) ? core_i_wme_X[PRC_I_COND_SPI_IDX] : 1'b0;
                assign #(CLK_PERIOD/5) spc_i_ena           = prc_i_cond_init_spi;
                assign #(CLK_PERIOD/5) spc_i_data_len      = SPC_DATA_WIDTH;
                assign #(CLK_PERIOD/5) spc_i_data          = prc_i_cond_spi;
            `else
                assign prc_i_cond_init_spi = (i_mode == MODE_PM) ? core_i_wme_X[PRC_I_COND_INIT_SPI_IDX] : 1'b0;
                assign prc_i_cond_spi      = (i_mode == MODE_PM) ? core_i_wme_X[PRC_I_COND_SPI_IDX] : 1'b0;
                assign spc_i_ena           = prc_i_cond_init_spi;
                assign spc_i_data_len      = SPC_DATA_WIDTH;
                assign spc_i_data          = prc_i_cond_spi;
            `endif
        // connect S2P_ACT inputs
            `ifdef DELAY
                assign #(CLK_PERIOD/5) prc_i_act_init_spi = (i_mode == MODE_PM) ? core_i_wme_X[PRC_I_ACT_INIT_SPI_IDX] : 1'b0;
                assign #(CLK_PERIOD/5) prc_i_action_spi   = (i_mode == MODE_PM) ? core_i_wme_X[PRC_I_ACTION_SPI_IDX] : 1'b0;
                assign #(CLK_PERIOD/5) spa_i_ena          = prc_i_act_init_spi;
                assign #(CLK_PERIOD/5) spa_i_data_len     = SPA_DATA_WIDTH;
                assign #(CLK_PERIOD/5) spa_i_data         = prc_i_action_spi;
            `else
                assign prc_i_act_init_spi = (i_mode == MODE_PM) ? core_i_wme_X[PRC_I_ACT_INIT_SPI_IDX] : 1'b0;
                assign prc_i_action_spi   = (i_mode == MODE_PM) ? core_i_wme_X[PRC_I_ACTION_SPI_IDX] : 1'b0;
                assign spa_i_ena          = prc_i_act_init_spi;
                assign spa_i_data_len     = SPA_DATA_WIDTH;
                assign spa_i_data         = prc_i_action_spi;
            `endif
    `endif

    // instantiation
    `ifdef SC
        // Soar_Core #(.BUF_ADDR_WIDTH(BUF_ADDR_WIDTH)) u_Soar_Core(
        Soar_Core u_Soar_Core(
            .i_clk           ( i_clk ),
            .i_rstn          ( i_rstn ),
            .i_rule_init     ( core_i_rule_init ),
            .i_prc_next_wme  ( core_i_prc_next_wme ),
            .o_prc_act       ( core_o_prc_act ),
            .o_prc_del_add   ( core_o_prc_del_add ),
            .o_prc_wme       ( core_o_prc_wme[3*`WMU_WL-1 : 0] ),
            .i_prc_wme_chng  ( core_i_prc_wme_chng ),
            .i_prc_del_add   ( core_i_prc_del_add ),
            .i_prc_wme       ( core_i_prc_wme[3*`WMU_WL-1 : 0] ),
            .o_prc_new_round ( core_o_prc_new_round ),
            .o_new_cycle     ( core_o_new_cycle ),
            .o_prc_ack       ( core_o_prc_ack ),
            .i_sel_done      ( core_i_sel_done ),
            .i_sel_opr_num   ( core_i_sel_opr_num[`OPR_NUM_WL-1:0] ),
            .o_sel_req       ( core_o_sel_req ),
            .o_phase         ( core_o_phase[2:0] ),
            .i_wme_chng      ( core_i_wme_chng ),
            .i_del_add       ( core_i_del_add ),
            .i_wme           ( core_i_wme[3*`WMU_WL-1 : 0] ),
            .i_input_done    ( core_i_input_done ),
            .o_next_wme      ( core_o_next_wme ),
            .i_next_wme      ( core_i_next_wme ),
            .o_wme           ( core_o_wme[3*`WMU_WL-1 : 0] ),
            .o_max_wm_addr   ( core_o_max_wm_addr[`WME_ADDR_WIDTH-1 : 0] ),
            .wm_i_wrn        ( core_wm_i_wrn ),
            .wm_i_addr       ( core_wm_i_addr[`WME_ADDR_WIDTH-1 : 0] ),
            .wm_i_wme        ( core_wm_i_wme[3*`WMU_WL-1 : 0] ),
            .wm_o_wme        ( core_wm_o_wme[3*`WMU_WL-1 : 0] ),
            .buf_ram_i_wrn   ( core_buf_ram_i_wrn ),
            .buf_ram_i_addr  ( core_buf_ram_i_addr[BUF_ADDR_WIDTH-1:0] ),
            .buf_ram_i_data  ( core_buf_ram_i_data[3*`WMU_WL:0] ),
            .buf_ram_o_data  ( core_buf_ram_o_data[3*`WMU_WL:0] )
        );
        SYLB40_256X49X1CM2 u_Buffer_Ram(
            .DO   ( buf_o_data[3*`WMU_WL : 0] ),
            .DI   ( buf_i_data[3*`WMU_WL : 0] ),
            .A    ( buf_i_addr[BUF_ADDR_WIDTH-1 : 0] ),
            .DVSE ( 1'b0 ),
            .DVS  ( 4'b0000 ),
            .WEB  ( buf_i_wrn ),
            .CK   ( i_clk ),
            .CSB  ( buf_i_csb ),
            .NAP  ( buf_i_nap )
        );
        SYLB40_1024X48X1CM4 u_Working_Memory(
            .DO   ( wm_o_wme[3*`WMU_WL-1 : 0] ),
            .DI   ( wm_i_wme[3*`WMU_WL-1 : 0] ),
            .A    ( wm_i_addr[`WME_ADDR_WIDTH-1 : 0] ),
            .DVSE ( 1'b0 ),
            .DVS  ( 4'b0000 ),
            .WEB  ( wm_i_wrn ),
            .CK   ( i_clk ),
            .CSB  ( wm_i_csb ),
            .NAP  ( wm_i_nap )
        );
    `endif
    `ifdef PM
        My_Serial2Parallel #(.DATA_WIDTH(SP_DATA_WIDTH)) u_S2P_COND(
            .i_clk      ( i_clk ),
            .i_rstn     ( i_rstn ),
            .i_ena      ( spc_i_ena ),
            .i_data_len ( spc_i_data_len[LOG2_SP_DATA_WIDTH-1 : 0] ),
            .i_data     ( spc_i_data ),
            .o_valid    ( spc_o_valid ),
            .o_data     ( spc_o_data[SP_DATA_WIDTH-1 : 0] )
        );
        My_Serial2Parallel #(.DATA_WIDTH(SP_DATA_WIDTH)) u_S2P_ACT(
            .i_clk      ( i_clk ),
            .i_rstn     ( i_rstn ),
            .i_ena      ( spa_i_ena ),
            .i_data_len ( spa_i_data_len[LOG2_SP_DATA_WIDTH-1 : 0] ),
            .i_data     ( spa_i_data ),
            .o_valid    ( spa_o_valid ),
            .o_data     ( spa_o_data[SP_DATA_WIDTH-1 : 0] )
        );
        Procedural_Mem #(.RULE_NUM(RULE_NUM), .LOG2_RULE_NUM(LOG2_RULE_NUM),
                        .COND_NUM(COND_NUM), .LOG2_COND_NUM(LOG2_COND_NUM),
                        .TOKEN_NUM(TOKEN_NUM), .LOG2_TOKEN_NUM(LOG2_TOKEN_NUM),
                        .ACT_NUM(ACT_NUM), .LOG2_ACT_NUM(LOG2_ACT_NUM),
                        .AMEM_ADDR_WIDTH(AMEM_ADDR_WIDTH)) u_Procedural_Mem(
            .i_clk           ( i_clk ),
            .i_rstn          ( i_rstn ),
            .i_min_rule_num  ( prc_i_min_rule_num[`LOG2_MAX_RULE_NUM-1 : 0] ),
            .i_phase         ( prc_i_phase[2:0] ),
            .i_cond_init     ( prc_i_cond_init ),
            .i_cond_rule_num ( prc_i_cond_rule_num[`LOG2_MAX_RULE_NUM-1 : 0] ),
            .i_cond_num      ( prc_i_cond_num[LOG2_COND_NUM-1 : 0] ),
            .i_last_cond     ( prc_i_last_cond ),
            .i_neg_cond      ( prc_i_neg_cond ),
            .i_cond          ( prc_i_cond[3*(`WMU_WL+1)-1 : 0] ),
            .i_ext_cond      ( prc_i_ext_cond[`EXTEND_COND_ID_WL+`WMU_WL : 0] ),
            .i_act_init      ( prc_i_act_init ),
            .i_act_rule_num  ( prc_i_act_rule_num[`LOG2_MAX_RULE_NUM-1 : 0] ),
            .i_elab_appl     ( prc_i_elab_appl ),
            .i_act_num       ( prc_i_act_num[LOG2_ACT_NUM-1 : 0] ),
            .i_last_act      ( prc_i_last_act ),
            .i_action        ( prc_i_action[4*(`WMU_WL+1)+`MATH_FLAG_WL : 0] ),
            .i_act           ( prc_i_act ),
            .i_del_add       ( prc_i_del_add ),
            .i_wme           ( prc_i_wme[3*`WMU_WL-1 : 0] ),
            .o_next_wme      ( prc_o_next_wme ),
            .i_new_round     ( prc_i_new_round ),
            .i_new_cycle     ( prc_i_new_cycle ),
            .i_ack           ( prc_i_ack ),
            .o_wme_chng      ( prc_o_wme_chng ),
            .o_del_add       ( prc_o_del_add ),
            .o_wme           ( prc_o_wme[3*`WMU_WL-1 : 0] )
        );
    `endif

endmodule
