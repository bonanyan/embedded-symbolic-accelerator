`timescale 10ps/1ps
`include "global_param.v"

`define PM TRUE
// `define PG TRUE

module Chip_Top_IO #(parameter BUF_ADDR_WIDTH = 8, PG_NUM = 8
`ifdef PM
                            , RULE_NUM = 2, LOG2_RULE_NUM = 1,
                            COND_NUM = 16, LOG2_COND_NUM = 4,
                            TOKEN_NUM = 64, LOG2_TOKEN_NUM = 6,
                            ACT_NUM = 64, LOG2_ACT_NUM = 6,
                            AMEM_ADDR_WIDTH = 6
`endif
                            ) (
    input          core_i_rule_init_pad,   // write rules
    output [2:0]   core_o_phase_pad,       // phase of top module
    // for WME Buffer to inform Rete about the change of WME
        input                          core_i_prc_next_wme_pad,        // whether next change of wme can be fed into the rete net
        output                         core_o_prc_act_X_pad,           // whether an activation of alpha node is needed
        output                         core_o_prc_del_add_X_ram_q_pad, // delete or add a WME
        output [3*`WMU_WL-1 : 0]       core_o_prc_wme_X_ram_q_pad,     // the newly added/deleted WME
    // for Action Moduel to inform WME Buffer about the change of WME
        input                          core_i_prc_wme_chng_pad,        // one WME has been added/deleted
        input                          core_i_prc_del_add_X_ram_d_pad, // delete or add a WME
        input  [3*`WMU_WL-1 : 0]       core_i_prc_wme_X_ram_d_pad,     // the newly added/deleted WME
        output                         core_o_prc_new_round_pad,       // if a rule instantiation is retracted in the same round of buffer feed when it is fired, even apply rule should retract
        output                         core_o_new_cycle_pad,           // Soar is entering a new cycle, update opr_num_f
        output                         core_o_prc_ack_pad,             // whether this WME has been buffered
    // for Decision Phase
        input                          core_i_sel_done_X_ram_w_pad,    // if it is '1', then i_sel_opr_index is valid
        input  [`OPR_NUM_WL-1:0]       core_i_sel_opr_num_X_ram_a_pad, // external selection
        output                         core_o_sel_req_pad,             // request external to select one operator
    // for Input Phase: external sensor send change of WME
        input                          core_i_wme_chng_pad,        // one WME has been added/deleted
        input                          core_i_del_add_pad,         // delete or add a WME
        input  [3*`WMU_WL-1 : 0]       core_i_wme_X_pad,           // the newly added/deleted WME
        input                          core_i_input_done_pad,      // all WMEs has been input
        output                         core_o_next_wme_X_pad,      // tell sensor that this WME has been buffered by Soar_Input
    // for Output Phase: Soar_Output tell external motor about change of WME
        input                          core_i_next_wme_pad,        // whether this WME has been buffered by external motor
        output [3*`WMU_WL-1 : 0]       core_o_wme_pad,             // the WME who needs to be output
    // for state monitor to read WME
        output [`WME_ADDR_WIDTH-1 : 0] core_o_max_wm_addr_pad,     // Working_Memory cells are all empty beyond this address

    `ifdef PG
        inout [PG_NUM-1 : 0] VDD,
        inout [PG_NUM-1 : 0] VDDIO,
        inout [PG_NUM-1 : 0] VSS,
        inout [PG_NUM-1 : 0] VSSIO,
    `endif

    input       i_clk_pad,
    input       i_rstn_pad,
    input [1:0] i_mode_pad, // i_mode[0]: which module is working, Soar_Core or Procedural_Mem; i_mode[1]: if RAM is working
    output      o_clk_pad   // test if the chip is successfully power on
    );

    // signal definition
    wire       core_i_rule_init; // write rules
    wire [2:0] core_o_phase;     // phase of top module
    // for WME Buffer to inform Rete about the change of WME
        wire                         core_i_prc_next_wme;        // whether next change of wme can be fed into the rete net
        wire                         core_o_prc_act_X;           // whether an activation of alpha node is needed
        wire                         core_o_prc_del_add_X_ram_q; // delete or add a WME
        wire [3*`WMU_WL-1 : 0]       core_o_prc_wme_X_ram_q;     // the newly added/deleted WME
    // for Action Moduel to inform WME Buffer about the change of WME
        wire                         core_i_prc_wme_chng;        // one WME has been added/deleted
        wire                         core_i_prc_del_add_X_ram_d; // delete or add a WME
        wire [3*`WMU_WL-1 : 0]       core_i_prc_wme_X_ram_d;     // the newly added/deleted WME
        wire                         core_o_prc_new_round;       // if a rule instantiation is retracted in the same round of buffer feed when it is fired, even apply rule should retract
        wire                         core_o_new_cycle;           // Soar is entering a new cycle, update opr_num_f
        wire                         core_o_prc_ack;             // whether this WME has been buffered
    // for Decision Phase
        wire                         core_i_sel_done_X_ram_w;    // if it is '1', then i_sel_opr_index is valid
        wire [`OPR_NUM_WL-1:0]       core_i_sel_opr_num_X_ram_a; // external selection
        wire                         core_o_sel_req;             // request external to select one operator
    // for Input Phase: external sensor send change of WME
        wire                         core_i_wme_chng;    // one WME has been added/deleted
        wire                         core_i_del_add;     // delete or add a WME
        wire [3*`WMU_WL-1 : 0]       core_i_wme_X;       // the newly added/deleted WME
        wire                         core_i_input_done;  // all WMEs has been input
        wire                         core_o_next_wme_X;  // tell sensor that this WME has been buffered by Soar_Input
    // for Output Phase: Soar_Output tell external motor about change of WME
        wire                         core_i_next_wme;    // whether this WME has been buffered by external motor
        wire [3*`WMU_WL-1 : 0]       core_o_wme;         // the WME who needs to be output
    // for state monitor to read WME
        wire [`WME_ADDR_WIDTH-1 : 0] core_o_max_wm_addr; // Working_Memory cells are all empty beyond this address
    wire       i_clk;
    wire       i_rstn;
    wire [1:0] i_mode;
    wire       o_clk;  // test if the chip is successfully power on

    wire       PORE;   // output of SPOC (for power on control)

    `ifdef PG
        wire VDD_, VDDIO_, VSS_, VSSIO_;
        genvar i;
        generate
            for (i = 0; i < PG_NUM-1; i = i + 1) begin: connect_pg_pin
                assign VDD[i]   = VDD[i+1];
                assign VDDIO[i] = VDDIO[i+1];
                assign VSS[i]   = VSS[i+1];
                assign VSSIO[i] = VSSIO[i+1];
            end
            assign VDD_   = VDD[0];
            assign VDDIO_ = VDDIO[0];
            assign VSS_   = VSS[0];
            assign VSSIO_ = VSSIO[0];
        endgenerate
    `endif

    `ifdef PG
        SUMAFS iopad_core_i_rule_init(.PAD(core_i_rule_init_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(VDD_), .VDDIO(VDDIO_), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(VSS_), .VSSIO(VSSIO_), .PD(1'b0), .PU(1'b0), 
            .OE(1'b0), .DO(1'b0),
            .IE(1'b1), .DI(core_i_rule_init)
        );
        SUMAFS iopad_core_o_phase[2:0](.PAD(core_o_phase_pad[2:0]),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(VDD_), .VDDIO(VDDIO_), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(VSS_), .VSSIO(VSSIO_), .PD(1'b0), .PU(1'b0), 
            .OE(1'b1), .DO(core_o_phase[2:0]),
            .IE(1'b0), .DI()
        );
        SUMAFS iopad_core_i_prc_next_wme(.PAD(core_i_prc_next_wme_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(VDD_), .VDDIO(VDDIO_), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(VSS_), .VSSIO(VSSIO_), .PD(1'b0), .PU(1'b0), 
            .OE(1'b0), .DO(1'b0),
            .IE(1'b1), .DI(core_i_prc_next_wme)
        );
        SUMAFS iopad_core_o_prc_act_X(.PAD(core_o_prc_act_X_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(VDD_), .VDDIO(VDDIO_), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(VSS_), .VSSIO(VSSIO_), .PD(1'b0), .PU(1'b0), 
            .OE(1'b1), .DO(core_o_prc_act_X),
            .IE(1'b0), .DI()
        );
        SUMAFS iopad_core_o_prc_del_add_X_ram_q(.PAD(core_o_prc_del_add_X_ram_q_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(VDD_), .VDDIO(VDDIO_), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(VSS_), .VSSIO(VSSIO_), .PD(1'b0), .PU(1'b0), 
            .OE(1'b1), .DO(core_o_prc_del_add_X_ram_q),
            .IE(1'b0), .DI()
        );
        SUMAFS iopad_core_o_prc_wme_X_ram_q[3*`WMU_WL-1 : 0](.PAD(core_o_prc_wme_X_ram_q_pad[3*`WMU_WL-1 : 0]),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(VDD_), .VDDIO(VDDIO_), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(VSS_), .VSSIO(VSSIO_), .PD(1'b0), .PU(1'b0), 
            .OE(1'b1), .DO(core_o_prc_wme_X_ram_q[3*`WMU_WL-1 : 0]),
            .IE(1'b0), .DI()
        );
        SUMAFS iopad_core_i_prc_wme_chng(.PAD(core_i_prc_wme_chng_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(VDD_), .VDDIO(VDDIO_), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(VSS_), .VSSIO(VSSIO_), .PD(1'b0), .PU(1'b0), 
            .OE(1'b0), .DO(1'b0),
            .IE(1'b1), .DI(core_i_prc_wme_chng)
        );
        SUMAFS iopad_core_i_prc_del_add_X_ram_d(.PAD(core_i_prc_del_add_X_ram_d_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(VDD_), .VDDIO(VDDIO_), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(VSS_), .VSSIO(VSSIO_), .PD(1'b0), .PU(1'b0), 
            .OE(1'b0), .DO(1'b0),
            .IE(1'b1), .DI(core_i_prc_del_add_X_ram_d)
        );
        SUMAFS iopad_core_i_prc_wme_X_ram_d[3*`WMU_WL-1 : 0](.PAD(core_i_prc_wme_X_ram_d_pad[3*`WMU_WL-1 : 0]),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(VDD_), .VDDIO(VDDIO_), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(VSS_), .VSSIO(VSSIO_), .PD(1'b0), .PU(1'b0), 
            .OE(1'b0), .DO(1'b0),
            .IE(1'b1), .DI(core_i_prc_wme_X_ram_d[3*`WMU_WL-1 : 0])
        );
        SUMAFS iopad_core_o_prc_new_round(.PAD(core_o_prc_new_round_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(VDD_), .VDDIO(VDDIO_), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(VSS_), .VSSIO(VSSIO_), .PD(1'b0), .PU(1'b0), 
            .OE(1'b1), .DO(core_o_prc_new_round),
            .IE(1'b0), .DI()
        );
        SUMAFS iopad_core_o_new_cycle(.PAD(core_o_new_cycle_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(VDD_), .VDDIO(VDDIO_), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(VSS_), .VSSIO(VSSIO_), .PD(1'b0), .PU(1'b0), 
            .OE(1'b1), .DO(core_o_new_cycle),
            .IE(1'b0), .DI()
        );
        SUMAFS iopad_core_o_prc_ack(.PAD(core_o_prc_ack_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(VDD_), .VDDIO(VDDIO_), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(VSS_), .VSSIO(VSSIO_), .PD(1'b0), .PU(1'b0), 
            .OE(1'b1), .DO(core_o_prc_ack),
            .IE(1'b0), .DI()
        );
        SUMAFS iopad_core_i_sel_done_X_ram_w(.PAD(core_i_sel_done_X_ram_w_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(VDD_), .VDDIO(VDDIO_), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(VSS_), .VSSIO(VSSIO_), .PD(1'b0), .PU(1'b0), 
            .OE(1'b0), .DO(1'b0),
            .IE(1'b1), .DI(core_i_sel_done_X_ram_w)
        );
        SUMAFS iopad_core_i_sel_opr_num_X_ram_a[`OPR_NUM_WL-1:0](.PAD(core_i_sel_opr_num_X_ram_a_pad[`OPR_NUM_WL-1:0]),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(VDD_), .VDDIO(VDDIO_), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(VSS_), .VSSIO(VSSIO_), .PD(1'b0), .PU(1'b0), 
            .OE(1'b0), .DO(1'b0),
            .IE(1'b1), .DI(core_i_sel_opr_num_X_ram_a[`OPR_NUM_WL-1:0])
        );
        SUMAFS iopad_core_o_sel_req(.PAD(core_o_sel_req_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(VDD_), .VDDIO(VDDIO_), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(VSS_), .VSSIO(VSSIO_), .PD(1'b0), .PU(1'b0), 
            .OE(1'b1), .DO(core_o_sel_req),
            .IE(1'b0), .DI()
        );
        SUMAFS iopad_core_i_wme_chng(.PAD(core_i_wme_chng_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(VDD_), .VDDIO(VDDIO_), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(VSS_), .VSSIO(VSSIO_), .PD(1'b0), .PU(1'b0), 
            .OE(1'b0), .DO(1'b0),
            .IE(1'b1), .DI(core_i_wme_chng)
        );
        SUMAFS iopad_core_i_del_add(.PAD(core_i_del_add_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(VDD_), .VDDIO(VDDIO_), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(VSS_), .VSSIO(VSSIO_), .PD(1'b0), .PU(1'b0), 
            .OE(1'b0), .DO(1'b0),
            .IE(1'b1), .DI(core_i_del_add)
        );
        SUMAFS iopad_core_i_wme_X[3*`WMU_WL-1 : 0](.PAD(core_i_wme_X_pad[3*`WMU_WL-1 : 0]),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(VDD_), .VDDIO(VDDIO_), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(VSS_), .VSSIO(VSSIO_), .PD(1'b0), .PU(1'b0), 
            .OE(1'b0), .DO(1'b0),
            .IE(1'b1), .DI(core_i_wme_X[3*`WMU_WL-1 : 0])
        );
        SUMAFS iopad_core_i_input_done(.PAD(core_i_input_done_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(VDD_), .VDDIO(VDDIO_), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(VSS_), .VSSIO(VSSIO_), .PD(1'b0), .PU(1'b0), 
            .OE(1'b0), .DO(1'b0),
            .IE(1'b1), .DI(core_i_input_done)
        );
        SUMAFS iopad_core_o_next_wme_X(.PAD(core_o_next_wme_X_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(VDD_), .VDDIO(VDDIO_), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(VSS_), .VSSIO(VSSIO_), .PD(1'b0), .PU(1'b0), 
            .OE(1'b1), .DO(core_o_next_wme_X),
            .IE(1'b0), .DI()
        );
        SUMAFS iopad_core_i_next_wme(.PAD(core_i_next_wme_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(VDD_), .VDDIO(VDDIO_), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(VSS_), .VSSIO(VSSIO_), .PD(1'b0), .PU(1'b0), 
            .OE(1'b0), .DO(1'b0),
            .IE(1'b1), .DI(core_i_next_wme)
        );
        SUMAFS iopad_core_o_wme[3*`WMU_WL-1 : 0](.PAD(core_o_wme_pad[3*`WMU_WL-1 : 0]),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(VDD_), .VDDIO(VDDIO_), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(VSS_), .VSSIO(VSSIO_), .PD(1'b0), .PU(1'b0), 
            .OE(1'b1), .DO(core_o_wme[3*`WMU_WL-1 : 0]),
            .IE(1'b0), .DI()
        );
        SUMAFS iopad_core_o_max_wm_addr[`WME_ADDR_WIDTH-1 : 0](.PAD(core_o_max_wm_addr_pad[`WME_ADDR_WIDTH-1 : 0]),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(VDD_), .VDDIO(VDDIO_), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(VSS_), .VSSIO(VSSIO_), .PD(1'b0), .PU(1'b0), 
            .OE(1'b1), .DO(core_o_max_wm_addr[`WME_ADDR_WIDTH-1 : 0]),
            .IE(1'b0), .DI()
        );
        SVDDFS    u_VDD[PG_NUM-1 : 0]   (.VDD(VDD[PG_NUM-1 : 0]),     .VSS(VSS[PG_NUM-1 : 0]));
        SVDDIOFS  u_VDDIO[PG_NUM-1 : 0] (.VDDIO(VDDIO[PG_NUM-1 : 0]), .VSSIO(VSSIO[PG_NUM-1 : 0]));
        SVSSFS    u_VSS[PG_NUM-1 : 0]   (.VDDIO(VDDIO[PG_NUM-1 : 0]), .VSS(VSS[PG_NUM-1 : 0]), .VSSIO(VSSIO[PG_NUM-1 : 0]));
        SVSSIOFS  u_VSSIO[PG_NUM-1 : 0] (.VDD(VDD[PG_NUM-1 : 0]),     .VSS(VSS[PG_NUM-1 : 0]), .VSSIO(VSSIO[PG_NUM-1 : 0]));
        SCORNERFS iopad_corner_ur (.VDDIO(VDDIO_), .VSSIO(VSSIO_), .VSS(VSS_));
        SCORNERFS iopad_corner_ul (.VDDIO(VDDIO_), .VSSIO(VSSIO_), .VSS(VSS_));
        SCORNERFS iopad_corner_ll (.VDDIO(VDDIO_), .VSSIO(VSSIO_), .VSS(VSS_));
        SCORNERFS iopad_corner_lr (.VDDIO(VDDIO_), .VSSIO(VSSIO_), .VSS(VSS_));
        SUMAFS iopad_i_clk(.PAD(i_clk_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(VDD_), .VDDIO(VDDIO_), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(VSS_), .VSSIO(VSSIO_), .PD(1'b0), .PU(1'b0), 
            .OE(1'b0), .DO(1'b0),
            .IE(1'b1), .DI(i_clk)
        );
        SUMAFS iopad_i_rstn(.PAD(i_rstn_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(VDD_), .VDDIO(VDDIO_), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(VSS_), .VSSIO(VSSIO_), .PD(1'b0), .PU(1'b0), 
            .OE(1'b0), .DO(1'b0),
            .IE(1'b1), .DI(i_rstn)
        );
        SUMAFS iopad_i_mode[1:0](.PAD(i_mode_pad[1:0]),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(VDD_), .VDDIO(VDDIO_), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(VSS_), .VSSIO(VSSIO_), .PD(1'b0), .PU(1'b0), 
            .OE(1'b0), .DO(1'b0),
            .IE(1'b1), .DI(i_mode[1:0])
        );
        SUMAFS iopad_o_clk(.PAD(o_clk_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(VDD_), .VDDIO(VDDIO_), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(VSS_), .VSSIO(VSSIO_), .PD(1'b0), .PU(1'b0), 
            .OE(1'b1), .DO(o_clk),
            .IE(1'b0), .DI()
        );
        // SUMAFS iopad_XXX(.PAD(XXX_pad),
        //     .IDDQ(1'b0), .PIN1(1'b0), .VDD(VDD_), .VDDIO(VDDIO_), .SMT(1'b0),
        //     .PORE(PORE), .PIN2(1'b0), .VSS(VSS_), .VSSIO(VSSIO_), .PD(1'b0), .PU(1'b0), 
        //     .OE(1'b10), .DO(XXX),
        //     .IE(1'b10), .DI(XXX)
        // );
        SPOC u_SPOC(.PORE(PORE), .VDD(VDD_), .VDDIO(VDDIO_), .VSS(VSS_));
    `else
        SUMAFS iopad_core_i_rule_init(.PAD(core_i_rule_init_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(), .VDDIO(), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(), .VSSIO(), .PD(1'b0), .PU(1'b0), 
            .OE(1'b0), .DO(1'b0),
            .IE(1'b1), .DI(core_i_rule_init)
        );
        SUMAFS iopad_core_o_phase[2:0](.PAD(core_o_phase_pad[2:0]),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(), .VDDIO(), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(), .VSSIO(), .PD(1'b0), .PU(1'b0), 
            .OE(1'b1), .DO(core_o_phase[2:0]),
            .IE(1'b0), .DI()
        );
        SUMAFS iopad_core_i_prc_next_wme(.PAD(core_i_prc_next_wme_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(), .VDDIO(), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(), .VSSIO(), .PD(1'b0), .PU(1'b0), 
            .OE(1'b0), .DO(1'b0),
            .IE(1'b1), .DI(core_i_prc_next_wme)
        );
        SUMAFS iopad_core_o_prc_act_X(.PAD(core_o_prc_act_X_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(), .VDDIO(), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(), .VSSIO(), .PD(1'b0), .PU(1'b0), 
            .OE(1'b1), .DO(core_o_prc_act_X),
            .IE(1'b0), .DI()
        );
        SUMAFS iopad_core_o_prc_del_add_X_ram_q(.PAD(core_o_prc_del_add_X_ram_q_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(), .VDDIO(), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(), .VSSIO(), .PD(1'b0), .PU(1'b0), 
            .OE(1'b1), .DO(core_o_prc_del_add_X_ram_q),
            .IE(1'b0), .DI()
        );
        SUMAFS iopad_core_o_prc_wme_X_ram_q[3*`WMU_WL-1 : 0](.PAD(core_o_prc_wme_X_ram_q_pad[3*`WMU_WL-1 : 0]),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(), .VDDIO(), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(), .VSSIO(), .PD(1'b0), .PU(1'b0), 
            .OE(1'b1), .DO(core_o_prc_wme_X_ram_q[3*`WMU_WL-1 : 0]),
            .IE(1'b0), .DI()
        );
        SUMAFS iopad_core_i_prc_wme_chng(.PAD(core_i_prc_wme_chng_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(), .VDDIO(), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(), .VSSIO(), .PD(1'b0), .PU(1'b0), 
            .OE(1'b0), .DO(1'b0),
            .IE(1'b1), .DI(core_i_prc_wme_chng)
        );
        SUMAFS iopad_core_i_prc_del_add_X_ram_d(.PAD(core_i_prc_del_add_X_ram_d_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(), .VDDIO(), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(), .VSSIO(), .PD(1'b0), .PU(1'b0), 
            .OE(1'b0), .DO(1'b0),
            .IE(1'b1), .DI(core_i_prc_del_add_X_ram_d)
        );
        SUMAFS iopad_core_i_prc_wme_X_ram_d[3*`WMU_WL-1 : 0](.PAD(core_i_prc_wme_X_ram_d_pad[3*`WMU_WL-1 : 0]),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(), .VDDIO(), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(), .VSSIO(), .PD(1'b0), .PU(1'b0), 
            .OE(1'b0), .DO(1'b0),
            .IE(1'b1), .DI(core_i_prc_wme_X_ram_d[3*`WMU_WL-1 : 0])
        );
        SUMAFS iopad_core_o_prc_new_round(.PAD(core_o_prc_new_round_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(), .VDDIO(), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(), .VSSIO(), .PD(1'b0), .PU(1'b0), 
            .OE(1'b1), .DO(core_o_prc_new_round),
            .IE(1'b0), .DI()
        );
        SUMAFS iopad_core_o_new_cycle(.PAD(core_o_new_cycle_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(), .VDDIO(), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(), .VSSIO(), .PD(1'b0), .PU(1'b0), 
            .OE(1'b1), .DO(core_o_new_cycle),
            .IE(1'b0), .DI()
        );
        SUMAFS iopad_core_o_prc_ack(.PAD(core_o_prc_ack_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(), .VDDIO(), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(), .VSSIO(), .PD(1'b0), .PU(1'b0), 
            .OE(1'b1), .DO(core_o_prc_ack),
            .IE(1'b0), .DI()
        );
        SUMAFS iopad_core_i_sel_done_X_ram_w(.PAD(core_i_sel_done_X_ram_w_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(), .VDDIO(), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(), .VSSIO(), .PD(1'b0), .PU(1'b0), 
            .OE(1'b0), .DO(1'b0),
            .IE(1'b1), .DI(core_i_sel_done_X_ram_w)
        );
        SUMAFS iopad_core_i_sel_opr_num_X_ram_a[`OPR_NUM_WL-1:0](.PAD(core_i_sel_opr_num_X_ram_a_pad[`OPR_NUM_WL-1:0]),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(), .VDDIO(), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(), .VSSIO(), .PD(1'b0), .PU(1'b0), 
            .OE(1'b0), .DO(1'b0),
            .IE(1'b1), .DI(core_i_sel_opr_num_X_ram_a[`OPR_NUM_WL-1:0])
        );
        SUMAFS iopad_core_o_sel_req(.PAD(core_o_sel_req_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(), .VDDIO(), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(), .VSSIO(), .PD(1'b0), .PU(1'b0), 
            .OE(1'b1), .DO(core_o_sel_req),
            .IE(1'b0), .DI()
        );
        SUMAFS iopad_core_i_wme_chng(.PAD(core_i_wme_chng_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(), .VDDIO(), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(), .VSSIO(), .PD(1'b0), .PU(1'b0), 
            .OE(1'b0), .DO(1'b0),
            .IE(1'b1), .DI(core_i_wme_chng)
        );
        SUMAFS iopad_core_i_del_add(.PAD(core_i_del_add_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(), .VDDIO(), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(), .VSSIO(), .PD(1'b0), .PU(1'b0), 
            .OE(1'b0), .DO(1'b0),
            .IE(1'b1), .DI(core_i_del_add)
        );
        SUMAFS iopad_core_i_wme_X[3*`WMU_WL-1 : 0](.PAD(core_i_wme_X_pad[3*`WMU_WL-1 : 0]),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(), .VDDIO(), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(), .VSSIO(), .PD(1'b0), .PU(1'b0), 
            .OE(1'b0), .DO(1'b0),
            .IE(1'b1), .DI(core_i_wme_X[3*`WMU_WL-1 : 0])
        );
        SUMAFS iopad_core_i_input_done(.PAD(core_i_input_done_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(), .VDDIO(), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(), .VSSIO(), .PD(1'b0), .PU(1'b0), 
            .OE(1'b0), .DO(1'b0),
            .IE(1'b1), .DI(core_i_input_done)
        );
        SUMAFS iopad_core_o_next_wme_X(.PAD(core_o_next_wme_X_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(), .VDDIO(), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(), .VSSIO(), .PD(1'b0), .PU(1'b0), 
            .OE(1'b1), .DO(core_o_next_wme_X),
            .IE(1'b0), .DI()
        );
        SUMAFS iopad_core_i_next_wme(.PAD(core_i_next_wme_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(), .VDDIO(), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(), .VSSIO(), .PD(1'b0), .PU(1'b0), 
            .OE(1'b0), .DO(1'b0),
            .IE(1'b1), .DI(core_i_next_wme)
        );
        SUMAFS iopad_core_o_wme[3*`WMU_WL-1 : 0](.PAD(core_o_wme_pad[3*`WMU_WL-1 : 0]),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(), .VDDIO(), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(), .VSSIO(), .PD(1'b0), .PU(1'b0), 
            .OE(1'b1), .DO(core_o_wme[3*`WMU_WL-1 : 0]),
            .IE(1'b0), .DI()
        );
        SUMAFS iopad_core_o_max_wm_addr[`WME_ADDR_WIDTH-1 : 0](.PAD(core_o_max_wm_addr_pad[`WME_ADDR_WIDTH-1 : 0]),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(), .VDDIO(), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(), .VSSIO(), .PD(1'b0), .PU(1'b0), 
            .OE(1'b1), .DO(core_o_max_wm_addr[`WME_ADDR_WIDTH-1 : 0]),
            .IE(1'b0), .DI()
        );
        SVDDFS    iopad_VDD[PG_NUM-1 : 0]   (.VDD(),   .VSS());
        SVDDIOFS  iopad_VDDIO[PG_NUM-1 : 0] (.VDDIO(), .VSSIO());
        SVSSFS    iopad_VSS[PG_NUM-1 : 0]   (.VDDIO(), .VSS(), .VSSIO());
        SVSSIOFS  iopad_VSSIO[PG_NUM-1 : 0] (.VDD(),   .VSS(), .VSSIO());
        SCORNERFS iopad_corner_ur (.VDDIO(), .VSSIO(), .VSS());
        SCORNERFS iopad_corner_ul (.VDDIO(), .VSSIO(), .VSS());
        SCORNERFS iopad_corner_ll (.VDDIO(), .VSSIO(), .VSS());
        SCORNERFS iopad_corner_lr (.VDDIO(), .VSSIO(), .VSS());
        SUMAFS iopad_i_clk(.PAD(i_clk_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(), .VDDIO(), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(), .VSSIO(), .PD(1'b0), .PU(1'b0), 
            .OE(1'b0), .DO(1'b0),
            .IE(1'b1), .DI(i_clk)
        );
        SUMAFS iopad_i_rstn(.PAD(i_rstn_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(), .VDDIO(), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(), .VSSIO(), .PD(1'b0), .PU(1'b0), 
            .OE(1'b0), .DO(1'b0),
            .IE(1'b1), .DI(i_rstn)
        );
        SUMAFS iopad_i_mode[1:0](.PAD(i_mode_pad[1:0]),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(), .VDDIO(), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(), .VSSIO(), .PD(1'b0), .PU(1'b0), 
            .OE(1'b0), .DO(1'b0),
            .IE(1'b1), .DI(i_mode[1:0])
        );
        SUMAFS iopad_o_clk(.PAD(o_clk_pad),
            .IDDQ(1'b0), .PIN1(1'b0), .VDD(), .VDDIO(), .SMT(1'b0),
            .PORE(PORE), .PIN2(1'b0), .VSS(), .VSSIO(), .PD(1'b0), .PU(1'b0), 
            .OE(1'b1), .DO(o_clk),
            .IE(1'b0), .DI()
        );
        // SUMAFS iopad_XXX(.PAD(XXX_pad),
        //     .IDDQ(1'b0), .PIN1(1'b0), .VDD(), .VDDIO(), .SMT(1'b0),
        //     .PORE(PORE), .PIN2(1'b0), .VSS(), .VSSIO(), .PD(1'b0), .PU(1'b0), 
        //     .OE(1'b10), .DO(XXX),
        //     .IE(1'b10), .DI(XXX)
        // );
        SPOC iopad_SPOC(.PORE(PORE), .VDD(), .VDDIO(), .VSS());
    `endif
    Chip_Top #(.BUF_ADDR_WIDTH(BUF_ADDR_WIDTH)
     `ifdef PM
              ,.RULE_NUM(RULE_NUM),   .LOG2_RULE_NUM(LOG2_RULE_NUM),
               .COND_NUM(COND_NUM),   .LOG2_COND_NUM(LOG2_COND_NUM),
               .TOKEN_NUM(TOKEN_NUM), .LOG2_TOKEN_NUM(LOG2_TOKEN_NUM),
               .ACT_NUM(ACT_NUM),     .LOG2_ACT_NUM(LOG2_ACT_NUM),
               .AMEM_ADDR_WIDTH(AMEM_ADDR_WIDTH)
     `endif
     ) u_Chip_Top(
    // Chip_Top u_Chip_Top(
        .core_i_rule_init           ( core_i_rule_init ),
        .core_o_phase               ( core_o_phase[2:0] ),
        .core_i_prc_next_wme        ( core_i_prc_next_wme ),
        .core_o_prc_act_X           ( core_o_prc_act_X ),
        .core_o_prc_del_add_X_ram_q ( core_o_prc_del_add_X_ram_q ),
        .core_o_prc_wme_X_ram_q     ( core_o_prc_wme_X_ram_q[3*`WMU_WL-1 : 0] ),
        .core_i_prc_wme_chng        ( core_i_prc_wme_chng ),
        .core_i_prc_del_add_X_ram_d ( core_i_prc_del_add_X_ram_d ),
        .core_i_prc_wme_X_ram_d     ( core_i_prc_wme_X_ram_d[3*`WMU_WL-1 : 0] ),
        .core_o_prc_new_round       ( core_o_prc_new_round ),
        .core_o_new_cycle           ( core_o_new_cycle ),
        .core_o_prc_ack             ( core_o_prc_ack ),
        .core_i_sel_done_X_ram_w    ( core_i_sel_done_X_ram_w ),
        .core_i_sel_opr_num_X_ram_a ( core_i_sel_opr_num_X_ram_a[`OPR_NUM_WL-1:0] ),
        .core_o_sel_req             ( core_o_sel_req ),
        .core_i_wme_chng            ( core_i_wme_chng ),
        .core_i_del_add             ( core_i_del_add ),
        .core_i_wme_X               ( core_i_wme_X[3*`WMU_WL-1 : 0] ),
        .core_i_input_done          ( core_i_input_done ),
        .core_o_next_wme_X          ( core_o_next_wme_X ),
        .core_i_next_wme            ( core_i_next_wme ),
        .core_o_wme                 ( core_o_wme[3*`WMU_WL-1 : 0] ),
        .core_o_max_wm_addr         ( core_o_max_wm_addr[`WME_ADDR_WIDTH-1 : 0] ),
        .i_clk  ( i_clk ),
        .i_rstn ( i_rstn ),
        .i_mode ( i_mode[1:0] ),
        .o_clk  ( o_clk )
    );

endmodule