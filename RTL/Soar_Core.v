`timescale 10ps/1ps
`include "global_param.v"

module Soar_Core #(parameter BUF_ADDR_WIDTH = 8) (
    input                          i_clk,
    input                          i_rstn,

    // for rule initialization
    input                          i_rule_init,     // write rules

    // for WME Buffer to inform Rete about the change of WME
    input                          i_prc_next_wme,  // whether next change of wme can be fed into the rete net
    output                         o_prc_act,       // whether an activation of alpha node is needed
    output                         o_prc_del_add,   // delete or add a WME
    output  [3*`WMU_WL-1 : 0]      o_prc_wme,       // the newly added/deleted WME

    // for Action Moduel to inform WME Buffer about the change of WME
    input                          i_prc_wme_chng,  // one WME has been added/deleted
    input                          i_prc_del_add,   // delete or add a WME
    input  [3*`WMU_WL-1 : 0]       i_prc_wme,       // the newly added/deleted WME
    output                         o_prc_new_round, // if a rule instantiation is retracted in the same round of buffer feed when it is fired, even apply rule should retract
    output                         o_new_cycle,     // if a rule instantiation is retracted in the same round of buffer feed when it is fired, even apply rule should retract
    output                         o_prc_ack,       // whether this WME has been buffered

    // for Decision Phase
    input                          i_sel_done,      // if it is '1', then i_sel_opr_index is valid
    input  [`OPR_NUM_WL-1 : 0]     i_sel_opr_num,   // external selection
    output                         o_sel_req,       // request external to select one operator
    output [2:0]                   o_phase,         // phase of top module

    // for Input Phase: external sensor send change of WME
    input                          i_wme_chng,      // one WME has been added/deleted
    input                          i_del_add,       // delete or add a WME
    input  [3*`WMU_WL-1 : 0]       i_wme,           // the newly added/deleted WME
    input                          i_input_done,    // all WMEs has been input
    output                         o_next_wme,      // tell sensor that this WME has been buffered by Soar_Input

    // for Output Phase: Soar_Output tell external motor about change of WME
    input                          i_next_wme,      // whether this WME has been buffered by external motor
    output [3*`WMU_WL-1 : 0]       o_wme,           // the WME who needs to be output

    // for state monitor to read WME
    output [`WME_ADDR_WIDTH-1 : 0] o_max_wm_addr,   // Working_Memory cells are all empty beyond this address

    // for external RAM (Working Memory)
    output                         wm_i_wrn,
    output [`WME_ADDR_WIDTH-1 : 0] wm_i_addr,
    output [3*`WMU_WL-1 : 0]       wm_i_wme,
    input  [3*`WMU_WL-1 : 0]       wm_o_wme,

    // for external RAM (MWE Buffer)
    output                         buf_ram_i_wrn,
    output [BUF_ADDR_WIDTH-1 : 0]  buf_ram_i_addr,
    output [3*`WMU_WL : 0]         buf_ram_i_data,
    input  [3*`WMU_WL : 0]         buf_ram_o_data
    );

    localparam INIT = 3'd0, INPUT = 3'd1, ELA1 = 3'd2, DECI = 3'd3, ELA2 = 3'd4, APPL = 3'd5, OUTPUT = 3'd6;
    wire [2:0] phase;

    // Soar_Phase_Ctrl ports
        wire phc_i_next_phase;
        wire phc_i_prev_phase;
        wire phc_o_new_cycle;
        wire [2:0] phc_o_phase;
    // Soar_Init ports
        wire init_i_ena;
        wire init_i_ack;
        wire init_o_wme_chng;
        wire init_o_del_add;
        wire [3*`WMU_WL-1 : 0] init_o_wme;
        wire [3*`WMU_WL-1 : 0] init_i_wm_data;
        wire init_o_wm_wrn;
        wire [`WME_ADDR_WIDTH-1 : 0] init_o_wm_addr;
        wire [3*`WMU_WL-1 : 0] init_o_wm_wme;
        wire init_o_done;
    // Soar_Input ports
        wire in_i_ena;
        wire in_i_wme_chng;
        wire in_i_del_add;
        wire [3*`WMU_WL-1 : 0] in_i_wme;
        wire in_i_input_done;
        wire in_o_next_wme;
        wire in_i_ack;
        wire in_o_wme_chng;
        wire in_o_del_add;
        wire [3*`WMU_WL-1 : 0] in_o_wme;
        wire in_o_done;
    // Soar_Decision ports
        wire deci_i_ena;
        wire deci_i_sel_done;
        wire [`OPR_NUM_WL - 1 : 0] deci_i_sel_opr_num;
        wire deci_o_sel_req;
        wire [`WME_ADDR_WIDTH - 1 : 0] deci_i_max_wm_addr;
        wire [3*`WMU_WL-1 : 0] deci_i_wm_wme;
        wire [`WME_ADDR_WIDTH - 1 : 0] deci_o_wm_addr;
        wire deci_o_wm_wrn;
        wire [3*`WMU_WL-1 : 0] deci_o_wm_wme;
        wire deci_i_ack;
        wire deci_o_wme_chng;
        wire deci_o_del_add;
        wire [3*`WMU_WL-1 : 0] deci_o_wme;
        wire [`WMU_WL - 1 : 0] deci_o_sel_opr_name;
        wire deci_o_done;
    // Soar_Output ports
        wire out_i_ena;
        wire [3*`WMU_WL-1 : 0] out_i_wm_wme;
        wire [`WME_ADDR_WIDTH-1 : 0] out_o_wm_addr;
        wire out_o_wm_wrn;
        wire [3*`WMU_WL-1 : 0] out_o_wm_wme;
        wire out_i_next_wme;
        wire [3*`WMU_WL-1 : 0] out_o_wme;
        wire out_o_done;
    // WME_Chng_Buf ports
        wire [2:0] buf_i_phase;
        wire buf_i_act_wme_chng;
        wire buf_i_act_del_add;
        wire [3*`WMU_WL-1 : 0] buf_i_act_chng_wme;
        wire buf_o_new_round;
        wire buf_o_act_ack;
        wire buf_i_soar_wme_chng;
        wire buf_i_soar_del_add;
        wire [3*`WMU_WL-1 : 0] buf_i_soar_chng_wme;
        wire buf_o_soar_ack;
        wire buf_i_next_wme;
        wire buf_o_act;
        wire buf_o_del_add;
        wire [3*`WMU_WL-1 : 0] buf_o_chng_wme;
        wire [3*`WMU_WL-1 : 0] buf_i_wm_wme;
        wire buf_o_wm_wrn;
        wire [`WME_ADDR_WIDTH-1 : 0] buf_o_wm_addr;
        wire [3*`WMU_WL-1 : 0] buf_o_wm_wme;
        wire [`WME_ADDR_WIDTH-1 : 0] buf_o_max_wm_addr;
        wire buf_o_next_ph;
        wire buf_o_prev_ph;
        wire buf_o_buf_wrn;
        wire [BUF_ADDR_WIDTH-1:0] buf_o_buf_addr;
        wire [3*`WMU_WL:0] buf_o_buf_data;
        wire [3*`WMU_WL:0] buf_i_buf_data;

    // connect ports for Soar_Core and all sub modules
        // Soar_Core outputs
            assign o_prc_act = buf_o_act;
            assign o_prc_del_add = buf_o_del_add;
            assign o_prc_wme = buf_o_chng_wme;
            assign o_prc_new_round = buf_o_new_round;
            assign o_new_cycle = phc_o_new_cycle;
            assign o_prc_ack = buf_o_act_ack;
            assign o_sel_req = deci_o_sel_req;
            assign o_phase = phase;
            assign o_next_wme = (phase == INPUT) & in_o_next_wme;
            assign o_wme = (phase == OUTPUT) ? out_o_wme : {(3*`WMU_WL){1'b0}};
            assign o_max_wm_addr = buf_o_max_wm_addr;
        // Soar_Phase_Ctrl
            assign phc_i_next_phase = (phase == INIT)   ? init_o_done & ~i_rule_init :
                                      (phase == INPUT)  ? in_o_done     :
                                      (phase == ELA1)   ? buf_o_next_ph :
                                      (phase == DECI)   ? deci_o_done   :
                                      (phase == ELA2)   ? buf_o_next_ph :
                                      (phase == APPL)   ? buf_o_next_ph :
                                      (phase == OUTPUT) ? out_o_done    : 1'b0;
            assign phc_i_prev_phase = (phase == APPL)   ? buf_o_prev_ph : 1'b0;
            assign phase = phc_o_phase;
        // Soar_Init
            assign init_i_ena = (phase == INIT);
            assign init_i_ack = buf_o_soar_ack;
            assign init_i_wm_data = wm_o_wme;
        // Soar_Input
            assign in_i_ena = (phase == INPUT);
            assign in_i_wme_chng = i_wme_chng;
            assign in_i_del_add = i_del_add;
            assign in_i_wme = i_wme;
            assign in_i_input_done = i_input_done;
            assign in_i_ack = buf_o_soar_ack;
        // Soar_Output
            assign out_i_ena = (phase == OUTPUT);
            assign out_i_wm_wme = wm_o_wme;
            assign out_i_next_wme = i_next_wme;
        // Soar_Decision
            assign deci_i_ena = (phase == DECI);
            assign deci_i_sel_done = i_sel_done;
            assign deci_i_sel_opr_num = i_sel_opr_num;
            assign deci_i_max_wm_addr = buf_o_max_wm_addr;
            assign deci_i_wm_wme = wm_o_wme;
            assign deci_i_ack = buf_o_soar_ack;
        // WME_Buf_Ctrl
            assign buf_i_phase = phase;
            assign buf_i_act_wme_chng = i_prc_wme_chng;
            assign buf_i_act_del_add = i_prc_del_add;
            assign buf_i_act_chng_wme = i_prc_wme;
            assign buf_i_soar_wme_chng = (phase == INIT)  ? init_o_wme_chng :
                                         (phase == INPUT) ? in_o_wme_chng :
                                         (phase == DECI)  ? deci_o_wme_chng :
                                          1'b0;
            assign buf_i_soar_del_add = (phase == INIT)  ? init_o_del_add :
                                        (phase == INPUT) ? in_o_del_add :
                                        (phase == DECI)  ? deci_o_del_add :
                                         1'b0;
            assign buf_i_soar_chng_wme = (phase == INIT)  ? init_o_wme :
                                         (phase == INPUT) ? in_o_wme :
                                         (phase == DECI)  ? deci_o_wme :
                                         {(3*`WMU_WL){1'b0}};
            assign buf_i_next_wme = i_prc_next_wme;
            assign buf_i_wm_wme   = wm_o_wme;
            assign buf_i_buf_data = buf_ram_o_data;
        // Working Memory RAM
            assign wm_i_wrn = (phase == INIT)   ? init_o_wm_wrn :
                              (phase == OUTPUT) ? out_o_wm_wrn :
                              (phase == DECI)   ? deci_o_wm_wrn :
                              buf_o_wm_wrn;
            assign wm_i_addr = (phase == INIT)   ? init_o_wm_addr :
                               (phase == OUTPUT) ? out_o_wm_addr :
                               (phase == DECI)   ? deci_o_wm_addr :
                               buf_o_wm_addr;
            assign wm_i_wme = (phase == INIT)   ? init_o_wm_wme :
                              (phase == OUTPUT) ? out_o_wm_wme :
                              (phase == DECI)   ? deci_o_wm_wme :
                              buf_o_wm_wme;
        // WME Buffer RAM
            assign buf_ram_i_wrn  = buf_o_buf_wrn;
            assign buf_ram_i_addr = buf_o_buf_addr;
            assign buf_ram_i_data = buf_o_buf_data;

    Soar_Phase_Ctrl u_Soar_Phase_Ctrl(
        .i_clk        ( i_clk ),
        .i_rstn       ( i_rstn ),
        .i_next_phase ( phc_i_next_phase ),
        .i_prev_phase ( phc_i_prev_phase ),
        .o_new_cycle  ( phc_o_new_cycle ),
        .o_phase      ( phc_o_phase[2:0] )
    );
    Soar_Init u_Soar_Init(
        .i_clk      ( i_clk ),
        .i_rstn     ( i_rstn ),
        .i_ena      ( init_i_ena ),
        .i_ack      ( init_i_ack ),
        .o_wme_chng ( init_o_wme_chng ),
        .o_del_add  ( init_o_del_add ),
        .o_wme      ( init_o_wme[3*`WMU_WL-1 : 0] ),
        .i_wm_data  ( init_i_wm_data[3*`WMU_WL-1 : 0] ),
        .o_wm_wrn   ( init_o_wm_wrn ),
        .o_wm_addr  ( init_o_wm_addr[`WME_ADDR_WIDTH-1 : 0] ),
        .o_wm_wme   ( init_o_wm_wme[3*`WMU_WL-1 : 0] ),
        .o_done     ( init_o_done )
    );
    Soar_Input u_Soar_Input(
    	.i_clk        ( i_clk ),
        .i_rstn       ( i_rstn ),
        .i_ena        ( in_i_ena ),
        .i_wme_chng   ( in_i_wme_chng ),
        .i_del_add    ( in_i_del_add ),
        .i_wme        ( in_i_wme[3*`WMU_WL-1 : 0] ),
        .i_input_done ( in_i_input_done ),
        .o_next_wme   ( in_o_next_wme ),
        .i_ack        ( in_i_ack ),
        .o_wme_chng   ( in_o_wme_chng ),
        .o_del_add    ( in_o_del_add ),
        .o_wme        ( in_o_wme[3*`WMU_WL-1 : 0] ),
        .o_done       ( in_o_done )
    );
    Soar_Output u_Soar_Output(
    	.i_clk      ( i_clk ),
        .i_rstn     ( i_rstn ),
        .i_ena      ( out_i_ena ),
        .i_wm_wme   ( out_i_wm_wme[3*`WMU_WL-1 : 0] ),
        .o_wm_addr  ( out_o_wm_addr[`WME_ADDR_WIDTH-1 : 0] ),
        .o_wm_wrn   ( out_o_wm_wrn ),
        .o_wm_wme   ( out_o_wm_wme[3*`WMU_WL-1 : 0] ),
        .i_next_wme ( out_i_next_wme ),
        .o_wme      ( out_o_wme[3*`WMU_WL-1 : 0] ),
        .o_done     ( out_o_done )
    );
    Soar_Decision u_Soar_Decision(
        .i_clk           ( i_clk ),
        .i_rstn          ( i_rstn ),
        .i_ena           ( deci_i_ena ),
        .i_sel_done      ( deci_i_sel_done ),
        .i_sel_opr_num   ( deci_i_sel_opr_num[`OPR_NUM_WL - 1 : 0] ),
        .o_sel_req       ( deci_o_sel_req ),
        .i_max_wm_addr   ( deci_i_max_wm_addr[`WME_ADDR_WIDTH - 1 : 0] ),
        .i_wm_wme        ( deci_i_wm_wme[3*`WMU_WL-1 : 0] ),
        .o_wm_addr       ( deci_o_wm_addr[`WME_ADDR_WIDTH - 1 : 0] ),
        .o_wm_wrn        ( deci_o_wm_wrn ),
        .o_wm_wme        ( deci_o_wm_wme[3*`WMU_WL-1 : 0] ),
        .i_ack           ( deci_i_ack ),
        .o_wme_chng      ( deci_o_wme_chng ),
        .o_del_add       ( deci_o_del_add ),
        .o_wme           ( deci_o_wme[3*`WMU_WL-1 : 0] ),
        .o_done          ( deci_o_done )
    );
    WME_Buf_Ctrl #(.BUF_ADDR_WIDTH(BUF_ADDR_WIDTH)) u_WME_Buf_Ctrl(
    	.i_clk           ( i_clk ),
        .i_rstn          ( i_rstn ),
        .i_phase         ( buf_i_phase[2:0] ),
        .i_act_wme_chng  ( buf_i_act_wme_chng ),
        .i_act_del_add   ( buf_i_act_del_add ),
        .i_act_chng_wme  ( buf_i_act_chng_wme[3*`WMU_WL-1 : 0] ),
        .o_new_round     ( buf_o_new_round ),
        .o_act_ack       ( buf_o_act_ack ),
        .i_soar_wme_chng ( buf_i_soar_wme_chng ),
        .i_soar_del_add  ( buf_i_soar_del_add ),
        .i_soar_chng_wme ( buf_i_soar_chng_wme[3*`WMU_WL-1 : 0] ),
        .o_soar_ack      ( buf_o_soar_ack ),
        .i_next_wme      ( buf_i_next_wme ),
        .o_act           ( buf_o_act ),
        .o_del_add       ( buf_o_del_add ),
        .o_chng_wme      ( buf_o_chng_wme[3*`WMU_WL-1 : 0] ),
        .i_wm_wme        ( buf_i_wm_wme[3*`WMU_WL-1 : 0] ),
        .o_wm_wrn        ( buf_o_wm_wrn ),
        .o_wm_addr       ( buf_o_wm_addr[`WME_ADDR_WIDTH-1 : 0] ),
        .o_wm_wme        ( buf_o_wm_wme[3*`WMU_WL-1 : 0] ),
        .o_max_wm_addr   ( buf_o_max_wm_addr[`WME_ADDR_WIDTH-1 : 0] ),
        .o_next_ph       ( buf_o_next_ph ),
        .o_prev_ph       ( buf_o_prev_ph ),
        .buf_ram_i_wrn   ( buf_o_buf_wrn ),
        .buf_ram_i_addr  ( buf_o_buf_addr[BUF_ADDR_WIDTH-1:0] ),
        .buf_ram_i_data  ( buf_o_buf_data[3*`WMU_WL:0] ),
        .buf_ram_o_data  ( buf_i_buf_data[3*`WMU_WL:0] )
    );

endmodule
