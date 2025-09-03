`timescale 10ps/1ps
`include "global_param.v"

module Soar_Decision(
    input i_clk,
    input i_rstn,
    input i_ena,

    // for operator selection
    input i_sel_done,   // if it is '1', then i_wme is valid
    input [`OPR_NUM_WL-1 : 0] i_sel_opr_num,  // external selection
    output o_sel_req,

    // for Working Memory RAM
    input [`WME_ADDR_WIDTH-1 : 0] i_max_wm_addr,    // Working_Memory cells are all empty beyond this address
    input [3*`WMU_WL-1 : 0] i_wm_wme,
    output [`WME_ADDR_WIDTH - 1 : 0] o_wm_addr,
    output o_wm_wrn,
    output [3*`WMU_WL-1 : 0] o_wm_wme,

    // for Soar_Decision to tell WME_Buffer the change of WME
    input i_ack,  // whether this WME has been buffered by WME_Buffer
    output o_wme_chng,    // one WME has been added/deleted
    output o_del_add,     // delete or add a WME
    output [3*`WMU_WL-1 : 0] o_wme,   // the newly added/deleted WME

    output o_done   // Decision phase is finished
    );

    // decompose i_wm_wme and o_wme
    wire [`WMU_WL - 1 : 0] i_wm_ide, i_wm_att, i_wm_val;
    wire [`WMU_WL - 1 : 0] o_ide, o_att, o_val;
    assign {i_wm_ide, i_wm_att, i_wm_val} = i_wm_wme;
    assign o_wme = {o_ide, o_att, o_val};

    // record i_sel_done, i_sel_opr_num
    reg sel_done;
    reg [`OPR_NUM_WL-1 : 0] sel_opr_num;
    always @(posedge i_clk) begin
        if (~i_rstn | ~i_ena) begin
            sel_done <= 1'b0;
            sel_opr_num <= {`OPR_NUM_WL{1'b0}};
        end else if (i_sel_done) begin
            sel_done <= 1'b1;
            sel_opr_num <= i_sel_opr_num;
        end
    end

    // set o_sel_req
    // always @(posedge i_clk or posedge i_ena) begin
    //     if (~i_rstn | i_sel_done) begin
    //         o_sel_req <= 1'b0;
    //     end else if (i_ena) begin
    //         o_sel_req <= 1'b1;
    //     end
    // end
    assign o_sel_req = i_ena;

    assign o_wm_addr = {`WME_ADDR_WIDTH{1'b0}};
    assign o_wm_wrn = 1'b1;
    assign o_wm_wme = {(3*`WMU_WL){1'b0}};

    assign o_wme_chng = sel_done;
    assign o_del_add = 1'b1;
    assign o_ide = {`WMU_FLAG_STA, `WMU_CODE_STA_S1};
    assign o_att = {`WMU_FLAG_ATT, `WMU_CODE_ATT_OPR};
    assign o_val = {`WMU_FLAG_OPR, 1'b1, sel_opr_num};

    assign o_done = o_wme_chng & i_ack;

endmodule
