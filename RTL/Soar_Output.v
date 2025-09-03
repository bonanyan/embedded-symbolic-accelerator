`timescale 10ps/1ps
`include "global_param.v"

module Soar_Output(
    input i_clk,
    input i_rstn,
    input i_ena,

    // to read Working_Memory RAM
    input [3*`WMU_WL-1 : 0] i_wm_wme,
    output [`WME_ADDR_WIDTH-1 : 0] o_wm_addr,
    output o_wm_wrn,
    output [3*`WMU_WL-1 : 0] o_wm_wme,

    // for Soar_Output to tell external motor about change of WME
    input i_next_wme,   // whether this WME has been buffered by external motor
    output [3*`WMU_WL-1 : 0] o_wme, // the WME who needs to be output
    output o_done   // Output phase is finished
    );

    assign o_wm_addr = {`WME_ADDR_WIDTH{1'b0}};
    assign o_wm_wrn = 1'b1;
    assign o_wm_wme = {(3*`WMU_WL){1'b0}};
    assign o_wme = {(3*`WMU_WL){1'b0}};
    assign o_done = 1'b1;

endmodule
