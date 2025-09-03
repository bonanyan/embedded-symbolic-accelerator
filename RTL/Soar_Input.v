`timescale 10ps/1ps
`include "global_param.v"

module Soar_Input(
    input i_clk,
    input i_rstn,
    input i_ena,

    // for external sensor to send change of WME
    input i_wme_chng,   // one WME has been added/deleted
    input i_del_add,    // delete or add a WME
    input [3*`WMU_WL-1 : 0] i_wme,  // the newly added/deleted WME
    input i_input_done, // all WMEs has been input
    output o_next_wme,  // tell sensor that this WME has been buffered by Soar_Input

    // for Soar_Input to tell WME_Buffer the change of WME
    input i_ack,  // whether this WME has been buffered by WME_Buffer
    output reg o_wme_chng,    // one WME has been added/deleted
    output reg o_del_add,     // delete or add a WME
    output reg [3*`WMU_WL-1 : 0] o_wme,   // the newly added/deleted WME

    output o_done   // Input phase is finished
    );

    assign o_next_wme = i_ack;
    assign o_done = i_input_done;

    always @(posedge i_clk) begin
        if (~i_rstn | ~i_ena | i_ack) begin
            o_wme_chng <= 1'b0;
            o_del_add <= 1'b0;
            o_wme <= {(3*`WMU_WL){1'b0}};
        end else begin
            if (i_wme_chng) begin
                o_wme_chng <= 1'b1;
                o_del_add <= i_del_add;
                o_wme <= i_wme;
            end
        end
    end

endmodule

