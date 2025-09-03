`timescale 10ps/1ps
`include "global_param.v"

module Soar_Init #(parameter BUF_ADDR_WIDTH = 8) (
    input i_clk,
    input i_rstn,
    input i_ena,

    // for Soar_Init to tell WME_Buffer the change of WME
    input                        i_ack,      // whether this WME has been buffered by WME_Buffer
    output                       o_wme_chng, // one WME has been added/deleted
    output reg                   o_del_add,  // delete or add a WME
    output reg [3*`WMU_WL-1 : 0] o_wme,      // the newly added/deleted WME

    // for Soar_Init to write 0 to all WME RAM cells
    input      [3*`WMU_WL-1 : 0]       i_wm_data, // data output of WME RAM
    output reg [`WME_ADDR_WIDTH-1 : 0] o_wm_addr, // address of WME RAM
    output                             o_wm_wrn,  // write enable of WME RAM
    output     [3*`WMU_WL-1 : 0]       o_wm_wme,  // data input of WME RAM

    output o_done   // Input phase is finished
    );

    // write 0 to all WME RAM cells 
        reg wm_init_done; // all cells in WME RAM is written to 0
        always @(posedge i_clk) begin
            if (~i_rstn) begin
                o_wm_addr <= `ZERO(`WME_ADDR_WIDTH);
                wm_init_done <= 1'b0;
            end else if (i_ena) begin // if o_wm_addr is not FF...FF
                if (~wm_init_done) begin
                    o_wm_addr <= o_wm_addr + `ONE(`WME_ADDR_WIDTH);
                end
                wm_init_done <= &o_wm_addr | wm_init_done;
            end
        end
        assign o_wm_wrn = (i_ena & ~wm_init_done) ? 1'b0 : 1'b1;
        assign o_wm_wme = `ZERO(3*`WMU_WL);

    // write "S1 ^superstate nil" into WME Buffer
        localparam BUF_WME_NUM = 9'd257; // number of WMEs to be fed into WME Buffer
        // localparam BUF_WME_NUM = 9'd255; // number of WMEs to be fed into WME Buffer
        reg [BUF_ADDR_WIDTH : 0] buf_cnt; // count how many WMEs have been fed into WME Buffer
        reg buf_init_done; // all WMEs have been fed into WME Buffer
        always @(posedge i_clk) begin
            if (~i_rstn) begin
                buf_cnt <= `ZERO(BUF_ADDR_WIDTH);
                buf_init_done <= 1'b0;
            end else if (i_ena) begin
                if (~buf_init_done) begin
                    buf_cnt <= i_ack ? buf_cnt + `ONE(BUF_ADDR_WIDTH) : buf_cnt;
                end
                buf_init_done <= ((buf_cnt == BUF_WME_NUM - `ONE(BUF_ADDR_WIDTH)) & i_ack) | buf_init_done;
            end
        end
        always @(*) begin
            case (buf_cnt)
                {1'b1, `ZERO(BUF_ADDR_WIDTH)}: begin
                // `ZERO(BUF_ADDR_WIDTH): begin
                    o_del_add = 1'b1;
                    o_wme     = {`WMU_FLAG_STA, `WMU_CODE_STA_S1,
                                 `WMU_FLAG_ATT, `WMU_CODE_ATT_SUP,
                                 `WMU_FLAG_CONST, `WMU_CODE_CONST_FLAG_ENU, `WMU_CODE_CONST_ENU_NIL};
                end
                default: begin
                    o_del_add = 1'b1;
                    o_wme     = `ZERO(3*`WMU_WL);
                end
            endcase
        end
        assign o_wme_chng = (i_ena & ~buf_init_done) ? 1'b1 : 1'b0;

    assign o_done = wm_init_done & buf_init_done;

endmodule
