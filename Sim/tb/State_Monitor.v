`include "../../RTL/global_param.v"
`include "task_specific_param.v"
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 2022/08/21 09:17:09e:
// Design Name: 
// Module Name: State_Monitor
// Project Name: 
// Target Devices: 
// Tool Versions: 
// Description: 
// 
// Dependencies: 
// 
// Revision:
// Revision 0.01 - File Created
// Additional Comments:
// 
//////////////////////////////////////////////////////////////////////////////////


module State_Monitor #(parameter C2Q_DLY = 2) (
    input [199:0] state_name,

    input i_clk,    // 系统时钟
    input i_rstn,   // 系统复位

    // for Working Memory RAM
    input [`WME_ADDR_WIDTH-1 : 0] i_max_wm_addr,    // Working_Memory cells are all empty beyond this address
    input [3*`WMU_WL - 1 : 0] i_wm_wme,
    output reg [`WME_ADDR_WIDTH - 1 : 0] o_wm_addr, // 待读写的WME地址

    // for selection
    output o_sel_done,
    output [`OPR_NUM_WL-1 : 0] o_sel_opr_num
    );

    // decomposer i_wm_wme
    wire [`WMU_WL - 1 : 0] i_wm_ide, i_wm_att, i_wm_val;
    assign {i_wm_ide, i_wm_att, i_wm_val} = i_wm_wme;

    reg [2:0] content5;    // 5L的jug里的水量
    reg [2:0] content3;    // 3L的jug里的水量
    reg content3_valid, content5_valid;

    reg [7:0] ontop1, ontop2, ontop3, ontop4, ontop5;
    reg ontop1_valid, ontop2_valid, ontop3_valid, ontop4_valid, ontop5_valid;

    wire scan_done;
    assign scan_done = (o_wm_addr > i_max_wm_addr);

    reg random;
    integer seed = 0;
    always @(posedge i_clk) begin
        random <= #(C2Q_DLY) $random(seed);
    end

    always @(posedge i_clk or negedge i_rstn) begin
        if (~i_rstn) begin
            o_wm_addr <= #(C2Q_DLY) 64'd0;

            content5 <= #(C2Q_DLY) 64'd0;
            content3 <= #(C2Q_DLY) 64'd0;
            content3_valid <= #(C2Q_DLY) 1'b0;
            content5_valid <= #(C2Q_DLY) 1'b0;

            ontop1 <= #(C2Q_DLY) 8'd0;
            ontop2 <= #(C2Q_DLY) 8'd0;
            ontop3 <= #(C2Q_DLY) 8'd0;
            ontop4 <= #(C2Q_DLY) 8'd0;
            ontop5 <= #(C2Q_DLY) 8'd0;
            ontop1_valid <= #(C2Q_DLY) 1'b0;
            ontop2_valid <= #(C2Q_DLY) 1'b0;
            ontop3_valid <= #(C2Q_DLY) 1'b0;
            ontop4_valid <= #(C2Q_DLY) 1'b0;
            ontop5_valid <= #(C2Q_DLY) 1'b0;
        end else begin
            o_wm_addr <= #(C2Q_DLY) scan_done ? {`WME_ADDR_WIDTH{1'b0}} :
                         random ? o_wm_addr + 1'd1 : o_wm_addr;
            if (state_name == "water-jug") begin
                if (scan_done) begin
                    content3_valid <= #(C2Q_DLY) 1'b0;
                    content5_valid <= #(C2Q_DLY) 1'b0;
                end else begin
                    if (i_wm_ide == 16'hc700 &&
                        
                        i_wm_att[(`WMU_WL-1):(`WMU_WL-`WMU_FLAG_WL)] == `WMU_FLAG_ATT &&
                        i_wm_att[(`WMU_CODE_WL-1):0] == `WMU_CODE_ATT_CON &&

                        i_wm_val[(`WMU_WL-1):(`WMU_WL-`WMU_FLAG_WL)] == `WMU_FLAG_CONST &&
                        i_wm_val[(`WMU_CODE_WL-1):(`WMU_CODE_WL-2)] == `WMU_CODE_CONST_FLAG_INT) begin
                        content5 <= #(C2Q_DLY) i_wm_val[(`WMU_CODE_WL-3):0];
                        content5_valid <= #(C2Q_DLY) 1'b1;
                    end
                    if (i_wm_ide == 16'hc701 &&
                        
                        i_wm_att[(`WMU_WL-1):(`WMU_WL-`WMU_FLAG_WL)] == `WMU_FLAG_ATT &&
                        i_wm_att[(`WMU_CODE_WL-1):0] == `WMU_CODE_ATT_CON &&

                        i_wm_val[(`WMU_WL-1):(`WMU_WL-`WMU_FLAG_WL)] == `WMU_FLAG_CONST &&
                        i_wm_val[(`WMU_CODE_WL-1):(`WMU_CODE_WL-2)] == `WMU_CODE_CONST_FLAG_INT) begin
                        content3 <= #(C2Q_DLY) i_wm_val[(`WMU_CODE_WL-3):0];
                        content3_valid <= #(C2Q_DLY) 1'b1;
                    end
                end 
            end else if (state_name == "blocks-world") begin
                if (scan_done) begin
                    ontop1_valid <= #(C2Q_DLY) 1'b0;
                    ontop2_valid <= #(C2Q_DLY) 1'b0;
                    ontop3_valid <= #(C2Q_DLY) 1'b0;
                    ontop4_valid <= #(C2Q_DLY) 1'b0;
                    ontop5_valid <= #(C2Q_DLY) 1'b0;
                end else begin
                    // ontop1
                        if (i_wm_ide == 16'hc700) begin
                            if (i_wm_att[(`WMU_WL-1):(`WMU_WL-`WMU_FLAG_WL)] == `WMU_FLAG_ATT &&
                                i_wm_att[(`WMU_CODE_WL-1):0] == `WMU_CODE_ATT_TOP_BLK) begin
                                ontop1[3:0] <= #(C2Q_DLY) i_wm_val[3:0] + 4'd5;
                                ontop1_valid <= #(C2Q_DLY) 1'b1;
                            end else if (i_wm_att[(`WMU_WL-1):(`WMU_WL-`WMU_FLAG_WL)] == `WMU_FLAG_ATT &&
                                         i_wm_att[(`WMU_CODE_WL-1):0] == `WMU_CODE_ATT_BOT_BLK) begin
                                ontop1[7:4] <= #(C2Q_DLY) i_wm_val[3:0] + 4'd5;
                                ontop1_valid <= #(C2Q_DLY) 1'b1;
                            end
                        end

                    // ontop2
                        if (i_wm_ide == 16'hc701) begin
                            if (i_wm_att[(`WMU_WL-1):(`WMU_WL-`WMU_FLAG_WL)] == `WMU_FLAG_ATT &&
                                i_wm_att[(`WMU_CODE_WL-1):0] == `WMU_CODE_ATT_TOP_BLK) begin
                                ontop2[3:0] <= #(C2Q_DLY) i_wm_val[3:0] + 4'd5;
                                ontop2_valid <= #(C2Q_DLY) 1'b1;
                            end else if (i_wm_att[(`WMU_WL-1):(`WMU_WL-`WMU_FLAG_WL)] == `WMU_FLAG_ATT &&
                                         i_wm_att[(`WMU_CODE_WL-1):0] == `WMU_CODE_ATT_BOT_BLK) begin
                                ontop2[7:4] <= #(C2Q_DLY) i_wm_val[3:0] + 4'd5;
                                ontop2_valid <= #(C2Q_DLY) 1'b1;
                            end
                        end

                    // ontop3
                        if (i_wm_ide == 16'hc702) begin
                            if (i_wm_att[(`WMU_WL-1):(`WMU_WL-`WMU_FLAG_WL)] == `WMU_FLAG_ATT &&
                                i_wm_att[(`WMU_CODE_WL-1):0] == `WMU_CODE_ATT_TOP_BLK) begin
                                ontop3[3:0] <= #(C2Q_DLY) i_wm_val[3:0] + 4'd5;
                                ontop3_valid <= #(C2Q_DLY) 1'b1;
                            end else if (i_wm_att[(`WMU_WL-1):(`WMU_WL-`WMU_FLAG_WL)] == `WMU_FLAG_ATT &&
                                         i_wm_att[(`WMU_CODE_WL-1):0] == `WMU_CODE_ATT_BOT_BLK) begin
                                ontop3[7:4] <= #(C2Q_DLY) i_wm_val[3:0] + 4'd5;
                                ontop3_valid <= #(C2Q_DLY) 1'b1;
                            end
                        end

                    // ontop4
                        if (i_wm_ide == 16'hc703) begin
                            if (i_wm_att[(`WMU_WL-1):(`WMU_WL-`WMU_FLAG_WL)] == `WMU_FLAG_ATT &&
                                i_wm_att[(`WMU_CODE_WL-1):0] == `WMU_CODE_ATT_TOP_BLK) begin
                                ontop4[3:0] <= #(C2Q_DLY) i_wm_val[3:0] + 4'd5;
                                ontop4_valid <= #(C2Q_DLY) 1'b1;
                            end else if (i_wm_att[(`WMU_WL-1):(`WMU_WL-`WMU_FLAG_WL)] == `WMU_FLAG_ATT &&
                                         i_wm_att[(`WMU_CODE_WL-1):0] == `WMU_CODE_ATT_BOT_BLK) begin
                                ontop4[7:4] <= #(C2Q_DLY) i_wm_val[3:0] + 4'd5;
                                ontop4_valid <= #(C2Q_DLY) 1'b1;
                            end
                        end

                    // ontop5
                        if (i_wm_ide == 16'hc704) begin
                            if (i_wm_att[(`WMU_WL-1):(`WMU_WL-`WMU_FLAG_WL)] == `WMU_FLAG_ATT &&
                                i_wm_att[(`WMU_CODE_WL-1):0] == `WMU_CODE_ATT_TOP_BLK) begin
                                ontop5[3:0] <= #(C2Q_DLY) i_wm_val[3:0] + 4'd5;
                                ontop5_valid <= #(C2Q_DLY) 1'b1;
                            end else if (i_wm_att[(`WMU_WL-1):(`WMU_WL-`WMU_FLAG_WL)] == `WMU_FLAG_ATT &&
                                         i_wm_att[(`WMU_CODE_WL-1):0] == `WMU_CODE_ATT_BOT_BLK) begin
                                ontop5[7:4] <= #(C2Q_DLY) i_wm_val[3:0] + 4'd5;
                                ontop5_valid <= #(C2Q_DLY) 1'b1;
                            end
                        end
                end
            end
        end
    end

    assign o_sel_done = (i_wm_ide[`WMU_WL-1 : `WMU_WL-`WMU_FLAG_WL] == `WMU_FLAG_OPR) &
                        ~i_wm_ide[`OPR_NUM_WL]; // CoPUv1 has a bug that some WME may not be deleted in the Working Memory, and
                                                // "~i_wm_ide[`OPR_NUM_WL]" can guarantee that if S1 ^operator Ox + (which is not
                                                // deleted due to the error) is read, Ox will not be selected.
    assign o_sel_opr_num = i_wm_ide[`OPR_NUM_WL-1 : 0];

endmodule
