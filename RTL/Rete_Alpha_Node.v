`timescale 10ps/1ps
`include "global_param.v"

module Rete_Alpha_Node #(parameter AMEM_ADDR_WIDTH = 4) (
    input i_clk,
    input i_rstn,

    // ports for initialization
    input i_init,   // write wme_test
    input [3*`WMU_WL-1 : 0] i_wme_test, // the wme_test to write in initialization
    input [`EXTEND_COND_ID_WL+`WMU_WL-1 : 0] i_ext_cond,    // the extend condition

    // ports for tell change of WME
    input i_act,        // if an activation of alpha node is needed
    input i_del_add,    // delete or add a WME
    input [3*`WMU_WL-1 : 0] i_chng_wme, // the newly added/deleted WME

    // ports for beta nodes
    input i_act_ack,    // if an activation request of its successor beta node is acknowledged
    input [AMEM_ADDR_WIDTH-1 : 0] i_addr,  // for beta node to read alpha memory
    output reg o_act_req,   // request to activate its successor beta node
    output reg o_del_add,   // the activation of beta node is to delete or add a WME
    output [3*`WMU_WL-1 : 0] o_wme  // the new WME to activate beta node, or the WME corresponding to i_addr
    );

    reg [3*`WMU_WL-1 : 0] wme_test; // the condition of adding i_chng_wme into amem, 0 means no requirement
    wire [`WMU_WL-1 : 0] ide_test, att_test, val_test;
    reg [`EXTEND_COND_ID_WL+`WMU_WL-1 : 0] ext_cond;    // extend condition, 0 means no requirement
    wire [`EXTEND_COND_ID_WL-1 : 0] ext_cond_id;    // the type of extend condition
    wire [`WMU_WL-1 : 0] ext_cond_wmu;  // the right oprd of extend condition
    reg ext_pass;
    wire ide_pass, att_pass, val_pass, opr_pass, wme_pass;

    reg [3*`WMU_WL-1 : 0] amem [2**AMEM_ADDR_WIDTH-1 : 0]; // alpha memory, store WMEs
    reg [2**AMEM_ADDR_WIDTH-1 : 0] amem_filled;    // record if the address in amem is occupied
    wire [AMEM_ADDR_WIDTH-1 : 0] empty_amem_addr;    // the next address in amem to write into

    // decompose amem, i_chng_wme and o_wme, for debug
    wire [`WMU_WL-1 : 0] amem_ide [2**AMEM_ADDR_WIDTH-1 : 0];
    wire [`WMU_WL-1 : 0] amem_att [2**AMEM_ADDR_WIDTH-1 : 0];
    wire [`WMU_WL-1 : 0] amem_val [2**AMEM_ADDR_WIDTH-1 : 0];
    wire [`WMU_WL-1 : 0] i_chng_ide, i_chng_att, i_chng_val;
    wire [`WMU_WL-1 : 0] o_ide, o_att, o_val;
    reg [3*`WMU_WL-1 : 0] o_wme_raw;  // if o_wme_raw is S1 ^operator O1+, convert it into S1 ^operator O1
    genvar g1;
    generate
        for (g1 = 0; g1 < 2**AMEM_ADDR_WIDTH; g1 = g1 + 1) begin: gen_amem_wmu
            assign amem_ide[g1] = amem[g1][3*`WMU_WL-1 : 2*`WMU_WL];
            assign amem_att[g1] = amem[g1][2*`WMU_WL-1 : `WMU_WL];
            assign amem_val[g1] = amem[g1][`WMU_WL-1 : 0];
        end
    endgenerate
    assign i_chng_ide = i_chng_wme[3*`WMU_WL-1 : 2*`WMU_WL];
    assign i_chng_att = i_chng_wme[2*`WMU_WL-1 : `WMU_WL];
    assign i_chng_val = i_chng_wme[`WMU_WL-1 : 0];
    assign o_wme = (o_att != {`WMU_FLAG_ATT, `WMU_CODE_ATT_OPR}) ? o_wme_raw :
                    o_wme_raw & {{(2*`WMU_WL+`WMU_FLAG_WL){1'b1}}, 1'b0, {(`WMU_CODE_WL-1){1'b1}}};
    assign o_ide = o_wme[3*`WMU_WL-1 : 2*`WMU_WL];
    assign o_att = o_wme[2*`WMU_WL-1 : `WMU_WL];
    assign o_val = o_wme[`WMU_WL-1 : 0];

    // judge this changed WME
    assign ide_test = wme_test[3*`WMU_WL-1 : 2*`WMU_WL];
    assign att_test = wme_test[2*`WMU_WL-1 : `WMU_WL];
    assign val_test = wme_test[`WMU_WL-1 : 0];
    assign ext_cond_id  = ext_cond[`EXTEND_COND_ID_WL+`WMU_WL-1 : `WMU_WL];
    assign ext_cond_wmu = ext_cond[`WMU_WL-1 : 0];
    assign ide_pass = (ide_test == i_chng_ide) | (~|ide_test);
    assign att_pass = (att_test == i_chng_att) | (~|att_test);
    assign val_pass = (val_test == i_chng_val) | (~|val_test);
    assign opr_pass = (att_test != {`WMU_FLAG_ATT, `WMU_CODE_ATT_OPR}) ? 1'b1 :
                       i_del_add ? i_chng_val[`WMU_CODE_WL-1] : 1'b1;
    always @(*) begin
        case (ext_cond_id)
            `EXTEND_COND_ID_GT: ext_pass = i_chng_val >  ext_cond_wmu;
            `EXTEND_COND_ID_LT: ext_pass = i_chng_val <  ext_cond_wmu;
            `EXTEND_COND_ID_GE: ext_pass = i_chng_val >= ext_cond_wmu;
            `EXTEND_COND_ID_LE: ext_pass = i_chng_val <= ext_cond_wmu;
            `EXTEND_COND_ID_NE: ext_pass = i_chng_val != ext_cond_wmu;
            default:            ext_pass = 1'b1;
        endcase
    end
    assign wme_pass = ide_pass & att_pass & val_pass & ext_pass & opr_pass;

    // set empty_amem_addr
        My_Priority_Encoder#(
            .IN_WIDTH   ( 2**AMEM_ADDR_WIDTH ), 
            .OUT_WIDTH  ( AMEM_ADDR_WIDTH ),
            .HIGH_FIRST ( 1'b0 ),   // the lower, the prior
            .ACTIVE     ( 1'b0 )    // low active
        )u_My_Priority_Encoder(
            .in     ( amem_filled[2**AMEM_ADDR_WIDTH-1 : 0] ),
            .out    ( empty_amem_addr[AMEM_ADDR_WIDTH-1 : 0] ),
            .out_valid  ()  // currently not used, if this port is 0, the memory is full
        );

    // set amem
        always @(posedge i_clk) begin
            if (~i_rstn) begin: reset
                reg [AMEM_ADDR_WIDTH : 0] j;
                for (j = 64'd0; j[AMEM_ADDR_WIDTH] == 1'b0; j = j + 1) begin
                    amem[j] <= 64'd0;
                    amem_filled[j] <= 1'b0;
                end
            end else begin
                if (i_act & wme_pass) begin    // this node is activated
                    if (~i_del_add) begin: delete
                        reg [AMEM_ADDR_WIDTH : 0] j;
                        for (j = {AMEM_ADDR_WIDTH{1'b0}}; j[AMEM_ADDR_WIDTH] == 1'b0; j = j + 1) begin
                            if (att_test == {`WMU_FLAG_ATT, `WMU_CODE_ATT_OPR}) begin
                                if (amem[j] == (i_chng_wme | {{(2*`WMU_WL+`WMU_FLAG_WL){1'b0}}, 1'b1, {(`WMU_CODE_WL-1){1'b0}}})) begin
                                    amem[j] <= {(3*`WMU_WL){1'b0}};
                                    amem_filled[j] <= 1'b0;
                                end
                            end else begin
                                if (amem[j] == i_chng_wme) begin
                                    amem[j] <= {(3*`WMU_WL){1'b0}};
                                    amem_filled[j] <= 1'b0;
                                end
                            end
                        end
                    end else begin
                        amem[empty_amem_addr] <= i_chng_wme;
                        amem_filled[empty_amem_addr] <= 1'b1;
                    end
                end
            end
        end

    // set o_act_req, o_del_add, o_wme_raw, o_wme
        always @(posedge i_clk) begin
            if (~i_rstn) begin
                o_act_req <= 1'b0;
                o_del_add <= 1'b0;
                o_wme_raw <= 64'd0;
            end else begin
                if (i_act & wme_pass & ~o_act_req) begin    // beta node is to be activated
                    o_act_req <= 1'b1;
                    o_del_add <= i_del_add;
                    o_wme_raw <= i_chng_wme;
                end else begin
                    if (o_act_req) begin    // alpha node is requesting an activation for beta node
                        if (i_act_ack) begin
                            o_act_req <= 1'b0;
                            o_del_add <= 1'b0;
                        end
                    end else begin    // alpha node isn't requesting an activation for beta node
                        o_wme_raw <= amem[i_addr];
                    end
                end
            end
        end

    // set wme_test
        always @(posedge i_clk) begin
            if (~i_rstn) begin
                wme_test <= {(3*`WMU_WL){1'b1}};
                ext_cond <= {(`EXTEND_COND_ID_WL+`WMU_WL){1'b0}};
            end else if (i_init) begin
                wme_test <= i_wme_test;
                ext_cond <= i_ext_cond;
            end
        end

endmodule
