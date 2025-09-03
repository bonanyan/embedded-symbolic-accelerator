`timescale 10ps/1ps
`include "global_param.v"

module WME_Buf_Ctrl #(parameter BUF_ADDR_WIDTH = 7) (
    input                              i_clk,
    input                              i_rstn,

    input      [2:0]                   i_phase,            // Input/Elaboration/Decision/Application/Output

    // for Action Moduel to inform WME Buffer about the change of WME
    input                              i_act_wme_chng,     // one WME has been added/deleted
    input                              i_act_del_add,      // delete or add a WME
    input      [3*`WMU_WL-1 : 0]       i_act_chng_wme,     // the newly added/deleted WME
    output                             o_new_round,        // if a rule instantiation is retracted in the same round of buffer feed when it is fired, even apply rule should retract
    output                             o_act_ack,          // acknowledge that this WME has been buffered

    // for Soar to inform WME Buffer about the change of WME
    input                              i_soar_wme_chng,    // one WME has been added/deleted
    input                              i_soar_del_add,     // delete or add a WME
    input      [3*`WMU_WL-1 : 0]       i_soar_chng_wme,    // the newly added/deleted WME
    output                             o_soar_ack,         // acknowledge that this WME has been buffered

    // for WME Buffer to inform Rete about the change of WME
    input                              i_next_wme,         // whether next change of wme can be fed into the rete net
    output                             o_act,              // whether an activation of alpha node is needed
    output                             o_del_add,          // delete or add a WME
    output     [3*`WMU_WL-1 : 0]       o_chng_wme,         // the newly added/deleted WME

    // for WME RAM
    input      [3*`WMU_WL-1 : 0]       i_wm_wme,           // WME read from WME RAM
    output                             o_wm_wrn,           // WME RAM write enable, low active
    output     [`WME_ADDR_WIDTH-1 : 0] o_wm_addr,          // WME RAM address
    output     [3*`WMU_WL-1 : 0]       o_wm_wme,           // WME to be written into WME RAM
    output reg [`WME_ADDR_WIDTH-1 : 0] o_max_wm_addr,      // Working_Memory cells are all empty beyond this address

    output                             o_next_ph,          // enter next phase in top module
    output                             o_prev_ph,          // enter previous phase in top module

    // for external RAM (MWE Buffer)
    output                             buf_ram_i_wrn,
    output     [BUF_ADDR_WIDTH-1 : 0]  buf_ram_i_addr,
    output     [3*`WMU_WL : 0]         buf_ram_i_data,
    input      [3*`WMU_WL : 0]         buf_ram_o_data
    );

    localparam INIT = 3'd0, INPUT = 3'd1, ELA1 = 3'd2, DECI = 3'd3, ELA2 = 3'd4, APPL = 3'd5, OUTPUT = 3'd6;
    localparam IDLE = 2'd0, BUFF = 2'd1, FEED = 2'd2, TRSF = 2'd3;

    reg [2:0] last_phase;
    always @(posedge i_clk) begin
        last_phase <= i_phase;
    end

    // buffer ports
        wire [1:0]                   buf_i_mode;
        wire                         buf_i_feed_clear;
        wire                         buf_i_wme_chng;
        wire                         buf_i_del_add;
        wire [3*`WMU_WL-1 : 0]       buf_i_chng_wme;
        wire                         buf_o_act;
        wire                         buf_o_del_add;
        wire [3*`WMU_WL-1 : 0]       buf_o_chng_wme;
        wire [`WME_ADDR_WIDTH-1 : 0] buf_i_max_wm_addr;
        wire [3*`WMU_WL-1 : 0]       buf_i_wm_wme;
        wire                         buf_o_wm_wrn;
        wire [`WME_ADDR_WIDTH-1 : 0] buf_o_wm_addr;
        wire [3*`WMU_WL-1 : 0]       buf_o_wm_wme;
        wire                         buf_i_new_round;
        wire                         buf_o_buff_done;
        wire                         buf_o_feed_done;
        wire                         buf_o_trsf_done;
        wire                         buf_o_cur_feed_empty;
        wire                         buf_o_cur_buff_empty;
    
    // FSM state
    reg [1:0] last_buf_sta, buf_sta, next_buf_sta;

    wire last_rule_phase, rule_phase, feed_round_done;
    assign last_rule_phase = (last_phase == ELA1 | last_phase == ELA2 | last_phase == APPL);  // in the last phase, all WMEs come from Rete nets
    assign rule_phase      = (i_phase == ELA1 | i_phase == ELA2 | i_phase == APPL); // all WMEs come from Rete nets
    assign feed_round_done = i_next_wme & buf_o_cur_feed_empty & buf_o_feed_done & (buf_sta != TRSF); // all WMEs in the current feed section of buffer RAM have been fed into Rete nets and written into WME RAM

    // set o_max_wm_addr
        always @(posedge i_clk) begin
            if (~i_rstn) begin
                o_max_wm_addr <= {`WME_ADDR_WIDTH{1'b0}};
            end else if (~o_wm_wrn & o_wm_addr > o_max_wm_addr) begin
                o_max_wm_addr <= o_wm_addr;
            end
        end

    // connect ports
        // WME_Buf_Ctrl outputs
            assign o_new_round                     = feed_round_done;
            assign o_act_ack                       = rule_phase & buf_o_buff_done;
            assign o_soar_ack                      = ~rule_phase & buf_o_buff_done;
            assign {o_act, o_del_add, o_chng_wme}  = {buf_o_act, buf_o_del_add, buf_o_chng_wme};
            assign {o_wm_wrn, o_wm_addr, o_wm_wme} = {((i_phase == APPL) ? 1'b1 : buf_o_wm_wrn), buf_o_wm_addr, buf_o_wm_wme};
            assign o_next_ph                       = rule_phase & feed_round_done & buf_o_cur_buff_empty;
            assign o_prev_ph                       = (i_phase == APPL) & (buf_sta == IDLE) & (last_buf_sta == TRSF);
        // WME_Chng_Buf
            assign buf_i_mode        = (buf_sta == BUFF) ? BUFF :
                                       (buf_sta == FEED) ? FEED :
                                       (buf_sta == TRSF) ? TRSF :
                                       IDLE;
            assign buf_i_feed_clear  = (i_phase == ELA2 & o_next_ph) | (i_phase == APPL); // send this signal before the 1st cycle of APPL phase and during APPL phase
            assign buf_i_wme_chng    = ~rule_phase ? i_soar_wme_chng :
                                       rule_phase ? i_act_wme_chng :
                                       1'b0;
            assign buf_i_del_add     = ~rule_phase ? i_soar_del_add :
                                       rule_phase ? i_act_del_add :
                                       1'b0;
            assign buf_i_chng_wme    = ~rule_phase ? i_soar_chng_wme :
                                       rule_phase ? i_act_chng_wme :
                                       {(3*`WMU_WL){1'b0}};
            assign buf_i_max_wm_addr = o_max_wm_addr;
            assign buf_i_wm_wme      = (i_phase != APPL) ? i_wm_wme :
                                       (buf_o_del_add ? {(3*`WMU_WL){1'b0}} : buf_o_chng_wme); // cheat the buffer because all WME has been modified already in apply feed mode
            assign buf_i_new_round   = rule_phase & (~last_rule_phase | 
                                                     (i_phase != APPL & feed_round_done)); // the 1st cycle in rule phase and feed_round_done in rule phase, there will be a new round of feed

    // FSM control
        always @(posedge i_clk) begin
            if (~i_rstn) begin
                last_buf_sta <= IDLE;
                buf_sta      <= IDLE;
            end else begin
                last_buf_sta <= buf_sta;
                buf_sta      <= next_buf_sta;
            end
        end
        always @(*) begin
            case (buf_sta)
                IDLE: next_buf_sta    = (i_phase == APPL & feed_round_done & ~buf_o_cur_buff_empty) ? TRSF :
                                        buf_i_wme_chng ? BUFF :
                                        (rule_phase & i_next_wme) ? FEED :
                                        IDLE;
                BUFF: next_buf_sta    = buf_o_buff_done ? IDLE : BUFF;
                FEED: next_buf_sta    = buf_o_feed_done ? IDLE :
                                        buf_i_wme_chng ? BUFF :
                                        FEED;
                // FEED: next_buf_sta    = (i_phase == APPL & buf_o_cur_feed_empty & ~buf_o_cur_buff_empty) ? TRSF :
                //                         buf_o_feed_done ? IDLE :
                //                         buf_i_wme_chng ? BUFF :
                //                         FEED;
                TRSF: next_buf_sta    = buf_o_trsf_done ? IDLE : TRSF;
                default: next_buf_sta = IDLE;
            endcase
        end
    
    WME_Chng_Buf #(.BUF_ADDR_WIDTH(BUF_ADDR_WIDTH)) u_WME_Chng_Buf(
        .i_clk            ( i_clk ),
        .i_rstn           ( i_rstn ),
        .i_mode           ( buf_i_mode[1:0] ),
        .i_feed_clear     ( buf_i_feed_clear ),
        .i_wme_chng       ( buf_i_wme_chng ),
        .i_del_add        ( buf_i_del_add ),
        .i_chng_wme       ( buf_i_chng_wme[3*`WMU_WL-1:0] ),
        .o_act            ( buf_o_act ),
        .o_del_add        ( buf_o_del_add ),
        .o_chng_wme       ( buf_o_chng_wme[3*`WMU_WL-1:0] ),
        .i_max_wm_addr    ( buf_i_max_wm_addr[`WME_ADDR_WIDTH-1:0] ),
        .i_wm_wme         ( buf_i_wm_wme[3*`WMU_WL-1:0] ),
        .o_wm_wrn         ( buf_o_wm_wrn ),
        .o_wm_addr        ( buf_o_wm_addr[`WME_ADDR_WIDTH-1:0] ),
        .o_wm_wme         ( buf_o_wm_wme[3*`WMU_WL-1:0] ),
        .i_new_round      ( buf_i_new_round ),
        .o_buff_done      ( buf_o_buff_done ),
        .o_feed_done      ( buf_o_feed_done ),
        .o_trsf_done      ( buf_o_trsf_done ),
        .o_cur_feed_empty ( buf_o_cur_feed_empty ),
        .o_cur_buff_empty ( buf_o_cur_buff_empty ),
        .buf_ram_i_wrn    ( buf_ram_i_wrn ),
        .buf_ram_i_addr   ( buf_ram_i_addr[BUF_ADDR_WIDTH-1:0] ),
        .buf_ram_i_data   ( buf_ram_i_data[3*`WMU_WL:0] ),
        .buf_ram_o_data   ( buf_ram_o_data[3*`WMU_WL:0] )
    );

endmodule
