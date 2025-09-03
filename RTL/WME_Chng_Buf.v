`timescale 10ps/1ps
`include "global_param.v"

module WME_Chng_Buf #(parameter BUF_ADDR_WIDTH = 5) (
    input                              i_clk,
    input                              i_rstn,

    input      [1:0]                   i_mode,             // 0-IDLE, 1-BUFF, 2-FEED, 3-TRSF
    input                              i_feed_clear,       // clear buffer RAM during feed
    input                              i_new_round,        // start a new round of feed

    // for Action Moduel to inform WME Buffer about the change of WME
    input                              i_wme_chng,         // one WME has been added/deleted
    input                              i_del_add,          // delete or add a WME
    input      [3*`WMU_WL-1 : 0]       i_chng_wme,         // the newly added/deleted WME

    // for WME Buffer to inform Rete about the change of WME
    output reg                         o_act,              // whether an activation of alpha node is needed
    output reg                         o_del_add,          // delete or add a WME
    output reg [3*`WMU_WL-1 : 0]       o_chng_wme,         // the newly added/deleted WME

    // for WME RAM
    input      [`WME_ADDR_WIDTH-1 : 0] i_max_wm_addr,      // Working_Memory cells are all empty beyond this address
    input      [3*`WMU_WL-1 : 0]       i_wm_wme,           // WME read from WME RAM
    output                             o_wm_wrn,           // WME RAM write enable, low active
    output reg [`WME_ADDR_WIDTH-1 : 0] o_wm_addr,          // WME RAM address
    output     [3*`WMU_WL-1 : 0]       o_wm_wme,           // WME to be written into WME RAM

    // buffer state info
    output                             o_buff_done,        // current WME has been buffered
    output                             o_feed_done,        // current WME has been fed into the rete net
    output                             o_trsf_done,        // TRSF mode is done
    output                             o_cur_feed_empty,   // current feed section of buffer RAM is empty
    output                             o_cur_buff_empty,   // next feed section of buffer RAM is empty

    // for external RAM (MWE Buffer)
    output                             buf_ram_i_wrn,
    output     [BUF_ADDR_WIDTH-1 : 0]  buf_ram_i_addr,
    output     [3*`WMU_WL : 0]         buf_ram_i_data,
    input      [3*`WMU_WL : 0]         buf_ram_o_data
    );

    localparam OPR_MASK = {{(2*`WMU_WL+`WMU_FLAG_WL){1'b0}}, 1'b1, {(`WMU_CODE_WL-1){1'b0}}};

    localparam IDLE   = 2'd0;
    localparam BUFF   = 2'd1;
    localparam FEED   = 2'd2;
    localparam TRSF   = 2'd3;
    localparam B_IDLE = 2'd0;
    localparam B_FIND = 2'd1;
    localparam B_CLER = 2'd2;
    localparam B_WRTE = 2'd3;
    localparam F_IDLE = 3'd0;
    localparam F_READ = 3'd1;
    localparam F_FIND = 3'd2;
    localparam F_WRTE = 3'd3;
    localparam F_OPR1 = 3'd4;
    localparam F_OPR2 = 3'd5;
    localparam T_IDLE = 2'b00;
    localparam T_READ = 2'b10;
    localparam T_CLER = 2'b01;
    localparam T_WRIT = 2'b11;

    reg [1:0] b_state, b_last_state, b_next_state;  // buffer state
    reg [2:0] f_state, f_last_state, f_next_state;  // feed state
    reg [1:0] t_state, t_last_state, t_next_state;  // transfer state: transfer WMEs in u_Buffer_Ram with addr >= cur_buff_tail & addr < buff_ptr to
                                                    // positions with addr >= 0 & addr < buff_ptr-cur_buff_tail

    // buffer RAM pointer
    reg [BUF_ADDR_WIDTH-1 : 0] find_ptr;      // the addr of u_Buffer_Ram in B_FIND
    reg [BUF_ADDR_WIDTH-1 : 0] buff_ptr;      // the next addr of u_Buffer_Ram to write
    reg [BUF_ADDR_WIDTH-1 : 0] feed_ptr;      // the next addr of u_Buffer_Ram to feed
    reg [BUF_ADDR_WIDTH-1 : 0] cur_buff_tail; // the tail of current buffer section of buffer RAM
    reg [BUF_ADDR_WIDTH-1 : 0] cur_feed_tail; // the tail of current feed section of buffer RAM

    // buffer RAM port
        wire                        ram_i_wrn;
        wire [BUF_ADDR_WIDTH-1 : 0] ram_i_addr;
        wire [3*`WMU_WL : 0]        ram_i_data;
        wire [3*`WMU_WL-1 : 0]      ram_o_wme;
        wire                        ram_o_del_add;
    
    // mode enable
        wire buff_ena, feed_ena, trsf_ena;
        assign buff_ena = (i_mode == BUFF);
        assign feed_ena = (i_mode == FEED);
        assign trsf_ena = (i_mode == TRSF);

    // timing alignment
        reg [`WME_ADDR_WIDTH-1 : 0] last_o_wm_addr;
        reg [BUF_ADDR_WIDTH-1 : 0]  last_ram_i_addr;
        always @(posedge i_clk) begin
            last_o_wm_addr  <= o_wm_addr;
            last_ram_i_addr <= ram_i_addr;
        end

    // for BUFF
        reg [BUF_ADDR_WIDTH-1 : 0] cur_buff_wme_cnt;     // count the number of elements added into buffer RAM

    // for TRSF
        reg [3*`WMU_WL : 0] trsf_tag_wme; // the {0/1, wme} to be written into Buf_Ram in Transfer mode

    // set find_ptr
        always @(posedge i_clk) begin
            if (~i_rstn) begin
                find_ptr <= {BUF_ADDR_WIDTH{1'b0}};
            end else begin
                if (b_state == B_FIND & b_last_state == B_FIND) begin   // find_ptr holds in the 1st cycle, because ram_i_addr is not find_ptr before the 1st cycle
                    find_ptr <= (b_next_state == B_CLER) ? last_ram_i_addr : find_ptr + 1;
                end else begin
                    find_ptr <= `ZERO(BUF_ADDR_WIDTH);
                end
            end
        end

    // set buff_ptr
        always @(posedge i_clk) begin
            if (~i_rstn) begin
                buff_ptr <= {BUF_ADDR_WIDTH{1'b0}};
            end else begin
                if (b_state == B_WRTE) begin
                    buff_ptr <= buff_ptr + 1;
                end else if (f_state == F_READ & ~o_cur_feed_empty &
                            (i_feed_clear | ~|ram_o_wme) &
                            buff_ptr == feed_ptr - `ONE(BUF_ADDR_WIDTH) &
                            buff_ptr == cur_buff_tail) begin
                    // at this time, the WME specified by feed_ptr will be cleared
                    // and the position of it can be merged into current buffer section,
                    // so buff_ptr can subtract 1 with feed_ptr
                    buff_ptr <= feed_ptr;
                end else if (o_trsf_done) begin
                    buff_ptr <= cur_feed_tail + 1'b1;
                end
            end
        end

    // set feed_ptr
        always @(posedge i_clk) begin
            if (~i_rstn) begin
                feed_ptr <= {BUF_ADDR_WIDTH{1'b0}};
            end else if (i_new_round) begin
                feed_ptr <= buff_ptr - 1;
            end else if (f_state == F_READ & ~o_cur_feed_empty) begin
                feed_ptr <= feed_ptr - 1;
            end else if (o_trsf_done) begin
                feed_ptr <= cur_feed_tail;
            end
        end

    // set cur_buff_tail, cur_feed_tail
        always @(posedge i_clk) begin
            if (~i_rstn) begin
                cur_buff_tail <= {BUF_ADDR_WIDTH{1'b0}};
                cur_feed_tail <= {BUF_ADDR_WIDTH{1'b0}};
            end else if (i_new_round) begin
                cur_buff_tail <= buff_ptr;
                cur_feed_tail <= i_feed_clear ? `ZERO(BUF_ADDR_WIDTH) : cur_buff_tail;
            end else if (f_state == F_READ & ~o_cur_feed_empty &
                         (i_feed_clear | ~|ram_o_wme) &
                         buff_ptr == feed_ptr - `ONE(BUF_ADDR_WIDTH) &
                         buff_ptr == cur_buff_tail) begin
                // at this time, the WME specified by feed_ptr will be cleared
                // and the position of it can be merged into current buffer section,
                // so cur_buff_tail can subtract 1 with feed_ptr
                cur_buff_tail <= feed_ptr;
            end else if (trsf_ena) begin
                if (o_trsf_done) begin
                    cur_buff_tail <= cur_feed_tail + 1'b1;
                    cur_feed_tail <= `ZERO(BUF_ADDR_WIDTH);
                end else if (t_state == T_CLER) begin
                    cur_buff_tail <= cur_buff_tail + 1'b1;
                end else if (t_state == T_WRIT) begin
                    cur_feed_tail <= cur_feed_tail + 1'b1;
                end
            end
        end

    // set cur_buff_wme_cnt
        always @(posedge i_clk) begin
            if (~i_rstn | i_new_round | o_trsf_done) begin
                cur_buff_wme_cnt <= {BUF_ADDR_WIDTH{1'b0}};
            end else if (~ram_i_wrn & ram_i_addr >= cur_buff_tail & ~trsf_ena) begin   // delete/add a WME in current buffer section
                cur_buff_wme_cnt <= (~|ram_i_data) ? (cur_buff_wme_cnt - 1) : (cur_buff_wme_cnt + 1);
            end
        end

    // set trsf_tag_wme
        always @(posedge i_clk) begin
            if (~i_rstn) begin
                trsf_tag_wme <= `ZERO(3*`WMU_WL+1);
            end else begin
                trsf_tag_wme <= (t_state == T_CLER) ? {ram_o_del_add, ram_o_wme} : `ZERO(3*`WMU_WL+1);
            end
        end

    // set o_wm_addr, o_wm_wrn, o_wm_wme
        always @(posedge i_clk) begin
            if (~i_rstn) begin
                o_wm_addr <= {`WME_ADDR_WIDTH{1'b0}};
            end else begin
                case (f_state)
                    F_FIND:  o_wm_addr <= (f_next_state == F_WRTE) ? last_o_wm_addr : o_wm_addr + 1;
                    F_OPR1:  o_wm_addr <= (f_next_state == F_OPR2) ? last_o_wm_addr : o_wm_addr + 1;
                    default: o_wm_addr <= {`WME_ADDR_WIDTH{1'b0}};
                endcase
            end
        end
        assign o_wm_wrn = ~((f_state == F_WRTE) | (f_state == F_OPR2));
        assign o_wm_wme = o_del_add ? o_chng_wme : {(3*`WMU_WL){1'b0}};

    // set o_del_add, o_chng_wme
        always @(posedge i_clk) begin
            if (~i_rstn) begin
                o_del_add  <= 1'b0;
                o_chng_wme <= {(3*`WMU_WL){1'b0}};
            end else begin
                if (f_state == F_READ) begin
                    o_del_add  <= ram_o_del_add;
                    o_chng_wme <= ram_o_wme;
                end
            end
        end

    // set o_act
        always @(posedge i_clk) begin
            if (~i_rstn) begin
                o_act <= 1'b0;
            end else begin
                if (f_state == F_READ & (|ram_o_wme)) begin
                // if (f_state == F_READ) begin
                    o_act <= 1'b1;
                end else if (o_act) begin
                    o_act <= 1'b0;
                end
            end
        end

    // set o_buff_done, o_feed_done, o_trsf_done, o_cur_feed_empty, o_cur_buff_empty
        assign o_buff_done      = (b_state == B_WRTE) | (b_state == B_CLER & b_next_state == B_IDLE);
        assign o_feed_done      = (f_next_state == F_IDLE);
        assign o_trsf_done      = trsf_ena & (cur_buff_tail == buff_ptr);
        assign o_cur_feed_empty = ~trsf_ena & (feed_ptr == cur_feed_tail - 1'b1); // feed_ptr == -1 & cur_buff_tail == 0
        assign o_cur_buff_empty = ~trsf_ena & ~|cur_buff_wme_cnt;

    // FSM control
        always @(posedge i_clk) begin
            if (~i_rstn) begin
                b_last_state <= B_IDLE; b_state <= B_IDLE;
                f_last_state <= F_IDLE; f_state <= F_IDLE;
                t_last_state <= T_IDLE; t_state <= T_IDLE;
            end else begin
                b_last_state <= b_state; b_state <= b_next_state;
                f_last_state <= f_state; f_state <= f_next_state;
                t_last_state <= t_state; t_state <= t_next_state;
            end
        end
        always @(*) begin
            case (b_state)
                B_IDLE:  b_next_state = ~buff_ena ? B_IDLE :
                                        o_cur_buff_empty ? B_WRTE : B_FIND;
                B_FIND:  b_next_state = (b_last_state == b_state & ram_o_del_add != i_del_add & ram_o_wme == i_chng_wme) ? B_CLER : 
                                        (b_last_state == b_state & last_ram_i_addr == buff_ptr - 1'b1) ? B_WRTE : B_FIND;
                B_CLER:  b_next_state = ((find_ptr > feed_ptr & find_ptr < cur_buff_tail) | (find_ptr < cur_feed_tail)) ? B_WRTE : B_IDLE; // the changed WME has already been fed into Rete, need to go to B_WRTE and write again
                // B_CLER:  b_next_state = (find_ptr >= cur_feed_tail & ~o_cur_feed_empty & find_ptr <= feed_ptr) ? B_CLER :
                //                         (find_ptr < cur_buff_tail) ? B_FIND : B_IDLE;
                B_WRTE:  b_next_state = B_IDLE;
                default: b_next_state = B_IDLE;
            endcase
            case (f_state)
                F_IDLE:  f_next_state = feed_ena ? F_READ : F_IDLE;
                F_READ:  f_next_state = o_cur_feed_empty ? F_IDLE : F_FIND;
                F_FIND:  f_next_state = ((~o_del_add & i_wm_wme == o_chng_wme) | 
                                         (o_del_add & ~|i_wm_wme)) ? F_WRTE : F_FIND;
                F_WRTE:  f_next_state = (~o_del_add & o_chng_wme[`WMU_WL-1 : `WMU_WL-`WMU_FLAG_WL] == `WMU_FLAG_OPR) ? F_OPR1 : F_IDLE;
                F_OPR1:  f_next_state = (i_wm_wme == (o_chng_wme|OPR_MASK)) ? F_OPR2 :
                                        (last_o_wm_addr >= i_max_wm_addr) ? F_IDLE : F_OPR1;
                F_OPR2:  f_next_state = F_IDLE;
                default: f_next_state = F_IDLE;
            endcase
            case (t_state)
                T_IDLE:  t_next_state = trsf_ena ? T_READ : T_IDLE;
                // T_IDLE:  t_next_state = (trsf_ena & |cur_buff_tail) ? T_READ : T_IDLE;
                T_READ:  t_next_state = T_CLER;
                T_CLER:  t_next_state = T_WRIT;
                T_WRIT:  t_next_state = o_trsf_done ? T_IDLE : T_READ;
                default: t_next_state = T_IDLE;
            endcase
        end

    assign ram_i_wrn      = ~((b_state == B_CLER | b_state == B_WRTE) |
                              (f_state == F_READ & i_feed_clear) |
                              (t_state == T_CLER | t_state == T_WRIT));
    assign ram_i_addr     = feed_ena ? feed_ptr :
                            buff_ena ? ((b_state == B_FIND | b_state == B_CLER) ? find_ptr : buff_ptr) :
                            trsf_ena ? (t_state == T_READ ? cur_buff_tail : cur_feed_tail) :
                            {BUF_ADDR_WIDTH{1'b0}};
    assign ram_i_data     = (feed_ena | b_state == B_CLER) ? {(3*`WMU_WL+1){1'b0}} :
                            trsf_ena ? (t_state == T_WRIT ? trsf_tag_wme : `ZERO(3*`WMU_WL+1)) :
                            {i_del_add, i_chng_wme};
    assign buf_ram_i_wrn  = ram_i_wrn;
    assign buf_ram_i_addr = ram_i_addr;
    assign buf_ram_i_data = ram_i_data;
    assign ram_o_del_add  = buf_ram_o_data[3*`WMU_WL];
    assign ram_o_wme      = buf_ram_o_data[3*`WMU_WL-1 : 0];

endmodule
