`timescale 10ps/1ps
`include "global_param.v"

module Soar_Phase_Ctrl(
    input i_clk,
    input i_rstn,

    input i_next_phase, // enter next phase
    input i_prev_phase, // enter previous phase
    output o_new_cycle, // enter new cycle
    output [2:0] o_phase    // current phase
    );

    localparam INIT = 3'd0, INPUT = 3'd1, ELA1 = 3'd2, DECI = 3'd3, ELA2 = 3'd4, APPL = 3'd5, OUTPUT = 3'd6;
    reg [2:0] phase, next_phase, last_phase;

    always @(posedge i_clk) begin
        if (~i_rstn) begin
            last_phase <= INIT;
            phase <= INIT;
        end else begin
            last_phase <= phase;
            phase <= next_phase;
        end
    end
    always @(*) begin
        case (phase)
            INIT:    next_phase = i_next_phase ? INPUT : INIT;
            INPUT:   next_phase = i_next_phase ? ELA1 : INPUT;
            ELA1:    next_phase = i_next_phase ? DECI : ELA1;
            DECI:    next_phase = i_next_phase ? ELA2 : DECI;
            ELA2:    next_phase = i_next_phase ? APPL : ELA2;
            APPL:    next_phase = i_prev_phase ? ELA2 :
                                  i_next_phase ? OUTPUT : APPL;
            OUTPUT:  next_phase = i_next_phase ? INPUT : OUTPUT;
            default: next_phase = INIT;
        endcase
    end

    assign o_new_cycle = (last_phase == OUTPUT & phase != OUTPUT);
    assign o_phase = phase;
endmodule
