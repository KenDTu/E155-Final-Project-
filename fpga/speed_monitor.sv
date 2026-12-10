// speed_monitor.sv
// Author: Ken TU (with Muse)
// Date of Creation: 12/10/2026
// Purpose: Measure motor speed by counting quadrature-encoder ticks inside
//          a fixed time window derived from the internal oscillator.
//
// How it works (gate-window method):
//   - A window timer counts WINDOW_CYCLES of the 24 MHz int_osc
//     (default 2,400,000 cycles = 100 ms).
//   - Every encoder tick pulse during the window increments a counter.
//   - At the end of the window the count is latched into tick_count,
//     sample_seq increments (so the ESP32 can tell fresh samples from
//     repeats), and the counter restarts from zero.
//
// The FPGA deliberately does NOT compute rev/s -- it sends the raw tick
// count and the ESP32 does the arithmetic:
//     rev/s = tick_count / (ticks_per_rev * window_seconds)
// For the 25GA-370 (120 PPR on the output shaft, and quadrature_encoder
// counts BOTH edges of channel A, so 240 ticks per output revolution):
//     rev/s = tick_count / (240 * 0.100) = tick_count / 24
//     rpm   = tick_count * 2.5
//
// `tick` must be a clean 1-cycle pulse, which is what quadrature_encoder's
// quad_encoder_tick output provides (synchronizer + edge detect).

`timescale 1ns/1ps

module speed_monitor #(
    parameter int WINDOW_CYCLES = 2_400_000   // 100 ms at 24 MHz
) (
    input  logic        clk,         // int_osc, 24 MHz
    input  logic        rst_n,
    input  logic        tick,        // 1-cycle pulse per encoder edge
    output logic [15:0] tick_count,  // ticks in the last completed window
    output logic [7:0]  sample_seq   // increments once per window
);

    logic [31:0] window_cnt;
    logic [15:0] count_acc;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            window_cnt <= '0;
            count_acc  <= '0;
            tick_count <= '0;
            sample_seq <= '0;
        end else if (window_cnt == WINDOW_CYCLES - 1) begin
            // Window complete: latch (including a tick landing exactly on
            // the boundary cycle), restart, mark a fresh sample.
            window_cnt <= '0;
            tick_count <= count_acc + (tick ? 16'd1 : 16'd0);
            count_acc  <= '0;
            sample_seq <= sample_seq + 1'b1;
        end else begin
            window_cnt <= window_cnt + 1'b1;
            if (tick)
                count_acc <= count_acc + 1'b1;
        end
    end

endmodule
