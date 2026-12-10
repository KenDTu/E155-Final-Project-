// speed_monitor.sv
// Author: Ken TU (with Muse)
// Date of Creation: 12/10/2026
// Purpose: Measure each wheel's speed by counting quadrature-encoder ticks
//          inside a fixed time window derived from the internal oscillator.
//
// How it works (gate-window method):
//   - One shared window timer counts WINDOW_CYCLES of the 24 MHz int_osc
//     (default 2,400,000 cycles = 100 ms), so all four wheels are measured
//     over exactly the same interval.
//   - Each wheel has its own tick accumulator.
//   - At the end of the window all four counts latch together into
//     tick_count, sample_seq increments (so the ESP32 can tell fresh
//     samples from repeats), and the accumulators restart from zero.
//
// Wheel ordering matches motor_vector (alpha most significant):
//     tick[3] = alpha   tick_count[63:48]
//     tick[2] = beta    tick_count[47:32]
//     tick[1] = gamma   tick_count[31:16]
//     tick[0] = delta   tick_count[15:0]
//
// The FPGA deliberately does NOT compute rev/s -- it sends raw tick counts
// and the ESP32 does the arithmetic, per wheel:
//     rev/s = tick_count / (ticks_per_rev * window_seconds)
// For the 25GA-370 (120 PPR on the output shaft, and quadrature_encoder
// counts BOTH edges of channel A, so 240 ticks per output revolution):
//     rev/s = tick_count / (240 * 0.100) = tick_count / 24
//     rpm   = tick_count * 2.5
//
// Each `tick` input must be a clean 1-cycle pulse, which is what
// quadrature_encoder's quad_encoder_tick output provides.

`timescale 1ns/1ps

module speed_monitor #(
    parameter int WINDOW_CYCLES = 2_400_000   // 100 ms at 24 MHz
) (
    input  logic        clk,         // int_osc, 24 MHz
    input  logic        rst_n,
    input  logic [3:0]  tick,        // 1-cycle pulse per encoder edge, per wheel
    output logic [63:0] tick_count,  // {alpha, beta, gamma, delta} x 16 bits
    output logic [7:0]  sample_seq   // increments once per window
);

    logic [31:0] window_cnt;
    logic [15:0] count_acc [3:0];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            window_cnt <= '0;
            tick_count <= '0;
            sample_seq <= '0;
            for (int i = 0; i < 4; i++)
                count_acc[i] <= '0;
        end else if (window_cnt == WINDOW_CYCLES - 1) begin
            // Window complete: latch all four wheels together (including a
            // tick landing exactly on the boundary cycle), restart, and
            // mark a fresh sample.
            window_cnt <= '0;
            sample_seq <= sample_seq + 1'b1;
            for (int i = 0; i < 4; i++) begin
                tick_count[16*i +: 16] <= count_acc[i] + (tick[i] ? 16'd1 : 16'd0);
                count_acc[i]           <= '0;
            end
        end else begin
            window_cnt <= window_cnt + 1'b1;
            for (int i = 0; i < 4; i++)
                if (tick[i])
                    count_acc[i] <= count_acc[i] + 1'b1;
        end
    end

endmodule
