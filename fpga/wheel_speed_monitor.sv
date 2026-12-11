// wheel_speed_monitor.sv
// Author: Ken Tu, E155 Final Project
// Purpose: Measure all four wheel speeds from one encoder channel per
//          motor (channel B; channel A unwired, so magnitude only).
//          Each asynchronous encoder pin is synchronized and edge-detected
//          by a quadrature_encoder (both edges pulse, so the 25GA-370's
//          120 PPR becomes 240 ticks/rev); speed_monitor counts the ticks
//          per wheel in a shared 100 ms gate window, so rev/s =
//          tick_count / 24 (computed on the MCU, not here).
//
// Wheel ordering matches motor_vector (alpha most significant):
//     quad_encoder[3] = alpha (P4)    tick_count[63:48]
//     quad_encoder[2] = beta  (P48)   tick_count[47:32]
//     quad_encoder[1] = gamma (P47)   tick_count[31:16]
//     quad_encoder[0] = delta (P2)    tick_count[15:0]

`timescale 1ns/1ps
module wheel_speed_monitor
    (input  logic        clk,
     input  logic [3:0]  quad_encoder,  // encoder B per wheel, alpha..delta
     output logic [63:0] tick_count,    // {alpha, beta, gamma, delta} x 16
     output logic [7:0]  sample_seq);   // increments every 100 ms window

    logic [3:0] enc_tick;

    genvar g;
    generate
        for (g = 0; g < 4; g++) begin : gen_enc
            // quadrature_encoder's reset is active-high and only clears its
            // free-running counters, which are unused here -- tie it off;
            // only the synchronized edge tick matters.
            quadrature_encoder encoder (
                .clk                (clk),
                .reset              (1'b0),
                .curr_quad_encoder_x(quad_encoder[g]),
                .quad_encoder_tick  (enc_tick[g]));
        end
    endgenerate

    speed_monitor speed (
        .clk(clk), .rst_n(1'b1), .tick(enc_tick),
        .tick_count(tick_count), .sample_seq(sample_seq));

endmodule
