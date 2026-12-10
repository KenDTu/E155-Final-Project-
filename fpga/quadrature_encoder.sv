// quad_encoder.sv
// Author: Ken TU
// Email: ktu@g.hmc.edu
// Date of Creation: 12/8/2026
// Purpose: To count ticks from the motor's quadrature
// encoder and the FPGA's internal oscillator.
//

`timescale 1ns/1ps

module quadrature_encoder(
    input  logic        clk,
    input  logic        reset,
    input  logic        curr_quad_encoder_x,
    output logic [31:0] clk_count,  // The total number of clk ticks within a specific time frame 
    output logic [31:0] quad_encoder_x_count,  // The total number of times that the quadrature encoder has triggered
    output logic quad_encoder_tick // Encoder edge detection
);

    // Next-state variables for both counters
    logic [31:0] next_clk_count;
    logic [31:0] next_quad_encoder_x_count;

    // Encoder synchronization and previous state
    logic prev_quad_encoder;
    logic meta_quad_encoder;
    logic sync_quad_encoder;

    // Encoder edge detection
    // logic quad_encoder_tic;


    // COMBINATIONAL LOGIC
    always_comb begin

        // Detect rising and falling encoder edges
        quad_encoder_tick = sync_quad_encoder ^ prev_quad_encoder;

        // Increment the clock counter every clock cycle
        next_clk_count = clk_count + 1;

        // Increment the encoder counter whenever an edge is detected
        next_quad_encoder_x_count = quad_encoder_x_count + quad_encoder_tick;

    end

    // SEQUENTIAL LOGIC
    always_ff @(posedge clk) begin

        // Two-stage synchronizer
        meta_quad_encoder <= curr_quad_encoder_x;
        sync_quad_encoder <= meta_quad_encoder;

        // Store the previous synchronized encoder state
        prev_quad_encoder <= sync_quad_encoder;

        // Reset both counters
        if (reset) begin
            clk_count            <= 32'd0;
            quad_encoder_x_count <= 32'd0;
        end

        // Otherwise, update both counters
        else begin
            clk_count            <= next_clk_count;
            quad_encoder_x_count <= next_quad_encoder_x_count;
        end

    end

endmodule