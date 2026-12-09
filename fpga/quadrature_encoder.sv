// quad_encoder.sv
// Author: Ken TU
// Email: ktu@g.hmc.edu
// Date of Creation: 12/8/2026
// Purpose: To count ticks from the motor's quadrature encoder and the number of ticks from the clk

`timescale 1ns/1ps

module quad_encoder(
  input  logic clk,
  input  logic curr_quad_encoder_x,
  output logic out // TODO: Change the output to something relevant
);

  // Total number of ticks for the int_osc and quad_encoder
  logic [31:0] clk_count; 
  logic [31:0] next_clk_count; 
  logic [31:0] quad_encoder_x_count;

  logic prev_quad_encoder;
  logic meta_quad_encoder;
  logic sync_quad_encoder;

  // Encoder edge detection 
  logic quad_encoder_tick;

  always_comb 
    begin
      // Detect rising and falling edges

      // Increment the clock counter
      next_clk_count <= clk_count + 1; 
      // Increment the quad counter
       next_quad_encoder_x_count = quad_encoder_x_count + quad_encoder_tick;


    end

  always_ff @(posedge clk)
    if (reset) // TODO: Add or logic for when the max number of ticks for the clk_count is reached in 
      begin
        prev_quad_encoder <= 0;
        quad_encoder_x_count <= 0;
      end  
      
    else  
      begin 
        prev_quad_encoder <= curr_quad_encoder_x; // Set the new quad_encoder
          if (curr_quad_encoder_x)
            quad_encoder_x_count <= + quad_encoder_x_count + 1;
      end




    begin
      prev_quad_encoder = 0;

    end 

      // Sequential logic
    always_ff @(posedge clk) begin
        if (reset) begin
            prev_signal <= 0;
            count <= 0;
        end else begin
            prev_signal <= signal_in;

            if (tick)
                count <= count + 1'b1;
        end
    end

endmodule
