// pwm.sv
// Author: Ken TU
// Email: ktu@g.hmc.edu
// Date of Creation: 12/01/2026
// Purpose: To supply the PWM voltage using the counter logic

`timescale 1 ns/1 ps
module pwm #(parameter counterWidth = 32, parameter max = 10_000_000)
  (input  logic clk,           // instantiated with int_osc
   input  logic reset,
   input  logic enable,
   input  logic [counterWidth-1:0] duty,
   output logic enable_hbridge // Drives the enable pin on the H bridge via the gate of the PMOS
  );
    
    logic [counterWidth-1:0] counter; 

    counter #(.counterWidth(counterWidth), .max(max)) counter_motor_enable (.clk(clk), .reset(reset), .enable(enable), .counter(counter));

    assign enable_hbridge = (counter < duty);

endmodule
