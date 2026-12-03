// rotation_driver_gamma.sv
// Author: Ken TU
// Email: ktu@g.hmc.edu
// Date of Creation: 11/18/2026
// Purpose: Decides the rotation direction e.g. CW/ACW based on direction input

`timescale 1ns/1ps
module rotation_driver_gamma #(parameter counterWidth = 32, parameter max = 1000, parameter duty = 600)
  (input logic clk,
   input logic enable,
   input logic reset,
   input logic [1:0] direction,
   output logic [1:0] motor_vector
  );

    logic pwm_signal; // pwm signal to be & -ed with the motor vector

    logic [counterWidth-1:0] counter;

    counter #(.counterWidth(counterWidth), .max(max)) pwm_out(.clk(clk), .reset(reset), .enable(enable), .counter(counter));

    assign pwm_signal = (counter < duty);

    always_comb
        case(direction) // SET to GAMMA -- motor_vec = CW ACW
            2'b00:  motor_vector = 2'b01 & pwm_signal; // forward
            2'b01:  motor_vector = 2'b10 & pwm_signal; // backwards 
            2'b10:  motor_vector = 2'b01 & pwm_signal; // left
            2'b11:  motor_vector = 2'b10 & pwm_signal; // right.    
            default: motor_vector = 2'b00;
        endcase

endmodule
