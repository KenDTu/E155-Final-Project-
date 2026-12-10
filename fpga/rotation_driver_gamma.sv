// rotation_driver_gamma.sv
// Author: Ken TU
// Email: ktu@g.hmc.edu
// Date of Creation: 11/18/2026
// Purpose: Decides the rotation direction e.g. CW/ACW based on direction input

`timescale 1ns/1ps
module rotation_driver_gamma #(parameter counterWidth = 32, parameter max = 1000, parameter duty = 1000)
  (input logic clk,
   input logic enable,
   input logic reset,
   input logic [1:0] direction,
   output logic [1:0] motor_vector
  );

    logic pwm_signal; // pwm signal 

		logic [1:0] pwm_logic; // pwm signal with 11 for on and 00 for off to be & -ed with the motor vector

    logic [counterWidth-1:0] counter;

    counter #(.counterWidth(counterWidth), .max(max)) pwm_out(.clk(clk), .reset(reset), .enable(enable), .counter(counter));

    assign pwm_signal = (counter < duty);

		always_comb
				case(pwm_signal)
						1'b1:  pwm_logic = 2'b11;
						1'b0:  pwm_logic = 2'b00;
						default: pwm_logic = 2'b00;
				endcase

    always_comb
        case(direction) // SET to GAMMA -- motor_vec = CW ACW
            2'b00:  motor_vector = 2'b10 & pwm_logic; // forward
            2'b01:  motor_vector = 2'b01 & pwm_logic; // backwards 
            2'b10:  motor_vector = 2'b01 & pwm_logic; // left
            2'b11:  motor_vector = 2'b10 & pwm_logic; // right.    
            default: motor_vector = 2'b00;
        endcase

endmodule
