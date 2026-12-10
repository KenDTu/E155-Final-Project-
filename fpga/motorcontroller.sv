// motorcontroller.sv
// Author: Ken TU
// Email: ktu@g.hmc.edu
// Date of Creation: 11/16/2026
// Purpose: Deliver control signals to the H-bridge for each of the four motor's direction and velocity using a PWM

`timescale 1ns/1ps

// Instantiate Motor Controller for One Motor
// Outputs the PWM signal to the X_enable, and provide each directions motor_vector i.e. which direction each wheel has to spin in order to translate in x-y 
// to the [IN1 IN2], or [IN3 IN4] on the H-bridge
module motorcontroller(
  input logic enable,
  input logic reset,
  //input logic [1:0] direction,   // TODO: which direction is the robot moving? from MCU
  input logic quad_encoder, // inputs the value from a single wheel's quad encoder
  output logic alpha_enable,     // which wheel are we enabling?
  output logic beta_enable,
  output logic gamma_enable,
  output logic delta_enable,
  output logic [7:0] motor_vector, // which wheels rotates in which direction -- alpha, beta, gamma, delta, CW ACW 4x
  output logic quad_encoder_tick // value for when the quad encoder ticks
);

    // =========== HARD CODED VALUES from MCU ===========
    logic [1:0] direction = 2'b00; // forward 00, backward 01, left 10, right 11

    logic rst_n = 1'b1; // reset value
    logic en_n  = 1'b1; // enable value
    logic duty = 32'd10_000; // duty value

    // ============== END OF HARD CODED VALUES =========

    // Value of the PWM to send to H-bridge
    logic vPWM = 1'b0;

    logic pwm_out; // Edit of PWM TODO: DELETE this 

    // Peiod of the PWM signal expressed in clock cycles
    // multiply this value by the clock period to get the value in ns
    logic [31:0] periodLength = 500;

    // pulse width of the PWM signal expressed in clock cycles
    // multiply this value by the clock period to get the value in ns
    logic [31:0] pulseLength = 250;

    // Data variables?
    logic [31:0] counter = 0;

    // NB: integer <=> logic signed [31:0]

    // Internal high-speed oscillator
  	HSOSC #(.CLKHF_DIV(2'b01))
		  hf_osc (.CLKHFPU(1'b1), .CLKHFEN(1'b1), .CLKHF(int_osc));

    // Instantiates counter to clock divide the internal clock
    counter counter_alpha(.clk(int_osc), .reset(reset), .enable(enable));

    // Instantiating rotation_driver_[alpha,..., gamma] to provide direction on motor
    rotation_driver_alpha rotation_driver_alpha(.clk(int_osc), .reset(rst_n), .enable(en_n), .direction(direction), .motor_vector(motor_vector[7:6]));
    rotation_driver_beta rotation_driver_beta(.clk(int_osc), .reset(rst_n), .enable(en_n), .direction(direction), .motor_vector(motor_vector[5:4]));
    rotation_driver_gamma rotation_driver_gamma(.clk(int_osc), .reset(rst_n), .enable(en_n), .direction(direction), .motor_vector(motor_vector[3:2]));
    rotation_driver_delta rotation_driver_delta(.clk(int_osc), .reset(rst_n), .enable(en_n), .direction(direction), .motor_vector(motor_vector[1:0]));

    // Instantiate quadrature encoder which provides rotation data for 4 wheels

    // TODO adjust to do all four wheels -- doing one right now for verification
    quadrature_encoder quadrature_encoder(.clk(int_osc), .reset(rst_n), .curr_quad_encoder_x(quad_encoder), .quad_encoder_tick(quad_encoder_tick));

endmodule
