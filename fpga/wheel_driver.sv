// wheel_driver.sv
// Author: Ivan Jimenez Pineda
// Purpose: One wheel: signed speed -> direction + PWM on the two L298N inputs.
//          Same output format as Ken's rotation_driver_* modules: the 2-bit
//          direction code is ANDed with the PWM signal, so the motor input
//          pins carry the PWM and the L298N ENA/ENB jumpers stay on.
//
//   speed  > 0 -> FWD code (the direction that drives the robot forward)
//   speed  < 0 -> ~FWD     (reverse)
//   speed == 0 -> 2'b00    (coast)
//
// Duty: |speed| = 1..100 maps to MIN_DUTY..1000 out of 1000, because the
// gearmotors do not turn at all below some duty (static friction).

`timescale 1ns/1ps
module wheel_driver #(parameter logic [1:0] FWD = 2'b01,   // from rotation_driver_* "forward" case
                      parameter int MIN_DUTY = 300)          // out of 1000
    (input  logic              clk,
     input  logic [9:0]        pwm_count,     // shared 0..999 counter
     input  logic signed [7:0] speed,         // -100..100
     output logic [1:0]        motor_vector); // {IN1, IN2} for this motor

    localparam int STEP = (1000 - MIN_DUTY) / 100;   // duty per 1% of speed

    // Stage 1: speed -> magnitude and direction (registered)
    logic [6:0]  mag  = 7'd0;
    logic [1:0]  dir  = 2'b00;
    logic [1:0]  dir2 = 2'b00;

    always_ff @(posedge clk) begin
        mag <= (speed < 0) ? 7'(-speed) : 7'(speed);
        if      (speed > 0) dir <= FWD;
        else if (speed < 0) dir <= ~FWD;
        else                dir <= 2'b00;
    end

    // Stage 1b: magnitude -> duty (registered; dir delayed to stay in step)
    logic [10:0] duty = 11'd0;

    always_ff @(posedge clk) begin
        duty <= (mag == 0) ? 11'd0 : 11'(MIN_DUTY + mag * STEP);
        dir2 <= dir;
    end

    // Stage 2: compare with the PWM counter; registered output, so there are
    // no glitches on the H-bridge inputs
    always_ff @(posedge clk)
        motor_vector <= dir2 & {2{({1'b0, pwm_count} < duty)}};

endmodule
