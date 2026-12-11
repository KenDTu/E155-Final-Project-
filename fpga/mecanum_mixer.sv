// mecanum_mixer.sv
// Author: Ivan Jimenez Pineda
// Purpose: Converts the body velocity command from the MCU into the four
//          mecanum wheel speeds (inverse kinematics).
//
//   vx = forward (+), vy = strafe right (+), wz = rotate clockwise (+)
//
//   front-left  (alpha) = vx + vy + wz
//   front-right (beta)  = vx - vy - wz
//   rear-left   (gamma) = vx - vy + wz
//   rear-right  (delta) = vx + vy - wz
//
// "+" for a wheel means "the direction that drives the robot forward".
// The wheel order matches Ken's rotation_driver_* direction table:
//   forward -> all four forward, left -> alpha/delta back, beta/gamma forward.
// Each sum is clamped to -100..100. 
// 

`timescale 1ns/1ps
module mecanum_mixer
    (input  logic signed [7:0] vx, vy, wz,   // -100..100 from the MCU
     output logic signed [7:0] alpha,        // front-left
     output logic signed [7:0] beta,         // front-right
     output logic signed [7:0] gamma,        // rear-left
     output logic signed [7:0] delta);       // rear-right

    // 10 bits is enough for -300..300
    logic signed [9:0] x, y, w;
    assign x = vx;   // sign-extends
    assign y = vy;
    assign w = wz;

    function automatic logic signed [7:0] clamp100(input logic signed [9:0] v);
        if      (v >  10'sd100) clamp100 =  8'sd100;
        else if (v < -10'sd100) clamp100 = -8'sd100;
        else                    clamp100 =  v[7:0];
    endfunction

    assign alpha = clamp100(x + y + w);
    assign beta  = clamp100(x - y - w);
    assign gamma = clamp100(x - y + w);
    assign delta = clamp100(x + y - w);

endmodule
