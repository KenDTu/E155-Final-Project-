// mecanum_drive.sv
// Author: Ivan Jimenez Pineda and Ken Tu, E155 Final Project
// Purpose: Body velocity (vx, vy, wz) -> four registered wheel speeds.
//          The inverse kinematics live in mecanum_mixer (combinational);
//          this wrapper registers its outputs so the wheel drivers see
//          clean, synchronous speed values.

`timescale 1ns/1ps
module mecanum_drive
    (input  logic        clk,
     input  logic signed [7:0] cmd_vx, cmd_vy, cmd_wz,
     output logic signed [7:0] speed_alpha, speed_beta,
                               speed_gamma, speed_delta);

    logic signed [7:0] mix_alpha, mix_beta, mix_gamma, mix_delta;

    mecanum_mixer mixer (
        .vx(cmd_vx), .vy(cmd_vy), .wz(cmd_wz),
        .alpha(mix_alpha), .beta(mix_beta),
        .gamma(mix_gamma), .delta(mix_delta));

    initial begin
        speed_alpha = 8'sd0;  speed_beta  = 8'sd0;
        speed_gamma = 8'sd0;  speed_delta = 8'sd0;
    end

    always_ff @(posedge clk) begin
        speed_alpha <= mix_alpha;
        speed_beta  <= mix_beta;
        speed_gamma <= mix_gamma;
        speed_delta <= mix_delta;
    end

endmodule
