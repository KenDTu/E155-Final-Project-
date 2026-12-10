// drive_gate.sv
// Author: Ivan Jimenez Pineda and Ken Tu, E155 Final Project
// Purpose: Safety gate between the decoded command and the mecanum mixer.
//          The body-velocity command passes through only while the MCU has
//          enabled the motors (SW2) AND the SPI link is alive; otherwise
//          the command is zeroed. Outputs are registered so every path
//          stays short enough for 24 MHz.

`timescale 1ns/1ps
module drive_gate
    (input  logic        clk,
     input  logic        enable,      // from the latest good packet
     input  logic        link_alive,  // from the watchdog
     input  logic signed [7:0] vx, vy, wz,
     output logic        drive_ok,
     output logic signed [7:0] cmd_vx, cmd_vy, cmd_wz);

    initial begin
        drive_ok = 1'b0;
        cmd_vx = 8'sd0;  cmd_vy = 8'sd0;  cmd_wz = 8'sd0;
    end

    always_ff @(posedge clk) begin
        drive_ok <= enable & link_alive;
        cmd_vx   <= drive_ok ? vx : 8'sd0;
        cmd_vy   <= drive_ok ? vy : 8'sd0;
        cmd_wz   <= drive_ok ? wz : 8'sd0;
    end

endmodule
