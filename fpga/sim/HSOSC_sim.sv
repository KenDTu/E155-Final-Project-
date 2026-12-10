// HSOSC_sim.sv
// SIMULATION ONLY - do not add to the Radiant/Jacquard build.
// Stand-in for the iCE40 HSOSC primitive: 48 MHz divided by 2^CLKHF_DIV.
`timescale 1ns/1ps
module HSOSC #(parameter CLKHF_DIV = 2'b00)
    (input logic CLKHFPU, input logic CLKHFEN, output logic CLKHF);
    real half_period = 10.4167 * (1 << CLKHF_DIV);   // 48 MHz -> 10.4 ns half period
    initial CLKHF = 1'b0;
    always #(half_period) CLKHF = ~CLKHF;
endmodule
