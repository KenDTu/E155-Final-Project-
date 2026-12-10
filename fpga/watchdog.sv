// watchdog.sv
// Author: Ivan Jimenez Pineda and Ken Tu, E155 Final Project
// Purpose: Dead-man's switch for the SPI link. link_alive stays high only
//          while good packets keep arriving; if none arrives for
//          WATCHDOG_CYCLES clocks (200 ms at 24 MHz), link_alive falls and
//          the drive gate stops the motors (MCU reset, halted in the
//          debugger, cable unplugged...).
//
// Built from the reused counter module (counter.sv): the counter is reset
// by every good packet and strobe-enabled only while the link is alive,
// so it saturates instead of wrapping once the watchdog expires.

`timescale 1ns/1ps
module watchdog #(parameter int WATCHDOG_CYCLES = 4_800_000)  // 200 ms at 24 MHz
    (input  logic clk,
     input  logic good_packet,   // 1-cycle pulse per accepted packet
     output logic link_alive);

    logic [22:0] count;          // 2^23 > 4.8 M

    counter #(.counterWidth(23), .max(23'h7FFFFF)) watchdog_counter
        (.clk(clk), .reset(~good_packet), .enable(link_alive), .counter(count));

    initial link_alive = 1'b0;
    always_ff @(posedge clk)
        link_alive <= (count < WATCHDOG_CYCLES);

endmodule
