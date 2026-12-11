// telemetry_tx.sv
// Author: Ken Tu, E155 Final Project
// Purpose: Serial data out to the STM32. Shifts a 14-byte telemetry frame
//          back on sdo (P12 -> PB4 MISO, SW7 switch 7 ON) during the same
//          SPI transfer that brings the command packet in (full duplex):
//            byte 0      0x5A header
//            byte 1      sample_seq (increments every 100 ms window)
//            bytes 2-3   alpha tick_count   bytes 4-5  beta tick_count
//            bytes 6-7   gamma tick_count   bytes 8-9  delta tick_count
//            byte 10     {link_alive, drive_ok, found, enable, 4'b0000}
//            bytes 11-12 reserved (0)
//            byte 13     checksum = low byte of sum of bytes 0..12
//          The counts are the last completed 100 ms window; sample_seq
//          lets the MCU tell fresh samples from repeats.
//
//          sck/cs are asynchronous inputs, so they are synchronized to clk
//          before edge detection. Mode 0: the frame is loaded when CE
//          rises (MSB ready before the first SCK rising edge) and shifted
//          on SCK falling edges, since the master samples on rising edges.

`timescale 1ns/1ps
module telemetry_tx
    (input  logic        clk,
     input  logic        sck,          // SPI clock from the STM32 (async)
     input  logic        cs,           // chip enable, active high (async)
     input  logic [63:0] tick_count,   // {alpha, beta, gamma, delta} x 16
     input  logic [7:0]  sample_seq,
     input  logic        link_alive,
     input  logic        drive_ok,
     input  logic        found,
     input  logic        enable,
     output logic        sdo);         // serial data out to STM32 MISO

    // ---- Telemetry frame (combinational build, latched at CE rise) ----
    logic [7:0] frame [0:13];
    always_comb begin
        frame[0]  = 8'h5A;
        frame[1]  = sample_seq;
        frame[2]  = tick_count[63:56];   // alpha hi
        frame[3]  = tick_count[55:48];   // alpha lo
        frame[4]  = tick_count[47:40];   // beta hi
        frame[5]  = tick_count[39:32];   // beta lo
        frame[6]  = tick_count[31:24];   // gamma hi
        frame[7]  = tick_count[23:16];   // gamma lo
        frame[8]  = tick_count[15:8];    // delta hi
        frame[9]  = tick_count[7:0];     // delta lo
        frame[10] = {link_alive, drive_ok, found, enable, 4'b0000};
        frame[11] = 8'h00;
        frame[12] = 8'h00;
        frame[13] = 8'h00;
        for (int i = 0; i < 13; i++) frame[13] = frame[13] + frame[i];
    end

    // ---- Synchronize the asynchronous SPI inputs, detect edges ----
    logic [2:0] sck_sync = 3'b000, cs_sync = 3'b000;
    always_ff @(posedge clk) begin
        sck_sync <= {sck_sync[1:0], sck};
        cs_sync  <= {cs_sync[1:0],  cs};
    end

    logic sck_fall, cs_rise;
    assign sck_fall = ~sck_sync[1] &  sck_sync[2];
    assign cs_rise  =  cs_sync[1]  & ~cs_sync[2];

    // ---- Shift register: load at CE rise, shift on SCK falling edges ----
    logic [111:0] tx_shift = '0;
    always_ff @(posedge clk) begin
        if (cs_rise)
            tx_shift <= {frame[0],  frame[1],  frame[2],  frame[3],
                         frame[4],  frame[5],  frame[6],  frame[7],
                         frame[8],  frame[9],  frame[10], frame[11],
                         frame[12], frame[13]};
        else if (cs_sync[1] && sck_fall)
            tx_shift <= {tx_shift[110:0], 1'b0};
    end

    assign sdo = tx_shift[111];

endmodule
