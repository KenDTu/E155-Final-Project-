// spi_rx.sv
// Author: Ivan Jimenez Pineda
// Purpose: SPI receiver (FPGA = SPI peripheral) for the packet the STM32
//          sends in mcu/lib/fpga_link.c.
//
// SPI format:
//   * Mode 0 (CPOL = 0, CPHA = 0): the MCU changes MOSI on the falling edge
//     of SCK, the FPGA samples it on the rising edge. MSB first.
//   * cs is ACTIVE HIGH (PA11), held high for the whole packet (Lab 6 style).
//   * A packet is only accepted if exactly NBITS rising SCK edges happened
//     while cs was high.
//
// Instead of clocking logic from SCK, the three SPI inputs are synchronized
// into the FPGA clock domain (2 flip-flops each) and SCK edges are detected
// there. This works because clk (24 MHz) is much faster than SCK (625 kHz,
// ~38 samples per SCK period) and keeps the design in one clock domain.

`timescale 1ns/1ps
module spi_rx #(parameter NBITS = 112)
    (input  logic             clk,          // FPGA clock (24 MHz HSOSC)
     input  logic             sck,          // SPI clock from MCU (PB3)
     input  logic             sdi,          // MOSI from MCU (PB5)
     input  logic             cs,           // chip enable from MCU (PA11), active high
     output logic             packet_valid, // 1-clk pulse when a full packet arrived
     output logic [NBITS-1:0] packet);      // last complete packet (MSB = first bit sent)

    // Synchronizers: [0] may be metastable, [1] is safe, [2] is the previous value
    logic [2:0] sck_s = 3'b000;
    logic [2:0] cs_s  = 3'b000;
    logic [1:0] sdi_s = 2'b00;

    always_ff @(posedge clk) begin
        sck_s <= {sck_s[1:0], sck};
        cs_s  <= {cs_s[1:0],  cs};
        sdi_s <= {sdi_s[0],   sdi};
    end

    logic sck_rise, cs_rise, cs_fall, cs_active;
    assign sck_rise  =  sck_s[1] & ~sck_s[2];
    assign cs_rise   =  cs_s[1]  & ~cs_s[2];
    assign cs_fall   = ~cs_s[1]  &  cs_s[2];
    assign cs_active =  cs_s[1];

    // Shift register and bit counter
    logic [NBITS-1:0] shift = '0;
    logic [7:0]       count = 8'd0;          // enough for NBITS <= 254

    always_ff @(posedge clk) begin
        packet_valid <= 1'b0;

        if (cs_rise) begin
            count <= 8'd0;                                  // new packet starts
        end else if (cs_active && sck_rise) begin
            shift <= {shift[NBITS-2:0], sdi_s[1]};          // MSB first
            if (count != 8'hFF) count <= count + 8'd1;
        end

        if (cs_fall && (count == NBITS)) begin              // packet finished
            packet       <= shift;
            packet_valid <= 1'b1;
        end
    end

endmodule
