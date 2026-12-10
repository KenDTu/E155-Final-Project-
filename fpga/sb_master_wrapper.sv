// sb_master_wrapper.sv
// Author: Ken TU
// Email: ktu@g.hmc.edu
// Date of Creation: 12/09/2026
// Purpose: Sets the module to instantiate the SB_SPI block on the FPGA

`timescale 1ns/1ps
module spi_master_wrapper (
    input  logic       clk,        // System clock
    // Internal System Bus Interface (driven by your FSM)
    input  logic       sb_rw,      // 1 = Write to SPI reg, 0 = Read from SPI reg
    input  logic       sb_stb,     // Strobe (active high to initiate bus transfer)
    input  logic [7:0] sb_addr,    // 8-bit register address
    input  logic [7:0] sb_dati,    // 8-bit data written to SPI block
    output logic [7:0] sb_dato,    // 8-bit data read from SPI block
    output logic       sb_ack,     // Bus transfer acknowledge
    // External SPI Pins (connect to top-level FPGA PADs)
    output logic       spi_sck,    // Serial Clock (SCK)
    output logic       spi_mosi,   // Master Out Slave In (MOSI)
    input  logic       spi_miso,   // Master In Slave Out (MISO)
    output logic       spi_cs_n    // Active-Low Chip Select (CS_n)
);

    SB_SPI #(
        .BUS_ADDR74("0b0000")      // Upper 4 bits of system bus address
    ) spi_inst (
        // System Bus Interface
        .SBCLKI   (clk),
        .SBRWI    (sb_rw),
        .SBSTBI   (sb_stb),
        .SBADRI7  (sb_addr[7]),
        .SBADRI6  (sb_addr[6]),
        .SBADRI5  (sb_addr[5]),
        .SBADRI4  (sb_addr[4]),
        .SBADRI3  (sb_addr[3]),
        .SBADRI2  (sb_addr[2]),
        .SBADRI1  (sb_addr[1]),
        .SBADRI0  (sb_addr[0]),
        .SBDATI7  (sb_dati[7]),
        .SBDATI6  (sb_dati[6]),
        .SBDATI5  (sb_dati[5]),
        .SBDATI4  (sb_dati[4]),
        .SBDATI3  (sb_dati[3]),
        .SBDATI2  (sb_dati[2]),
        .SBDATI1  (sb_dati[1]),
        .SBDATI0  (sb_dati[0]),
        .SBDATO7  (sb_dato[7]),
        .SBDATO6  (sb_dato[6]),
        .SBDATO5  (sb_dato[5]),
        .SBDATO4  (sb_dato[4]),
        .SBDATO3  (sb_dato[3]),
        .SBDATO2  (sb_dato[2]),
        .SBDATO1  (sb_dato[1]),
        .SBDATO0  (sb_dato[0]),
        .SBACKO   (sb_ack),

        // Master SPI Pins (to external PADs)
        .SCKO     (spi_sck),
        .MO       (spi_mosi),
        .MI       (spi_miso),
        .MCSNO0   (spi_cs_n),

        // Unused Slave Inputs (tied to inactive states)
        .SI       (1'b0),
        .SCKI     (1'b0),
        .SCSNI    (1'b1)           // Active-low slave CS tied high
    );

endmodule