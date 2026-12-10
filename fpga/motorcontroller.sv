// motorcontroller.sv
// Author: Ken TU
// Email: ktu@g.hmc.edu
// Date of Creation: 11/16/2026
// Purpose: Deliver control signals to the H-bridge for each of the four motor's
//          direction and velocity using a PWM over an SPI link.

`timescale 1ns/1ps

module motorcontroller #(
    parameter int DATA_W = 8
) (
    input  logic              enable,
    input  logic              reset,
    input  logic              quad_encoder,     // Single wheel quad encoder input
    output logic [7:0]        motor_vector,     // Wheel direction vector (alpha..delta)
    output logic              quad_encoder_tick,

    // SPI 4 lines (FPGA is Master, ESP32 is Slave)
    output logic              spi_sck,          // Pin 18: SCK
    output logic              spi_sdo_mosi,     // Pin 13: MOSI (FPGA -> ESP32)
    input  logic              spi_sdi_miso,     // Pin 12: MISO (ESP32 -> FPGA)
    output logic              spi_cs_n          // Pin 20: Active-low CS_n
);

    // Active-low reset derived from top-level `reset`
    logic              rst_n;
    logic              en_n;
    logic              int_osc;

    // SPI wrapper & FSM interconnect signals
    logic              spi_busy;
    logic              spi_rx_valid;
    logic [DATA_W-1:0] spi_rx_data;
    logic              spi_start;
    logic [DATA_W-1:0] spi_tx_data;
    logic [1:0]        direction;
    logic              cmd_updated;

    assign rst_n = ~reset;
    assign en_n  = enable;

    // Internal high-speed oscillator
    HSOSC #(.CLKHF_DIV(2'b01))
        hf_osc (.CLKHFPU(1'b1), .CLKHFEN(1'b1), .CLKHF(int_osc));

    // SPI physical/SB_SPI wrapper instance
    sb_spi_wrapper #(.DATA_W(DATA_W)) u_sb_spi_wrapper (
        .clk          (int_osc),
        .rst_n        (rst_n),
        .start        (spi_start),
        .tx_data      (spi_tx_data),
        .busy         (spi_busy),
        .rx_valid     (spi_rx_valid),
        .rx_data      (spi_rx_data),
        .spi_sck      (spi_sck),
        .spi_sdo_mosi (spi_sdo_mosi),
        .spi_sdi_miso (spi_sdi_miso),
        .spi_cs_n     (spi_cs_n)
    );

    // Command exchange FSM
    spi_controller_fsm #(.DATA_W(DATA_W)) u_spi_cmd_fsm (
        .clk         (int_osc),
        .rst_n       (rst_n),
        .spi_busy    (spi_busy),
        .spi_rx_valid(spi_rx_valid),
        .spi_rx_data (spi_rx_data),
        .spi_start   (spi_start),
        .spi_tx_data (spi_tx_data),
        .direction   (direction),
        .cmd_updated (cmd_updated)
    );

    // Counter for clock division / PWM timing
    counter counter_alpha (
        .clk    (int_osc),
        .reset  (reset),
        .enable (enable)
    );

    // Wheel rotation drivers
    rotation_driver_alpha rotation_driver_alpha (
        .clk          (int_osc),
        .reset        (rst_n),
        .enable       (en_n),
        .direction    (direction),
        .motor_vector (motor_vector[7:6])
    );
    rotation_driver_beta rotation_driver_beta (
        .clk          (int_osc),
        .reset        (rst_n),
        .enable       (en_n),
        .direction    (direction),
        .motor_vector (motor_vector[5:4])
    );
    rotation_driver_gamma rotation_driver_gamma (
        .clk          (int_osc),
        .reset        (rst_n),
        .enable       (en_n),
        .direction    (direction),
        .motor_vector (motor_vector[3:2])
    );
    rotation_driver_delta rotation_driver_delta (
        .clk          (int_osc),
        .reset        (rst_n),
        .enable       (en_n),
        .direction    (direction),
        .motor_vector (motor_vector[1:0])
    );

    // Quadrature encoder tracker
    quadrature_encoder quadrature_encoder (
        .clk                (int_osc),
        .reset              (rst_n),
        .curr_quad_encoder_x(quad_encoder),
        .quad_encoder_tick  (quad_encoder_tick)
    );

endmodule