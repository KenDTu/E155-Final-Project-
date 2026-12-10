// motorcontroller.sv
// Author: Ken TU
// Email: ktu@g.hmc.edu
// Date of Creation: 11/16/2026
// Purpose: Deliver control signals to the H-bridge for each of the four motor's
//          direction and velocity using a PWM over an SPI link.
//
// RADIANT VERSION: the hand-written sb_spi_wrapper is replaced by
// spi_ip_wrapper (which instantiates the Radiant IP Catalog SPI_I2C module),
// and the SPI pins are now the generated module's dedicated SPI1 pads.
// Everything else is unchanged from the original.
//
// DIRECTION TEST MODES (added 10 Dec 2026): the `direction` feeding the
// rotation drivers normally comes from the ESP32 over SPI. For bench testing
// without the ESP32, set DIR_MODE:
//   DIR_MODE = 0 : normal operation, direction from SPI (default)
//   DIR_MODE = 1 : direction hard-coded to DIR_FORCE (00 / 01 / 10 / 11)
//   DIR_MODE = 2 : direction auto-cycles 00 -> 01 -> 10 -> 11, ~1.4 s each
// The SPI link keeps running in every mode; only the drivers' direction
// source changes. Change the parameter, rebuild, re-upload the .bin.
//
// SPEED TELEMETRY (added 10 Dec 2026): speed_monitor counts encoder ticks
// in a 100 ms window (from int_osc); the count rides back to the ESP32 in
// the 4-byte SPI frame. rev/s = tick_count / 24 (see speed_monitor.sv).
//
// RESET POLARITY FIXES (10 Dec 2026): quadrature_encoder's reset is
// active-HIGH, so it now gets `reset` (it was fed rst_n, which held its
// counters at zero during normal operation). counter's reset is
// active-LOW, so counter_alpha now gets rst_n (it was fed `reset`).

`timescale 1ns/1ps

module motorcontroller #(
    parameter int         DATA_W    = 8,
    parameter int         DIR_MODE  = 0,      // 0=SPI, 1=force DIR_FORCE, 2=auto-cycle
    parameter logic [1:0] DIR_FORCE = 2'b00   // used when DIR_MODE == 1
) (
    input  logic              enable,
    input  logic              reset,
    input  logic              quad_encoder,     // Single wheel quad encoder input
    output logic [7:0]        motor_vector,     // Wheel direction vector (alpha..delta)
    output logic              quad_encoder_tick,

    // SPI (FPGA is Master, ESP32 is Slave) -- dedicated SPI1 pads of the
    // generated SPI_I2C module. spi2_mcs_n_o[0] is the ESP32 chip select.
    inout  wire               spi2_sck_io,
    inout  wire               spi2_mosi_io,
    inout  wire               spi2_miso_io,
    output wire  [3:0]        spi2_mcs_n_o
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
    logic              spi_last;
    logic [1:0]        direction_spi;   // direction received from ESP32
    logic [1:0]        direction;       // direction actually fed to drivers
    logic              cmd_updated;

    // Speed telemetry
    logic [15:0]       tick_count;
    logic [7:0]        sample_seq;

    assign rst_n = ~reset;
    assign en_n  = enable;

    // Internal high-speed oscillator (Radiant name: HSOSC)
    HSOSC #(.CLKHF_DIV(2'b01))
        hf_osc (.CLKHFPU(1'b1), .CLKHFEN(1'b1), .CLKHF(int_osc));

    // ---- Direction source select (test modes) ----
    // Free-running counter for auto-cycle mode. int_osc is 24 MHz, so
    // cycle_count[26:25] steps every 2^25 / 24 MHz ~= 1.4 s.
    logic [26:0] cycle_count;
    always_ff @(posedge int_osc) begin
        if (!rst_n)
            cycle_count <= '0;
        else
            cycle_count <= cycle_count + 1'b1;
    end

    always_comb begin
        case (DIR_MODE)
            1:       direction = DIR_FORCE;
            2:       direction = cycle_count[26:25];
            default: direction = direction_spi;
        endcase
    end

    // SPI via the generated SPI_I2C hard-IP module
    spi_ip_wrapper #(.DATA_W(DATA_W)) u_spi_ip_wrapper (
        .clk          (int_osc),
        .rst_n        (rst_n),
        .start        (spi_start),
        .tx_data      (spi_tx_data),
        .last         (spi_last),
        .busy         (spi_busy),
        .rx_valid     (spi_rx_valid),
        .rx_data      (spi_rx_data),
        .spi2_sck_io  (spi2_sck_io),
        .spi2_mosi_io (spi2_mosi_io),
        .spi2_miso_io (spi2_miso_io),
        .spi2_mcs_n_o (spi2_mcs_n_o)
    );

    // Command + telemetry frame FSM
    spi_controller_fsm #(.DATA_W(DATA_W)) u_spi_cmd_fsm (
        .clk          (int_osc),
        .rst_n        (rst_n),
        .spi_busy     (spi_busy),
        .spi_rx_valid (spi_rx_valid),
        .spi_rx_data  (spi_rx_data),
        .spi_start    (spi_start),
        .spi_tx_data  (spi_tx_data),
        .spi_last     (spi_last),
        .tick_count   (tick_count),
        .sample_seq   (sample_seq),
        .direction    (direction_spi),
        .cmd_updated  (cmd_updated)
    );

    // Counter for clock division / PWM timing
    // (counter's reset is active-LOW, hence rst_n)
    counter counter_alpha (
        .clk    (int_osc),
        .reset  (rst_n),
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

    // Quadrature encoder tracker (synchronizer + edge detect)
    // NOTE: this module's reset is active-HIGH, hence `reset`, not rst_n.
    quadrature_encoder quadrature_encoder (
        .clk                (int_osc),
        .reset              (reset),
        .curr_quad_encoder_x(quad_encoder),
        .quad_encoder_tick  (quad_encoder_tick)
    );

    // Speed measurement: encoder ticks per 100 ms window
    speed_monitor u_speed_monitor (
        .clk        (int_osc),
        .rst_n      (rst_n),
        .tick       (quad_encoder_tick),
        .tick_count (tick_count),
        .sample_seq (sample_seq)
    );

endmodule
