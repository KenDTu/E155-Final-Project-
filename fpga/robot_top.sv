// robot_top.sv
// Authors: Ivan Jimenez Pineda and Ken Tu, E155 Final Project
// Purpose: Top level for the tracking robot. This module contains ONLY
//          instantiated modules and trivial logic (LED assigns) -- all
//          state lives in the submodules, per the E155 HDL specification.
//
// Data flow:
//   STM32 --SPI--> spi_rx --> packet_decoder --> drive_gate
//          --> mecanum_drive --> 4 x wheel_driver --> L298N inputs
//   watchdog supervises the link; if good packets stop for 200 ms the
//   drive gate zeroes the command and the motors stop.
//   Encoders --> wheel_speed_monitor --> telemetry_tx --sdo--> STM32
//   (wheel rev/s for the web page; see telemetry_tx.sv for the frame).
//
// Asynchronous inputs are synchronized inside the modules that consume
// them: spi_rx synchronizes sck/sdi/cs, quadrature_encoder synchronizes
// each encoder pin, telemetry_tx synchronizes sck/cs. The design is
// fully synchronous to the 24 MHz internal oscillator, with strobe
// enables managing the slower rates (24 kHz PWM counter, 100 ms speed
// window). There are no mechanical inputs to the FPGA (the enable
// switch SW2 is read and debounced on the MCU side), so no debouncing
// is needed here.
//
// LEDs (E155 dev board, blue, active high):
//   D6 (P42) led_rx    : toggles on every good packet (blinks at ~10 Hz)
//   D7 (P38) led_found : HuskyLens sees the object
//   D8 (P28) led_drive : FPGA is allowed to drive (enable and link alive)

`timescale 1ns/1ps
module robot_top #(parameter int WATCHDOG_CYCLES = 4_800_000,  // 200 ms at 24 MHz
                   parameter int MIN_DUTY        = 300)        // out of 1000
    (input  logic       sck,           // P21 <- PB3  (SCK)
     input  logic       sdi,           // P10 <- PB5  (MOSI)
     input  logic       cs,            // P20 <- PA11 (CE, active high)
     input  logic [3:0] quad_encoder,  // encoder B: [3]=alpha P4, [2]=beta P48,
                                       //            [1]=gamma P47, [0]=delta P2
     output logic       sdo,           // P12 -> PB4  (MISO, telemetry out)
     output logic [7:0] motor_vector,  // {alpha, beta, gamma, delta} x {IN1, IN2}
     output logic       led_rx,        // P42 -> D6
     output logic       led_found,     // P38 -> D7
     output logic       led_drive);    // P28 -> D8

    // ---- 24 MHz clock from the internal high-speed oscillator (48 MHz / 2) ----
    logic clk;
    HSOSC #(.CLKHF_DIV(2'b01))
        hf_osc (.CLKHFPU(1'b1), .CLKHFEN(1'b1), .CLKHF(clk));

    // ---- SPI receiver: synchronizes sck/sdi/cs, shifts in 112-bit packets ----
    logic         packet_valid;
    logic [111:0] packet;

    spi_rx #(.NBITS(112)) spi (
        .clk(clk), .sck(sck), .sdi(sdi), .cs(cs),
        .packet_valid(packet_valid), .packet(packet));

    // ---- Packet decoder: header/checksum check, latest good command ----
    logic        good_packet, found, enable, rx_toggle;
    logic [5:0]  id;
    logic [15:0] xCenter, yCenter, width, height;
    logic signed [7:0] vx, vy, wz;

    packet_decoder decoder (
        .clk(clk), .packet_valid(packet_valid), .packet(packet),
        .good_packet(good_packet), .found(found), .enable(enable), .id(id),
        .xCenter(xCenter), .yCenter(yCenter), .width(width), .height(height),
        .vx(vx), .vy(vy), .wz(wz), .rx_toggle(rx_toggle));

    // ---- Watchdog: link_alive falls if good packets stop for 200 ms ----
    logic link_alive;

    watchdog #(.WATCHDOG_CYCLES(WATCHDOG_CYCLES)) link_watchdog (
        .clk(clk), .good_packet(good_packet), .link_alive(link_alive));

    // ---- Drive gate: command passes only while enabled and link alive ----
    logic drive_ok;
    logic signed [7:0] cmd_vx, cmd_vy, cmd_wz;

    drive_gate gate (
        .clk(clk), .enable(enable), .link_alive(link_alive),
        .vx(vx), .vy(vy), .wz(wz),
        .drive_ok(drive_ok), .cmd_vx(cmd_vx), .cmd_vy(cmd_vy), .cmd_wz(cmd_wz));

    // ---- Mecanum inverse kinematics -> registered wheel speeds ----
    logic signed [7:0] speed_alpha, speed_beta, speed_gamma, speed_delta;

    mecanum_drive drive (
        .clk(clk), .cmd_vx(cmd_vx), .cmd_vy(cmd_vy), .cmd_wz(cmd_wz),
        .speed_alpha(speed_alpha), .speed_beta(speed_beta),
        .speed_gamma(speed_gamma), .speed_delta(speed_delta));

    // ---- Shared PWM counter: 0..999 at 24 MHz -> 24 kHz PWM (reused counter) ----
    logic [9:0] pwm_count;
    counter #(.counterWidth(10), .max(999))
        pwm_counter (.clk(clk), .reset(1'b1), .enable(1'b1), .counter(pwm_count));

    // ---- Wheels. FWD codes and motor_vector slices match motorcontroller.sv ----
    wheel_driver #(.FWD(2'b01), .MIN_DUTY(MIN_DUTY)) wheel_alpha (
        .clk(clk), .pwm_count(pwm_count), .speed(speed_alpha),
        .motor_vector(motor_vector[7:6]));
    wheel_driver #(.FWD(2'b10), .MIN_DUTY(MIN_DUTY)) wheel_beta (
        .clk(clk), .pwm_count(pwm_count), .speed(speed_beta),
        .motor_vector(motor_vector[5:4]));
    wheel_driver #(.FWD(2'b01), .MIN_DUTY(MIN_DUTY)) wheel_gamma (
        .clk(clk), .pwm_count(pwm_count), .speed(speed_gamma),
        .motor_vector(motor_vector[3:2]));
    wheel_driver #(.FWD(2'b10), .MIN_DUTY(MIN_DUTY)) wheel_delta (
        .clk(clk), .pwm_count(pwm_count), .speed(speed_delta),
        .motor_vector(motor_vector[1:0]));

    // ---- Wheel speed measurement: encoder ticks per 100 ms window ----
    logic [63:0] tick_count;
    logic [7:0]  sample_seq;

    wheel_speed_monitor speed_monitor (
        .clk(clk), .quad_encoder(quad_encoder),
        .tick_count(tick_count), .sample_seq(sample_seq));

    // ---- Telemetry transmitter: shifts the speed frame back to the STM32 ----
    telemetry_tx telemetry (
        .clk(clk), .sck(sck), .cs(cs),
        .tick_count(tick_count), .sample_seq(sample_seq),
        .link_alive(link_alive), .drive_ok(drive_ok),
        .found(found), .enable(enable), .sdo(sdo));

    // ---- LEDs (trivial logic) ----
    assign led_rx    = rx_toggle;
    assign led_found = found;
    assign led_drive = drive_ok;

endmodule
