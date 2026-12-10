// robot_top.sv
// Author: Ivan Jimenez Pineda
// Purpose: Top level for the tracking robot.
//   STM32 --SPI--> packet (bounding box + vx/vy/wz) --> checks --> mecanum
//   mixer --> 4 x wheel_driver (direction + PWM) --> L298N inputs.
//
// Packet (14 bytes = 112 bits, MSB first), built in mcu/lib/fpga_link.c:
//   byte 0      0xA5 header
//   byte 1      {found, enable, id[5:0]}
//   bytes 2-9   xCenter, yCenter, width, height (16 bits each, high byte first)
//   bytes 10-12 vx, vy, wz (signed, -100..100)
//   byte 13     checksum = low byte of sum of bytes 0..12
//
// Safety:
//   * Packets with a wrong header, length or checksum are ignored.
//   * Motors only run while enable = 1 (SW2 on the MCU side toggles it).
//   * Watchdog: if no good packet arrives for WATCHDOG_CYCLES (200 ms),
//     the motors stop (MCU reset, halted in the debugger, cable unplugged...).
//
// LEDs (E155 dev board, blue, active high):
//   D6 (P42) led_rx    : toggles on every good packet (blinks at ~10 Hz)
//   D7 (P38) led_found : HuskyLens sees the object
//   D8 (P28) led_drive : FPGA is allowed to drive (enable = 1 and link alive)

`timescale 1ns/1ps
module robot_top #(parameter int WATCHDOG_CYCLES = 4_800_000,  // 200 ms at 24 MHz
                   parameter int MIN_DUTY        = 300)        // out of 1000
    (input  logic       sck,           // P21 <- PB3  (SCK)
     input  logic       sdi,           // P10 <- PB5  (MOSI)
     input  logic       cs,            // P20 <- PA11 (CE, active high)
     output logic [7:0] motor_vector,  // {alpha, beta, gamma, delta} x {IN1, IN2}
     output logic       led_rx,        // P42 -> D6
     output logic       led_found,     // P38 -> D7
     output logic       led_drive);    // P28 -> D8

    // ---- 24 MHz clock from the internal high-speed oscillator (48 MHz / 2) ----
    logic clk;
    HSOSC #(.CLKHF_DIV(2'b01))
        hf_osc (.CLKHFPU(1'b1), .CLKHFEN(1'b1), .CLKHF(clk));

    // ---- SPI receiver ----
    logic         packet_valid;
    logic [111:0] packet;

    spi_rx #(.NBITS(112)) spi (
        .clk(clk), .sck(sck), .sdi(sdi), .cs(cs),
        .packet_valid(packet_valid), .packet(packet));

    // ---- Split the packet into bytes (byte 0 = first sent = MSBs) ----
    logic [7:0] b [0:13];
    always_comb
        for (int i = 0; i < 14; i++) b[i] = packet[111 - 8*i -: 8];

    // Checksum. Pipelined (registered) so the 13-byte adder gets a whole clock
    // cycle: packet only changes once per packet, so we can check it 2 clocks
    // after packet_valid.
    logic [7:0] sum_comb, sum = 8'd0;
    logic [1:0] valid_d = 2'b00;
    always_comb begin
        sum_comb = 8'd0;
        for (int i = 0; i < 13; i++) sum_comb = sum_comb + b[i];
    end
    always_ff @(posedge clk) begin
        sum     <= sum_comb;
        valid_d <= {valid_d[0], packet_valid};
    end

    logic good;
    assign good = valid_d[1] && (b[0] == 8'hA5) && (sum == b[13]);

    // ---- Latest good command (also kept for telemetry / debugging) ----
    logic              found   = 1'b0;
    logic              enable  = 1'b0;
    logic [5:0]        id      = 6'd0;
    logic [15:0]       xCenter = 16'd0, yCenter = 16'd0;
    logic [15:0]       width   = 16'd0, height  = 16'd0;
    logic signed [7:0] vx = 8'sd0, vy = 8'sd0, wz = 8'sd0;
    logic              rx_toggle = 1'b0;
    logic [22:0]       watchdog  = 23'd0;   // 2^23 > 4.8 M
    logic              link_alive = 1'b0;

    always_ff @(posedge clk) begin
        if (good) begin
            found     <= b[1][7];
            enable    <= b[1][6];
            id        <= b[1][5:0];
            xCenter   <= {b[2], b[3]};
            yCenter   <= {b[4], b[5]};
            width     <= {b[6], b[7]};
            height    <= {b[8], b[9]};
            vx        <= b[10];
            vy        <= b[11];
            wz        <= b[12];
            rx_toggle <= ~rx_toggle;
            watchdog  <= 23'd0;
        end else if (link_alive) begin
            watchdog  <= watchdog + 23'd1;
        end
    end

    // ---- Command actually used: zero unless enabled and link alive ----
    // (registered stages keep every path short enough for 24 MHz)
    logic              drive_ok = 1'b0;
    logic signed [7:0] cmd_vx = 8'sd0, cmd_vy = 8'sd0, cmd_wz = 8'sd0;

    always_ff @(posedge clk) begin
        link_alive <= (watchdog < WATCHDOG_CYCLES);
        drive_ok   <= enable & link_alive;
        cmd_vx     <= drive_ok ? vx : 8'sd0;
        cmd_vy     <= drive_ok ? vy : 8'sd0;
        cmd_wz     <= drive_ok ? wz : 8'sd0;
    end

    // ---- Mecanum inverse kinematics (outputs registered) ----
    logic signed [7:0] m_alpha, m_beta, m_gamma, m_delta;
    logic signed [7:0] s_alpha = 8'sd0, s_beta = 8'sd0, s_gamma = 8'sd0, s_delta = 8'sd0;

    mecanum_mixer mixer (
        .vx(cmd_vx), .vy(cmd_vy), .wz(cmd_wz),
        .alpha(m_alpha), .beta(m_beta), .gamma(m_gamma), .delta(m_delta));

    always_ff @(posedge clk) begin
        s_alpha <= m_alpha;
        s_beta  <= m_beta;
        s_gamma <= m_gamma;
        s_delta <= m_delta;
    end

    // ---- Shared PWM counter: 0..999 at 24 MHz -> 24 kHz PWM (Ken's counter) ----
    logic [9:0] pwm_count;
    counter #(.counterWidth(10), .max(999))
        pwm_counter (.clk(clk), .reset(1'b1), .enable(1'b1), .counter(pwm_count));

    // ---- Wheels. FWD codes and motor_vector slices match motorcontroller.sv ----
    wheel_driver #(.FWD(2'b01), .MIN_DUTY(MIN_DUTY)) wheel_alpha (
        .clk(clk), .pwm_count(pwm_count), .speed(s_alpha), .motor_vector(motor_vector[7:6]));
    wheel_driver #(.FWD(2'b10), .MIN_DUTY(MIN_DUTY)) wheel_beta (
        .clk(clk), .pwm_count(pwm_count), .speed(s_beta),  .motor_vector(motor_vector[5:4]));
    wheel_driver #(.FWD(2'b01), .MIN_DUTY(MIN_DUTY)) wheel_gamma (
        .clk(clk), .pwm_count(pwm_count), .speed(s_gamma), .motor_vector(motor_vector[3:2]));
    wheel_driver #(.FWD(2'b10), .MIN_DUTY(MIN_DUTY)) wheel_delta (
        .clk(clk), .pwm_count(pwm_count), .speed(s_delta), .motor_vector(motor_vector[1:0]));

    // ---- LEDs ----
    assign led_rx    = rx_toggle;
    assign led_found = found;
    assign led_drive = drive_ok;

endmodule
