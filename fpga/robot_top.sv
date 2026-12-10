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
//
// ---------------------------------------------------------------------------
// WHEEL SPEED TELEMETRY (added 10 Dec 2026, Ken):
//   * One encoder channel (A) per motor: quad_encoder[3]=alpha (P4),
//     [2]=beta (P48), [1]=gamma (P47), [0]=delta (P2). Channel B unwired,
//     so speed is magnitude-only (sign comes from the commanded direction).
//   * quadrature_encoder x4 synchronizes each pin and pulses on BOTH edges;
//     speed_monitor counts ticks per wheel in a shared 100 ms window.
//     25GA-370: 120 PPR on the output shaft, both edges = 240 ticks/rev,
//     so rev/s = tick_count / 24 (computed on the MCU, not here).
//   * Serial data out: sdo (P12 -> STM32 PB4 MISO, SW7 switch 7 ON) shifts
//     a 14-byte telemetry frame back to the STM32 during the same transfer
//     that brings the command packet in (SPI is full duplex):
//       byte 0      0x5A header
//       byte 1      sample_seq (increments every 100 ms window)
//       bytes 2-3   alpha tick_count   bytes 4-5  beta tick_count
//       bytes 6-7   gamma tick_count   bytes 8-9  delta tick_count
//       byte 10     {link_alive, drive_ok, found, enable, 4'b0000}
//       bytes 11-12 reserved (0)
//       byte 13     checksum = low byte of sum of bytes 0..12
//     The frame is loaded when CE rises and shifted out MSB first, changing
//     on SCK falling edges (mode 0: master samples on rising edges).
//     NOTE: the counts in a frame are the last completed 100 ms window;
//     sample_seq lets the MCU tell fresh samples from repeats.
// ---------------------------------------------------------------------------

`timescale 1ns/1ps
module robot_top #(parameter int WATCHDOG_CYCLES = 4_800_000,  // 200 ms at 24 MHz
                   parameter int MIN_DUTY        = 300)        // out of 1000
    (input  logic       sck,           // P21 <- PB3  (SCK)
     input  logic       sdi,           // P10 <- PB5  (MOSI)
     input  logic       cs,            // P20 <- PA11 (CE, active high)
     input  logic [3:0] quad_encoder,  // encoder A: [3]=alpha P4, [2]=beta P48,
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

    // =======================================================================
    // Wheel speed telemetry (added 10 Dec 2026)
    // =======================================================================

    // Encoder edge detectors, one per wheel (synchronizer + both-edge tick).
    // quadrature_encoder's reset is active-high; robot_top has no reset, so
    // tie it off -- its free-running counters are unused, only tick matters.
    logic [3:0] enc_tick;
    genvar g;
    generate
        for (g = 0; g < 4; g++) begin : gen_enc
            quadrature_encoder u_enc (
                .clk                (clk),
                .reset              (1'b0),
                .curr_quad_encoder_x(quad_encoder[g]),
                .quad_encoder_tick  (enc_tick[g]));
        end
    endgenerate

    // Tick counting over a shared 100 ms window (gate-window method).
    // tick_count = {alpha, beta, gamma, delta} x 16 bits.
    logic [63:0] tick_count;
    logic [7:0]  sample_seq;
    speed_monitor u_speed (
        .clk(clk), .rst_n(1'b1), .tick(enc_tick),
        .tick_count(tick_count), .sample_seq(sample_seq));

    // ---- Telemetry frame (combinational build, latched at CE rise) ----
    logic [7:0] t [0:13];
    always_comb begin
        t[0]  = 8'h5A;
        t[1]  = sample_seq;
        t[2]  = tick_count[63:56];   // alpha hi
        t[3]  = tick_count[55:48];   // alpha lo
        t[4]  = tick_count[47:40];   // beta hi
        t[5]  = tick_count[39:32];   // beta lo
        t[6]  = tick_count[31:24];   // gamma hi
        t[7]  = tick_count[23:16];   // gamma lo
        t[8]  = tick_count[15:8];    // delta hi
        t[9]  = tick_count[7:0];     // delta lo
        t[10] = {link_alive, drive_ok, found, enable, 4'b0000};
        t[11] = 8'h00;
        t[12] = 8'h00;
        t[13] = 8'h00;
        for (int i = 0; i < 13; i++) t[13] = t[13] + t[i];
    end

    // ---- Serial data out: shift the frame to the STM32 during the packet ----
    // Own synchronizers for SCK/CE (spi_rx keeps its internal). Mode 0:
    // load at CE rise so the MSB is ready before the first SCK rising edge,
    // then shift on SCK falling edges (master samples on rising edges).
    logic [2:0] sck_s = 3'b000, cs_s = 3'b000;
    always_ff @(posedge clk) begin
        sck_s <= {sck_s[1:0], sck};
        cs_s  <= {cs_s[1:0],  cs};
    end
    logic sck_fall, cs_rise;
    assign sck_fall = ~sck_s[1] &  sck_s[2];
    assign cs_rise  =  cs_s[1]  & ~cs_s[2];

    logic [111:0] tx_shift = '0;
    always_ff @(posedge clk) begin
        if (cs_rise)
            tx_shift <= {t[0], t[1], t[2], t[3], t[4], t[5], t[6],
                         t[7], t[8], t[9], t[10], t[11], t[12], t[13]};
        else if (cs_s[1] && sck_fall)
            tx_shift <= {tx_shift[110:0], 1'b0};
    end
    assign sdo = tx_shift[111];

endmodule
