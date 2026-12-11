// robot_tb.sv
// Author: Ivan Jimenez Pineda
// Purpose: Testbench for robot_top. Acts like the STM32: sends SPI packets
//          (mode 0, CE active high) and checks the direction code and PWM
//          duty on every wheel.
//
// The packets come from packets.hex, which is written by the REAL MCU code
// (mcu/lib/fpga_link.c compiled on a PC), so this also checks that the C
// packet builder and the FPGA decoder agree. 14 bytes per packet:
//   0 forward 50 | 1 back 50 (sent with a corrupted checksum) | 2 rotate cw 40
//   3 strafe left 30 | 4 mix 80/40/30 | 5 enable = 0 | 6 rotate ccw 100
//
// Run (iverilog):
//   iverilog -g2012 -o tb.vvp sim/robot_tb.sv sim/HSOSC_sim.sv robot_top.sv \
//            spi_rx.sv mecanum_mixer.sv wheel_driver.sv counter.sv \
//            quadrature_encoder.sv speed_monitor.sv
//
// Encoders (Ken's design: channel A only, one pin per motor, both edges
// counted): alpha toggles every 10 us, beta every 25 us, delta every 20 us,
// gamma stays still. The speed window is shortened to 1 ms with defparam;
// the reply frame is read back on sdo (MISO) exactly like the STM32 does and
// checked: header, checksum, tick counts.
//   vvp tb.vvp            (run from the folder that holds packets.hex)

`timescale 1ns/1ps
module robot_tb;
    localparam int WD = 30_000;                 // short watchdog for simulation (1.25 ms)

    localparam int WIN = 24_000;                // speed window for simulation (1 ms)

    logic       sck = 0, sdi = 0, cs = 0, sdo;
    logic [7:0] motor_vector;
    logic       led_rx, led_drive;
    logic       led_found;
    logic [3:0] quad_encoder = 4'b0;      // encoder channel A per wheel

    robot_top #(.WATCHDOG_CYCLES(WD), .MIN_DUTY(300)) dut (
        .sck(sck), .sdi(sdi), .cs(cs), .quad_encoder(quad_encoder), .sdo(sdo),
        .motor_vector(motor_vector), .led_rx(led_rx), .led_found(led_found),
        .led_drive(led_drive));
    defparam dut.u_speed.WINDOW_CYCLES = WIN;   // 1 ms windows instead of 100 ms

    // speed_monitor's reset is tied off in robot_top: on the iCE40 every
    // flip-flop powers up at 0, so do the same here (simulation only).
    initial begin
        dut.u_speed.window_cnt = 0;
        dut.u_speed.tick_count = 0;
        dut.u_speed.sample_seq = 0;
        for (int i = 0; i < 4; i++) dut.u_speed.count_acc[i] = 0;
    end

    // ---- Simulated encoders: channel A toggles every edge_ns ----
    task automatic encoder(input int w, input int edge_ns);
        forever begin
            #(edge_ns);
            quad_encoder[w] = ~quad_encoder[w];
        end
    endtask
    initial fork
        encoder(3, 10_000);       // alpha: 100 edges per 1 ms window
        encoder(2, 25_000);       // beta : 40 edges per window
        encoder(0, 20_000);       // delta: 50 edges per window
    join_none                     // gamma (1) stays still

    logic [7:0] rx [0:13];        // last frame read on MISO

    logic [7:0] pkts [0:14*7-1];
    initial $readmemh("packets.hex", pkts);

    int errors = 0;

    // ---- SPI master, mode 0, 625 kHz (1.6 us period), MSB first ----
    task automatic spi_byte(input logic [7:0] d, output logic [7:0] r);
        for (int i = 7; i >= 0; i--) begin
            sdi = d[i];  #800;
            sck = 1;     r[i] = sdo;   // master samples MISO on the rising edge
            #800;
            sck = 0;
        end
    endtask

    task automatic send(input int p, input int nbytes, input logic corrupt);
        logic [7:0] r;
        cs = 1; #2000;
        for (int i = 0; i < nbytes; i++) begin
            logic [7:0] d = pkts[14*p + i];
            if (corrupt && i == 13) d = d ^ 8'h01;
            spi_byte(d, r);
            rx[i] = r;
        end
        #2000; cs = 0; #5000;                    // let the FPGA latch it
    endtask

    // ---- Measure one wheel over one PWM period (1000 clocks) ----
    // code: expected 2-bit direction code (2'b00 = expect stopped)
    task automatic check_wheel(input string name, input int idx,
                               input logic [1:0] code, input int duty);
        int on = 0, wrong = 0;
        repeat (1000) begin
            @(posedge dut.clk); #1;
            if (motor_vector[2*idx +: 2] == code && code != 2'b00) on++;
            else if (motor_vector[2*idx +: 2] != 2'b00)            wrong++;
        end
        if (wrong != 0 || on < duty - 3 || on > duty + 3) begin
            $display("  FAIL %-5s expected code %b duty %0d, got on=%0d wrong-code=%0d",
                     name, code, duty, on, wrong);
            errors++;
        end else
            $display("  ok   %-5s code %b duty %0d/1000", name, code, on);
    endtask

    // FWD codes (from rotation_driver_*): alpha 01, beta 10, gamma 01, delta 10
    task automatic check_all(input string what,
                             input logic [1:0] ca, input int da, input logic [1:0] cb, input int db,
                             input logic [1:0] cg, input int dg, input logic [1:0] cd, input int dd);
        $display("%s", what);
        check_wheel("alpha", 3, ca, da);
        check_wheel("beta",  2, cb, db);
        check_wheel("gamma", 1, cg, dg);
        check_wheel("delta", 0, cd, dd);
    endtask

    // ---- Check the reply frame from the last packet ----
    task automatic check_frame(input int ea, input int eb, input int eg, input int ed);
        logic [7:0] sum;
        int c [0:3];
        int e [0:3];
        e[0] = ea; e[1] = eb; e[2] = eg; e[3] = ed;
        sum = 0;
        for (int i = 0; i < 13; i++) sum += rx[i];
        for (int w = 0; w < 4; w++) c[w] = {rx[2 + 2*w], rx[3 + 2*w]};
        $display("raw frame: %h %h %h %h %h %h %h %h %h %h %h %h %h %h", rx[0], rx[1], rx[2], rx[3],
                 rx[4], rx[5], rx[6], rx[7], rx[8], rx[9], rx[10], rx[11], rx[12], rx[13]);
        $display("wheel speed frame: seq %0d  ticks alpha %0d beta %0d gamma %0d delta %0d",
                 rx[1], c[0], c[1], c[2], c[3]);
        if (rx[0] != 8'h5A || sum != rx[13]) begin
            $display("  FAIL header %h checksum %h (expected %h)", rx[0], rx[13], sum);
            errors++;
        end else $display("  ok   header 5A, checksum");
        for (int w = 0; w < 4; w++)
            if (c[w] < e[w] - 1 || c[w] > e[w] + 1) begin
                $display("  FAIL wheel %0d count %0d, expected %0d +- 1", w, c[w], e[w]); errors++;
            end
    endtask

    initial begin
        #20000;

        send(0, 14, 0);
        check_all("forward 50 (all forward, duty 300+50*7=650)",
                  2'b01, 650, 2'b10, 650, 2'b01, 650, 2'b10, 650);
        if (dut.xCenter != 200 || dut.width != 60 || dut.height != 70 || !led_found) begin
            $display("  FAIL bounding box fields x=%0d w=%0d h=%0d found=%b",
                     dut.xCenter, dut.width, dut.height, led_found); errors++;
        end else $display("  ok   bounding box x=%0d y=%0d w=%0d h=%0d id=%0d",
                     dut.xCenter, dut.yCenter, dut.width, dut.height, dut.id);

        send(1, 14, 1);
        check_all("bad checksum -> ignored, still forward 50",
                  2'b01, 650, 2'b10, 650, 2'b01, 650, 2'b10, 650);

        send(2, 14, 0);
        check_all("rotate clockwise 40 (left wheels fwd, right wheels back, 580)",
                  2'b01, 580, 2'b01, 580, 2'b01, 580, 2'b01, 580);

        send(3, 14, 0);
        check_all("strafe left 30 (alpha/delta back, beta/gamma fwd, 510) = Ken's 'left'",
                  2'b10, 510, 2'b10, 510, 2'b01, 510, 2'b01, 510);

        send(4, 14, 0);
        check_all("vx=80 vy=40 wz=30 -> speeds 100(clamped)/10/70/90",
                  2'b01, 1000, 2'b10, 370, 2'b01, 790, 2'b10, 930);

        send(5, 14, 0);
        check_all("enable = 0 -> all stopped",
                  2'b00, 0, 2'b00, 0, 2'b00, 0, 2'b00, 0);

        send(6, 14, 0);
        check_all("rotate counter-clockwise 100",
                  2'b10, 1000, 2'b10, 1000, 2'b10, 1000, 2'b10, 1000);

        send(0, 13, 0);
        check_all("short packet (13 bytes) -> ignored, still ccw 100",
                  2'b10, 1000, 2'b10, 1000, 2'b10, 1000, 2'b10, 1000);

        repeat (WD + 100) @(posedge dut.clk);
        check_all("no packets for longer than the watchdog -> all stopped",
                  2'b00, 0, 2'b00, 0, 2'b00, 0, 2'b00, 0);
        if (led_drive) begin $display("  FAIL led_drive still on"); errors++; end

        // Encoders: by now several 1 ms windows have passed
        send(6, 14, 0);
        check_frame(100, 40, 0, 50);
        begin
            logic [7:0] seq1;
            seq1 = rx[1];
            #2_000_000;               // 2 windows later
            send(6, 14, 0);
            check_frame(100, 40, 0, 50);
            if (rx[1] - seq1 != 2 && rx[1] - seq1 != 3) begin
                $display("  FAIL seq went %0d -> %0d over 2 ms", seq1, rx[1]); errors++;
            end else $display("  ok   seq advances once per window (%0d -> %0d)", seq1, rx[1]);
        end

        if (errors == 0) $display("ALL TESTS PASSED");
        else             $display("%0d TEST(S) FAILED", errors);
        $finish;
    end
endmodule
