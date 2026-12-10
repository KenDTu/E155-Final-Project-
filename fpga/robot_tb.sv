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
//            spi_rx.sv packet_decoder.sv watchdog.sv drive_gate.sv \
//            mecanum_drive.sv mecanum_mixer.sv wheel_driver.sv counter.sv \
//            wheel_speed_monitor.sv quadrature_encoder.sv speed_monitor.sv \
//            telemetry_tx.sv
//   vvp tb.vvp            (run from the folder that holds packets.hex)

`timescale 1ns/1ps
module robot_tb;
    localparam int WD = 30_000;                 // short watchdog for simulation (1.25 ms)

    logic       sck = 0, sdi = 0, cs = 0;
    logic [7:0] motor_vector;
    logic       led_rx, led_found, led_drive;

    robot_top #(.WATCHDOG_CYCLES(WD), .MIN_DUTY(300)) dut (
        .sck(sck), .sdi(sdi), .cs(cs), .quad_encoder(4'b0000), .sdo(),
        .motor_vector(motor_vector),
        .led_rx(led_rx), .led_found(led_found), .led_drive(led_drive));

    logic [7:0] pkts [0:14*7-1];
    initial $readmemh("packets.hex", pkts);

    int errors = 0;

    // ---- SPI master, mode 0, 625 kHz (1.6 us period), MSB first ----
    task automatic spi_byte(input logic [7:0] d);
        for (int i = 7; i >= 0; i--) begin
            sdi = d[i];  #800;
            sck = 1;     #800;
            sck = 0;
        end
    endtask

    task automatic send(input int p, input int nbytes, input logic corrupt);
        cs = 1; #2000;
        for (int i = 0; i < nbytes; i++) begin
            logic [7:0] d = pkts[14*p + i];
            if (corrupt && i == 13) d = d ^ 8'h01;
            spi_byte(d);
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

    initial begin
        #20000;

        send(0, 14, 0);
        check_all("forward 50 (all forward, duty 300+50*7=650)",
                  2'b01, 650, 2'b10, 650, 2'b01, 650, 2'b10, 650);
        if (dut.decoder.xCenter != 200 || dut.decoder.width != 60 || dut.decoder.height != 70 || !led_found) begin
            $display("  FAIL bounding box fields x=%0d w=%0d h=%0d found=%b",
                     dut.decoder.xCenter, dut.decoder.width, dut.decoder.height, led_found); errors++;
        end else $display("  ok   bounding box x=%0d y=%0d w=%0d h=%0d id=%0d",
                     dut.decoder.xCenter, dut.decoder.yCenter, dut.decoder.width, dut.decoder.height, dut.decoder.id);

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

        if (errors == 0) $display("ALL TESTS PASSED");
        else             $display("%0d TEST(S) FAILED", errors);
        $finish;
    end
endmodule
