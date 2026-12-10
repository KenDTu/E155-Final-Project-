// packet_decoder.sv
// Author: Ivan Jimenez Pineda and Ken Tu, E155 Final Project
// Purpose: Decode one 14-byte command packet from spi_rx: verify the 0xA5
//          header and checksum, and latch the command fields. Packets with
//          a wrong header or checksum are ignored, so the outputs always
//          hold the latest GOOD command.
//
// Packet (14 bytes, MSB first), built in mcu/lib/fpga_link.c:
//   byte 0      0xA5 header
//   byte 1      {found, enable, id[5:0]}
//   bytes 2-9   xCenter, yCenter, width, height (16 bits each, high byte first)
//   bytes 10-12 vx, vy, wz (signed, -100..100)
//   byte 13     checksum = low byte of sum of bytes 0..12

`timescale 1ns/1ps
module packet_decoder
    (input  logic        clk,
     input  logic        packet_valid,  // 1-cycle pulse from spi_rx
     input  logic [111:0] packet,       // byte 0 = first sent = MSBs
     output logic        good_packet,   // 1-cycle pulse: header+checksum OK
     output logic        found,
     output logic        enable,
     output logic [5:0]  id,
     output logic [15:0] xCenter, yCenter, width, height,
     output logic signed [7:0] vx, vy, wz,
     output logic        rx_toggle);    // toggles on every good packet (LED)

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

    assign good_packet = valid_d[1] && (b[0] == 8'hA5) && (sum == b[13]);

    // ---- Latest good command ----
    initial begin
        found = 1'b0;  enable = 1'b0;  id = 6'd0;
        xCenter = 16'd0;  yCenter = 16'd0;  width = 16'd0;  height = 16'd0;
        vx = 8'sd0;  vy = 8'sd0;  wz = 8'sd0;
        rx_toggle = 1'b0;
    end

    always_ff @(posedge clk) begin
        if (good_packet) begin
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
        end
    end

endmodule
