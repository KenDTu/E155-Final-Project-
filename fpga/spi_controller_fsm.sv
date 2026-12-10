// spi_controller_fsm.sv  --  COMBINED FILE
// This single file contains BOTH modules, so the file-name mix-up can't
// happen again:
//     1) module spi_controller_fsm  (command + telemetry frame FSM)
//     2) module spi_ip_wrapper      (Radiant SPI_I2C wrapper)
// Save this file OVER the existing spi_controller_fsm.sv in
// "Documents/final project".
//
// UPDATED 10 Dec 2026 for speed telemetry: each SPI frame is now 4 bytes
// inside ONE chip-select window:
//     byte 0: {6'b000000, direction}   (ESP32 returns its command byte here)
//     byte 1: tick_count[15:8]         (encoder ticks in last 100 ms window)
//     byte 2: tick_count[7:0]
//     byte 3: sample_seq               (increments per window; fresh-sample tag)
// The ESP32 sends its direction command during byte 0 and 0x00 during
// bytes 1-3. rev/s = tick_count / 24 for the 25GA-370 (see speed_monitor.sv).
// =====================================================================

// spi_controller_fsm.sv
// Author: Ken TU
// Email: ktu@g.hmc.edu
// Date of Creation: 11/18/2026
// Purpose: This FSM manages starting transfers on the SB_SPI interface, waiting for byte completion,
// and updating direction (and optional PWM parameters) once a valid command frame arrives:

`timescale 1ns/1ps

module spi_controller_fsm #(
    parameter int DATA_W = 8
) (
    input  logic              clk,
    input  logic              rst_n,

    // Control / status to & from SB_SPI wrapper
    input  logic              spi_busy,
    input  logic              spi_rx_valid,
    input  logic [DATA_W-1:0] spi_rx_data,
    output logic              spi_start,
    output logic [DATA_W-1:0] spi_tx_data,
    output logic              spi_last,     // high on the frame's final byte

    // Speed telemetry from speed_monitor
    input  logic [15:0]       tick_count,
    input  logic [7:0]        sample_seq,

    // Decoded motor control outputs
    output logic [1:0]        direction,
    output logic              cmd_updated
);

    typedef enum logic [1:0] {
        S_IDLE,
        S_START,
        S_WAIT_DONE,
        S_APPLY
    } state_t;

    state_t state, next_state;

    logic [1:0]  byte_idx;      // 0..3 within the 4-byte frame
    logic [15:0] frame_count;   // latched at frame start (no torn hi/lo)
    logic [7:0]  frame_seq;
    logic [1:0]  cmd_rx;        // direction bits received during byte 0

    // Next-state logic
    always_comb begin
        next_state = state;
        case (state)
            S_IDLE: begin
                if (!spi_busy)
                    next_state = S_START;
            end
            S_START: begin
                next_state = S_WAIT_DONE;
            end
            S_WAIT_DONE: begin
                if (spi_rx_valid && !spi_busy)
                    next_state = (byte_idx == 2'd3) ? S_APPLY : S_START;
            end
            S_APPLY: begin
                next_state = S_IDLE;
            end
            default: next_state = S_IDLE;
        endcase
    end

    // State & output registers
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state       <= S_IDLE;
            spi_start   <= 1'b0;
            spi_tx_data <= 8'h00;
            spi_last    <= 1'b0;
            direction   <= 2'b00; // forward default
            cmd_updated <= 1'b0;
            byte_idx    <= 2'd0;
            frame_count <= '0;
            frame_seq   <= '0;
            cmd_rx      <= 2'b00;
        end else begin
            state       <= next_state;
            spi_start   <= 1'b0;
            cmd_updated <= 1'b0;

            case (next_state)
                S_START: begin
                    // Present this byte and pulse start. On byte 0, latch a
                    // consistent telemetry snapshot for bytes 1-3.
                    if (byte_idx == 2'd0) begin
                        frame_count <= tick_count;
                        frame_seq   <= sample_seq;
                    end
                    case (byte_idx)
                        2'd0:    spi_tx_data <= {6'b000000, direction};
                        2'd1:    spi_tx_data <= frame_count[15:8];
                        2'd2:    spi_tx_data <= frame_count[7:0];
                        default: spi_tx_data <= frame_seq;
                    endcase
                    spi_last  <= (byte_idx == 2'd3);
                    spi_start <= 1'b1;
                end
                S_APPLY: begin
                    // Lower 2 bits encode direction: 00=fwd, 01=rev, 10=left, 11=right
                    direction   <= cmd_rx;
                    cmd_updated <= 1'b1;
                    byte_idx    <= 2'd0;
                end
                default: ;
            endcase

            // Byte bookkeeping while waiting for each byte to finish
            if (state == S_WAIT_DONE && spi_rx_valid && !spi_busy) begin
                if (byte_idx == 2'd0)
                    cmd_rx <= spi_rx_data[1:0];   // command arrives on byte 0
                if (byte_idx != 2'd3)
                    byte_idx <= byte_idx + 1'b1;
            end
        end
    end

endmodule


// =====================================================================
// spi_ip_wrapper.sv
// Author: Ken TU (reworked with Muse)
// Email: ktu@g.hmc.edu
// Purpose: Drop-in replacement for sb_master_wrapper.sv for the RADIANT flow.
//
// Radiant has no instantiable SB_SPI primitive (Lattice's iCEcube2 -> Radiant
// migration guide, Table 1: in Radiant, SPI comes from "IP Catalog SPI_I2C
// module IP"). This wrapper instantiates that generated module -- which you
// generate once in Radiant's IP Catalog under the name "my_spi" -- and drives
// its System Bus to run master-mode byte transfers, one per `start` pulse.
//
// UPDATED 10 Dec 2026: added `last`. Chip select now stays asserted across
// consecutive bytes until a byte arrives with last=1, so the FSM can send a
// multi-byte frame inside one CS window (what an SPI slave expects).
//
// Register map and bit fields: FPGA-TN-02011, Table 12.1-12.7.
//   SPISR   addr 0x0C (read) : bit7 TIP, bit6 BUSY, bit4 TRDY, bit3 RRDY
//   SPITXDR addr 0x0D (write): byte to transmit
//   SPIRXDR addr 0x0E (read) : byte received
//   SPICSR  addr 0x0F (R/W)  : bits[3:0] CSN_3..CSN_0, active-low assert
// Address high nibble 0x0 selects the lower-left SPI block (SPI1).
// The generated soft IP programs SPICR1/SPICR2/SPIBR from your IP Catalog
// settings at ipload time, so this FSM only touches the four registers above.
// =====================================================================

module spi_ip_wrapper #(
    parameter int DATA_W = 8
) (
    input  logic              clk,        // system / System Bus clock (24 MHz)
    input  logic              rst_n,

    // Command interface to spi_controller_fsm
    input  logic              start,
    input  logic [DATA_W-1:0] tx_data,
    input  logic              last,       // deassert CS after this byte
    output logic              busy,
    output logic              rx_valid,
    output logic [DATA_W-1:0] rx_data,

    // Pins, passed straight through to the top level (dedicated SPI1 pads)
    inout  wire               spi2_sck_io,
    inout  wire               spi2_mosi_io,
    inout  wire               spi2_miso_io,
    output wire        [3:0]  spi2_mcs_n_o
);

    // ------------------------------------------------------------------
    // Generated SPI_I2C module (Radiant IP Catalog, name: my_spi)
    // ------------------------------------------------------------------
    logic       ipdone;
    logic       ipload_i;
    logic       sb_wr, sb_stb;
    logic [7:0] sb_adr, sb_dat_i, sb_dat_o;
    logic       sb_ack;
    logic [1:0] spi_pirq, spi_pwkup;

    my_spi u_my_spi (
        .spi2_sck_io  (spi2_sck_io),
        .spi2_mosi_io (spi2_mosi_io),
        .spi2_miso_io (spi2_miso_io),
        .spi2_scs_n_i (1'b1),           // slave select unused in master mode
        .spi2_mcs_n_o (spi2_mcs_n_o),
        .rst_i        (~rst_n),         // generated IP reset is active-HIGH
        .ipload_i     (ipload_i),
        .ipdone_o     (ipdone),
        .sb_clk_i     (clk),
        .sb_wr_i      (sb_wr),
        .sb_stb_i     (sb_stb),
        .sb_adr_i     (sb_adr),
        .sb_dat_i     (sb_dat_i),
        .sb_dat_o     (sb_dat_o),
        .sb_ack_o     (sb_ack),
        .spi_pirq_o   (spi_pirq),
        .spi_pwkup_o  (spi_pwkup)
    );

    // ------------------------------------------------------------------
    // Transfer sequencer + System Bus master
    // One bus access = a *_CMD state (drive adr/data, raise STB) followed by
    // the matching *_WAIT state (hold until SBACKO, then drop STB).
    // ------------------------------------------------------------------
    localparam logic [7:0] ADR_SPISR   = 8'h0C;
    localparam logic [7:0] ADR_SPITXDR = 8'h0D;
    localparam logic [7:0] ADR_SPIRXDR = 8'h0E;
    localparam logic [7:0] ADR_SPICSR  = 8'h0F;

    localparam logic [7:0] CSR_ASSERT_CS0 = 8'h0E; // CSN_0=0 asserts, CSN_3..1=1
    localparam logic [7:0] CSR_DEASSERT   = 8'h0F; // all CSN=1, nothing selected

    typedef enum logic [3:0] {
        S_INIT,
        S_IDLE,
        S_CS_ON_CMD,  S_CS_ON_WAIT,
        S_TX_CMD,     S_TX_WAIT,
        S_POLL_CMD,   S_POLL_WAIT,
        S_RX_CMD,     S_RX_WAIT,
        S_CS_OFF_CMD, S_CS_OFF_WAIT,
        S_DONE
    } state_t;

    state_t     state;
    logic [7:0] tx_latched;
    logic       last_latched;
    logic       cs_active;      // CS currently asserted (mid-frame)
    logic [3:0] init_cnt;

    assign busy = (state != S_IDLE);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state        <= S_INIT;
            init_cnt     <= '0;
            ipload_i     <= 1'b0;
            sb_wr        <= 1'b0;
            sb_stb       <= 1'b0;
            sb_adr       <= '0;
            sb_dat_i     <= '0;
            tx_latched   <= '0;
            last_latched <= 1'b0;
            cs_active    <= 1'b0;
            rx_data      <= '0;
            rx_valid     <= 1'b0;
        end else begin
            rx_valid <= 1'b0;
            case (state)
                // Pulse ipload_i (rising edge starts hard-IP configuration),
                // then wait for the soft IP to finish (ipdone_o = 1).
                S_INIT: begin
                    sb_stb <= 1'b0;
                    if (init_cnt < 4'd8) begin
                        init_cnt <= init_cnt + 1'b1;
                        ipload_i <= (init_cnt >= 4'd4);
                    end else if (ipdone) begin
                        state <= S_IDLE;
                    end
                end

                S_IDLE: begin
                    sb_stb <= 1'b0;
                    if (start) begin
                        tx_latched   <= tx_data;
                        last_latched <= last;
                        // Mid-frame bytes skip the CS-assert step
                        state <= cs_active ? S_TX_CMD : S_CS_ON_CMD;
                    end
                end

                // Assert chip select 0
                S_CS_ON_CMD: begin
                    sb_adr <= ADR_SPICSR; sb_dat_i <= CSR_ASSERT_CS0;
                    sb_wr  <= 1'b1;       sb_stb   <= 1'b1;
                    state  <= S_CS_ON_WAIT;
                end
                S_CS_ON_WAIT: if (sb_ack) begin
                    sb_stb    <= 1'b0;
                    cs_active <= 1'b1;
                    state     <= S_TX_CMD;
                end

                // Load the transmit byte (starts the shift in master mode)
                S_TX_CMD: begin
                    sb_adr <= ADR_SPITXDR; sb_dat_i <= tx_latched;
                    sb_wr  <= 1'b1;        sb_stb   <= 1'b1;
                    state  <= S_TX_WAIT;
                end
                S_TX_WAIT: if (sb_ack) begin
                    sb_stb <= 1'b0;
                    state  <= S_POLL_CMD;
                end

                // Poll SPISR until RRDY (bit 3) says the received byte is in
                S_POLL_CMD: begin
                    sb_adr <= ADR_SPISR;
                    sb_wr  <= 1'b0;        sb_stb <= 1'b1;
                    state  <= S_POLL_WAIT;
                end
                S_POLL_WAIT: if (sb_ack) begin
                    sb_stb <= 1'b0;
                    state  <= sb_dat_o[3] ? S_RX_CMD : S_POLL_CMD;
                end

                // Read the received byte (also clears RRDY)
                S_RX_CMD: begin
                    sb_adr <= ADR_SPIRXDR;
                    sb_wr  <= 1'b0;        sb_stb <= 1'b1;
                    state  <= S_RX_WAIT;
                end
                S_RX_WAIT: if (sb_ack) begin
                    sb_stb  <= 1'b0;
                    rx_data <= sb_dat_o;
                    // Hold CS low unless this was the frame's last byte
                    state   <= last_latched ? S_CS_OFF_CMD : S_DONE;
                end

                // Deassert chip select, then signal completion
                S_CS_OFF_CMD: begin
                    sb_adr <= ADR_SPICSR; sb_dat_i <= CSR_DEASSERT;
                    sb_wr  <= 1'b1;       sb_stb   <= 1'b1;
                    state  <= S_CS_OFF_WAIT;
                end
                S_CS_OFF_WAIT: if (sb_ack) begin
                    sb_stb    <= 1'b0;
                    cs_active <= 1'b0;
                    state     <= S_DONE;
                end

                S_DONE: begin
                    rx_valid <= 1'b1;
                    state    <= S_IDLE;
                end

                default: state <= S_INIT;
            endcase
        end
    end

endmodule
