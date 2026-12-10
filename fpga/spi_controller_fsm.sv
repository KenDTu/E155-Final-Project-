// spi_controller_fsm.sv  --  COMBINED FILE
// This single file contains BOTH modules, so the file-name mix-up can't
// happen again:
//     1) module spi_controller_fsm  (Ken's original FSM, unchanged)
//     2) module spi_ip_wrapper      (Radiant SPI_I2C wrapper, unchanged)
// Save this file OVER the existing spi_controller_fsm.sv in
// "Documents/final project" and re-run synthesis. Nothing else changes:
// no files to add or remove -- sb_master_wrapper.sv stays OUT of the
// project, and motorcontroller instantiates both modules from here.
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
                    next_state = S_APPLY;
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
            direction   <= 2'b00; // forward default
            cmd_updated <= 1'b0;
        end else begin
            state       <= next_state;
            spi_start   <= 1'b0;
            cmd_updated <= 1'b0;

            case (next_state)
                S_START: begin
                    // Example status/telemetry byte sent back while clocking in MCU command
                    spi_tx_data <= {6'b000000, direction};
                    spi_start   <= 1'b1;
                end
                S_APPLY: begin
                    // Lower 2 bits encode direction: 00=fwd, 01=rev, 10=left, 11=right
                    direction   <= spi_rx_data[1:0];
                    cmd_updated <= 1'b1;
                end
                default: ;
            endcase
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
// its System Bus to run one master-mode byte transfer per `start` pulse.
//
// The command interface (start / tx_data / busy / rx_valid / rx_data) is
// identical to the old wrapper, so spi_controller_fsm needs NO changes.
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
    logic [3:0] init_cnt;

    assign busy = (state != S_IDLE);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= S_INIT;
            init_cnt   <= '0;
            ipload_i   <= 1'b0;
            sb_wr      <= 1'b0;
            sb_stb     <= 1'b0;
            sb_adr     <= '0;
            sb_dat_i   <= '0;
            tx_latched <= '0;
            rx_data    <= '0;
            rx_valid   <= 1'b0;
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
                        tx_latched <= tx_data;
                        state      <= S_CS_ON_CMD;
                    end
                end

                // Assert chip select 0
                S_CS_ON_CMD: begin
                    sb_adr <= ADR_SPICSR; sb_dat_i <= CSR_ASSERT_CS0;
                    sb_wr  <= 1'b1;       sb_stb   <= 1'b1;
                    state  <= S_CS_ON_WAIT;
                end
                S_CS_ON_WAIT: if (sb_ack) begin
                    sb_stb <= 1'b0;
                    state  <= S_TX_CMD;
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
                    state   <= S_CS_OFF_CMD;
                end

                // Deassert chip select, then signal completion
                S_CS_OFF_CMD: begin
                    sb_adr <= ADR_SPICSR; sb_dat_i <= CSR_DEASSERT;
                    sb_wr  <= 1'b1;       sb_stb   <= 1'b1;
                    state  <= S_CS_OFF_WAIT;
                end
                S_CS_OFF_WAIT: if (sb_ack) begin
                    sb_stb <= 1'b0;
                    state  <= S_DONE;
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
