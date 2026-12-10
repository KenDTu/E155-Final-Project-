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