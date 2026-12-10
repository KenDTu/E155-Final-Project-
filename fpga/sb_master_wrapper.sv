// sb_master_wrapper.sv
// Author: Ken TU
// Email: ktu@g.hmc.edu
// Date of Creation: 12/09/2026
// Purpose: Sets the module to instantiate the SB_SPI block on the FPGA
`timescale 1ns/1ps

module sb_spi_wrapper #(
    parameter int DATA_W = 8
) (
    input  logic              clk,
    input  logic              rst_n,

    // FSM interface
    input  logic              start,
    input  logic [DATA_W-1:0] tx_data,
    output logic              busy,
    output logic              rx_valid,
    output logic [DATA_W-1:0] rx_data,

    // External SPI pins
    output logic              spi_sck,
    output logic              spi_sdo_mosi,
    input  logic              spi_sdi_miso,
    output logic              spi_cs_n
);

    // Internal status/control signals bridging FSM and SB_SPI hard IP
    logic              xfer_active;
    logic [DATA_W-1:0] rx_shift_reg;

    // SB_SPI system bus & control/status wires
    logic              sb_rw_i;
    logic              sb_stb_i;
    logic [7:0]        sb_adr_i;
    logic [7:0]        sb_dat_i;
    logic [7:0]        sb_dat_o;
    logic              sb_ack_o;
    logic              spi_irq;
    logic              spi_wkup;

    // SB_SPI master/slave pin & output-enable wires
    logic              spi_so;
    logic              spi_soe;
    logic              spi_si;
    logic              spi_mo;
    logic              spi_moe;
    logic              spi_scki;
    logic              spi_scko;
    logic              spi_sckoe;
    logic              spi_scsni;
    logic [3:0]        spi_mcsno;
    logic [3:0]        spi_mcsnoe;

    assign busy    = xfer_active;
    assign rx_data = rx_shift_reg;

    // Default tie-offs for unused system bus / slave / multi-CS signals until
    // register-level FSM driving is added
    always_comb begin
        sb_rw_i    = 1'b0;
        sb_stb_i   = 1'b0;
        sb_adr_i   = 8'h00;
        sb_dat_i   = 8'h00;
        spi_si     = 1'b0;
        spi_scki   = 1'b0;
        spi_scsni  = 1'b1;
    end

    // iCE40 SB_SPI hard macro instantiation (verify Section 7.4.6 for UltraPlus)
    SB_SPI /* synthesis SPI_CLK_DIVIDER = "4" */ u_sb_spi (
        // System bus interface
        .SBCLKI   (clk),
        .SBRWI    (sb_rw_i),
        .SBSTBI   (sb_stb_i),
        .SBADRI7  (sb_adr_i[7]),
        .SBADRI6  (sb_adr_i[6]),
        .SBADRI5  (sb_adr_i[5]),
        .SBADRI4  (sb_adr_i[4]),
        .SBADRI3  (sb_adr_i[3]),
        .SBADRI2  (sb_adr_i[2]),
        .SBADRI1  (sb_adr_i[1]),
        .SBADRI0  (sb_adr_i[0]),
        .SBDATI7  (sb_dat_i[7]),
        .SBDATI6  (sb_dat_i[6]),
        .SBDATI5  (sb_dat_i[5]),
        .SBDATI4  (sb_dat_i[4]),
        .SBDATI3  (sb_dat_i[3]),
        .SBDATI2  (sb_dat_i[2]),
        .SBDATI1  (sb_dat_i[1]),
        .SBDATI0  (sb_dat_i[0]),
        .SBDATO7  (sb_dat_o[7]),
        .SBDATO6  (sb_dat_o[6]),
        .SBDATO5  (sb_dat_o[5]),
        .SBDATO4  (sb_dat_o[4]),
        .SBDATO3  (sb_dat_o[3]),
        .SBDATO2  (sb_dat_o[2]),
        .SBDATO1  (sb_dat_o[1]),
        .SBDATO0  (sb_dat_o[0]),
        .SBACKO   (sb_ack_o),
        .SPIIRQ   (spi_irq),
        .SPIWKUP  (spi_wkup),

        // SPI data, clock, and chip-select ports
        .MI       (spi_sdi_miso),
        .SO       (spi_so),
        .SOE      (spi_soe),
        .SI       (spi_si),
        .MO       (spi_mo),
        .MOE      (spi_moe),
        .SCKI     (spi_scki),
        .SCKO     (spi_scko),
        .SCKOE    (spi_sckoe),
        .SCSNI    (spi_scsni),
        .MCSNO3   (spi_mcsno[3]),
        .MCSNO2   (spi_mcsno[2]),
        .MCSNO1   (spi_mcsno[1]),
        .MCSNO0   (spi_mcsno[0]),
        .MCSNOE3  (spi_mcsnoe[3]),
        .MCSNOE2  (spi_mcsnoe[2]),
        .MCSNOE1  (spi_mcsnoe[1]),
        .MCSNOE0  (spi_mcsnoe[0])
    );

    // Lower-left SPI block default address parameter from FPGA-TN-02026
    defparam u_sb_spi.BUS_ADDR74 = "0b0000";

    // Transaction handshake logic around SB_SPI
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            xfer_active  <= 1'b0;
            rx_valid     <= 1'b0;
            rx_shift_reg <= '0;
            spi_cs_n     <= 1'b1;
            spi_sck      <= 1'b0;
            spi_sdo_mosi <= 1'b0;
        end else begin
            rx_valid <= 1'b0;

            if (start && !xfer_active) begin
                xfer_active  <= 1'b1;
                spi_cs_n     <= spi_mcsno[0];
                spi_sdo_mosi <= spi_moe ? spi_mo : tx_data[DATA_W-1];
            end else if (xfer_active) begin
                // Placeholder completion pulse until wired to SB_SPI interrupt/ready flag
                spi_sck      <= spi_sckoe ? spi_scko : ~spi_sck;
                xfer_active  <= 1'b0;
                spi_cs_n     <= 1'b1;
                rx_valid     <= 1'b1;
                rx_shift_reg <= rx_shift_reg; // capture received byte from SB_SPI / sb_dat_o
            end
        end
    end

endmodule