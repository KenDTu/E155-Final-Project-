// fpga_link.c
// Ivan Jimenez Pineda and Ken Tu, E155 Final Project
// STM32 -> UPduino SPI link. See fpga_link.h for the packet format.

#include "fpga_link.h"
#include "STM32L432KC.h"

void initFPGALink(void) {
    // Mode 0: CPOL = 0 (SCK idles low), CPHA = 0 (FPGA samples on rising edge)
    initSPI(FPGA_SPI_BR, 0, 0);
    digitalWrite(SPI_CE, PIO_LOW);   // CE is active high: idle low
}

void fpgaBuildPacket(const FpgaCommand_t *cmd, uint8_t pkt[FPGA_PKT_LEN]) {
    uint8_t n = 0;

    pkt[n++] = FPGA_PKT_HEADER;
    pkt[n++] = (uint8_t)(((cmd->found  ? 1 : 0) << 7) |
                         ((cmd->enable ? 1 : 0) << 6) |
                         (cmd->id & 0x3F));
    pkt[n++] = (uint8_t)(cmd->xCenter >> 8);  pkt[n++] = (uint8_t)(cmd->xCenter);
    pkt[n++] = (uint8_t)(cmd->yCenter >> 8);  pkt[n++] = (uint8_t)(cmd->yCenter);
    pkt[n++] = (uint8_t)(cmd->width   >> 8);  pkt[n++] = (uint8_t)(cmd->width);
    pkt[n++] = (uint8_t)(cmd->height  >> 8);  pkt[n++] = (uint8_t)(cmd->height);
    pkt[n++] = (uint8_t) cmd->vx;             // two's complement int8
    pkt[n++] = (uint8_t) cmd->vy;
    pkt[n++] = (uint8_t) cmd->wz;

    uint8_t sum = 0;
    for (uint8_t i = 0; i < n; i++) sum += pkt[i];
    pkt[n] = sum;                              // byte 13: checksum
}

void fpgaSendCommand(const FpgaCommand_t *cmd) {
    uint8_t pkt[FPGA_PKT_LEN];
    fpgaBuildPacket(cmd, pkt);

    // Same pattern as the DS1722 driver in Lab 6
    digitalWrite(SPI_CE, PIO_HIGH);            // CE high: start of packet
    for (uint8_t i = 0; i < FPGA_PKT_LEN; i++) {
        spiSendReceive((char) pkt[i]);         // returns after the byte is fully shifted out
    }
    digitalWrite(SPI_CE, PIO_LOW);             // CE low: FPGA latches the packet
}
