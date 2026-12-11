git# E155 Final Project — IoT AI Computer Vision Robot

**Team:** Ivan Jimenez Pineda and Ken Tu · Harvey Mudd College, ENGR 155 (Microprocessors), Fall 2026

A mecanum-wheeled robot that can be driven manually from a web page or switched into an
autonomous object-tracking mode, where it keeps a target centred in its camera view.
Three processors split the work:

- **ESP32-CAM** — hosts the local web server with the live OV2640 video stream and the
  manual-drive joystick / mode controls.
- **STM32L432KC (MCU)** — reads target coordinates from a HuskyLens K210 AI camera over
  I2C at 20 Hz, runs the tracking controller, and exchanges packets with the FPGA over SPI.
- **UPduino iCE40 FPGA** — generates the four mecanum wheel direction/PWM signals,
  decodes one encoder channel per wheel in parallel hardware, and returns per-wheel
  rev/s telemetry. A hardware watchdog stops the motors if good command packets stop
  arriving for 200 ms.


## How it works

- **Manual mode:** joystick/arrow-key commands from the web page go ESP32-CAM → STM32 →
  FPGA as checksummed SPI packets (0xA5 header), 20 times per second.
- **Object-tracking mode:** the HuskyLens reports the target's bounding box; the STM32
  computes a velocity command that crab-walks the robot to keep the target centred.
- **Encoder telemetry:** each 25GA-370 motor's channel-B encoder signal (alpha P4,
  beta P48, gamma P47, delta P2) is synchronised to the 24 MHz FPGA clock and passed
  through an XOR both-edge detector, giving 240 ticks per wheel revolution. Ticks are
  counted over a shared 100 ms window, so rev/s = count / 24 (resolution ≈ 0.042 rev/s).
  Speeds return to the STM32 in a 14-byte 0x5A telemetry frame for display on the web page.
  Single-channel decoding gives speed magnitude only; direction is inferred from the
  commanded motion.
- **Safety:** the FPGA watchdog zeroes the drive command if no valid packet arrives
  within 200 ms, so a crashed processor or unplugged cable cannot leave the robot driving.

## Building / flashing

- **FPGA:** open the Radiant project, synthesise `robot_top` with `robot_pins.pdc`, and
  program the UPduino (openFPGALoader works if Radiant's programmer is unavailable).
  Keep SW7 switch 7 ON for the telemetry SDO line.
- **MCU:** build the `mcu/` C code for the STM32L432KC dev board and flash over ST-Link.
- **ESP32-CAM:** upload `esp32cam/robot_web` from the Arduino IDE; join the robot's
  network and open the served web page for video and controls.

## Notes for future students

- The running design uses soft SPI logic in the FPGA (`spi_rx`/`telemetry_tx`), not the
  Lattice hard SPI IP; the hard-IP attempt lives in the archived motorcontroller design.
- Encoder signals are 5 V and must be level-shifted before reaching FPGA pins — and the
  encoders need their own power, which is easy to forget when debugging silent channels.
- Power the ESP32-CAM from a rail that can hold it up under Wi-Fi transmit load;
  brownouts on a shared 5 V rail were our main untethered-operation headache.

Full design documentation, results and bill of materials are in the final report
(`writeup.qmd`, also on the project website).
