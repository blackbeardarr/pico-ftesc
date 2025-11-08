# Pico FTESC UART Demo

This project uses a Raspberry Pi Pico W running MicroPython to control a Flipsky FT85BS V2.0 ESC over UART. It demonstrates a throttle button, smooth speed ramping, braking, and telemetry logging.

## Hardware
- Raspberry Pi Pico W (3.3 V logic)
- Flipsky FT85BS V2.0 ESC
- Flipsky 5065 200 KV motor
- Momentary throttle button wired between Pico GP15 and GND
- UART wires: GP4 (TX) to ESC RX, GP5 (RX) to ESC TX, common GND

## Firmware Layout
- `ftesc_libary.py`: UART helper class for frame building, CRC, keep-alives, speed, brake, and telemetry commands
- `main.py`: application loop that handles the throttle button, ramping, braking, and telemetry timing

## Requirements
- MicroPython 1.20 or newer on the Pico W
- UART configured at 115200 bps, 8N1
- Input Signal Type on the ESC set to OFF (per Flipsky tool) so UART commands are honored

## Usage
1. Copy `ftesc_libary.py` and `main.py` to the Pico (mpremote, Thonny, or rshell).
2. Power the ESC, connect the UART lines, and open the USB REPL at 115200 bps.
3. Press the throttle button to ramp toward `TARGET_SPEED_ERPM`. Release it to apply the configured brake current.
4. Adjust the constants in `main.py` for speed, ramp rate, brake strength, keep-alive cadence, or telemetry interval.

## Safety Notes
- Keep `TARGET_SPEED_ERPM` within the ESC and motor limits (typically below 60,000 eRPM for the FT85BS).
- Set `BRAKE_CURRENT_AMPS` no higher than the ESC's continuous rating (60 A) unless you understand the risks.
- Always keep the keep-alive interval under 500 ms so the ESC does not drop the last command.
