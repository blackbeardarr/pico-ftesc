# Entry point for FTESC UART demo (MicroPython 1.20+ on Raspberry Pi Pico W)
# Hardware wiring:
#   - ESC black (GND)  -> Pico GND
#   - ESC yellow (TX)  -> Pico GP5 / UART1 RX
#   - ESC blue (RX)    -> Pico GP4 / UART1 TX
#   - ESC red (5V) leave disconnected; Pico powered via USB.
import utime
from machine import Pin
from ftesc_libary import FTESCController

TARGET_SPEED_ERPM = 20000  # 0–60_000 eRPM keeps the FT85BS within comfortable limits.
RAMP_STEP_ERPM = 5000  # 0 disables ramping; 50–2_000 eRPM steps feel smooth.
RAMP_INTERVAL_MS = 10  # 50–500 ms typical; shorter = faster ramp, longer = gentler.
KEEP_ALIVE_INTERVAL_MS = 150  # Keep <500 ms per FTESC keep-alive requirement.
TELEMETRY_INTERVAL_MS = 1000  # 500–2000 ms typical for debug output.
DEBOUNCE_MS = 40  # Ignore bounces shorter than ~40 ms.
THROTTLE_BUTTON_PIN = 15  # Wire button between GP15 and GND; rely on Pin.PULL_UP.
BRAKE_CURRENT_AMPS = 2.0  # 0 disables braking; stay within 0–60 A (FT85BS continuous rating).


def main() -> None:
    # Hardware: connect one button leg to Pico GP15 and the other to any GND pin.
    # The internal pull-up keeps the signal high when released; pressing grounds the pin.
    throttle_state = {"active": False, "last_irq": 0}
    throttle_button = Pin(THROTTLE_BUTTON_PIN, Pin.IN, Pin.PULL_UP)

    def handle_throttle(pin: Pin) -> None:
        now = utime.ticks_ms()
        if utime.ticks_diff(now, throttle_state["last_irq"]) < DEBOUNCE_MS:
            return
        throttle_state["last_irq"] = now
        throttle_state["active"] = pin.value() == 0  # Active low (pressed ties to GND)

    throttle_state["active"] = throttle_button.value() == 0
    throttle_button.irq(
        handler=handle_throttle,
        trigger=Pin.IRQ_FALLING | Pin.IRQ_RISING,
    )

    controller = FTESCController(
        keep_alive_interval_ms=KEEP_ALIVE_INTERVAL_MS,
        telemetry_interval_ms=TELEMETRY_INTERVAL_MS,
    )

    commanded_erpm = 0
    prev_throttle_active = throttle_state["active"]
    last_ramp = utime.ticks_ms()
    last_telemetry = utime.ticks_ms()

    while True:
        controller.send_keep_alive()

        throttle_active = throttle_state["active"]
        desired_erpm = TARGET_SPEED_ERPM if throttle_active else 0
        now = utime.ticks_ms()

        if throttle_active:
            if RAMP_STEP_ERPM > 0:
                if utime.ticks_diff(now, last_ramp) >= RAMP_INTERVAL_MS:
                    last_ramp = now
                    diff = desired_erpm - commanded_erpm
                    if diff != 0:
                        step = RAMP_STEP_ERPM if diff > 0 else -RAMP_STEP_ERPM
                        if abs(step) > abs(diff):
                            step = diff
                        commanded_erpm += step
                        controller.send_speed_command(commanded_erpm)
            else:
                if commanded_erpm != desired_erpm:
                    commanded_erpm = desired_erpm
                    controller.send_speed_command(commanded_erpm)
        else:
            if prev_throttle_active:
                if BRAKE_CURRENT_AMPS > 0:
                    controller.send_brake_current(BRAKE_CURRENT_AMPS)
                commanded_erpm = 0
                controller.send_speed_command(0)

        if utime.ticks_diff(now, last_telemetry) >= TELEMETRY_INTERVAL_MS:
            controller.request_telemetry()
            last_telemetry = now

        prev_throttle_active = throttle_active
        utime.sleep_ms(KEEP_ALIVE_INTERVAL_MS)


if __name__ == "__main__":
    main()
