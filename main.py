# Entry point for FTESC UART demo (MicroPython 1.20+ on Raspberry Pi Pico W)
# Hardware wiring:
#   - ESC black (GND)  -> Pico GND
#   - ESC yellow (TX)  -> Pico GP5 / UART1 RX
#   - ESC blue (RX)    -> Pico GP4 / UART1 TX
#   - ESC red (5V) leave disconnected; Pico powered via USB.
import utime
import machine
from machine import Pin
from ftesc_libary import FTESCController

FORWARD_TARGET_SPEED_ERPM = 20000  # 0–60_000 eRPM keeps the FT85BS within comfortable limits.
FORWARD_RAMP_STEP_ERPM = 5000  # 0 disables ramping; 50–2_000 eRPM steps feel smooth.
FORWARD_RAMP_INTERVAL_MS = 10  # 50–500 ms typical; shorter = faster ramp, longer = gentler.

REVERSE_TARGET_SPEED_ERPM = 8000  # Reverse at a lower magnitude; stay within 0–20_000 eRPM unless verified.
REVERSE_RAMP_STEP_ERPM = 2000  # Reverse ramp per-step limit.
REVERSE_RAMP_INTERVAL_MS = 20  # Reverse ramp cadence (slower to protect drivetrain).

KEEP_ALIVE_INTERVAL_MS = 150  # Keep <500 ms per FTESC keep-alive requirement.
TELEMETRY_INTERVAL_MS = 1000  # 500–2000 ms typical for debug output.
DEBOUNCE_MS = 40  # Ignore bounces shorter than ~40 ms.

FORWARD_BUTTON_PIN = 15  # Wire button between GP15 and 3V3; internal pull-down keeps it low when released.
REVERSE_BUTTON_PIN = 14  # Wire button between GP14 and 3V3; internal pull-down keeps it low when released.

BRAKE_CURRENT_AMPS = 5.0  # 0 disables braking; stay within 0–60 A (FT85BS continuous rating).

SHUTDOWN_VOLTAGE = 24.18  # Shut down once pack <= 21 V (example: 6S Li-ion ~3.5 V/cell).

battery_voltage = 0.0  # Tracks the latest ESC-reported pack voltage in volts (e.g., 21.34)
shutdown_initiated = False


def handle_battery_voltage(controller, voltage, telemetry=None):
    """
    Store the full-resolution battery voltage and trigger a shutdown when it falls below the cutoff.
    """
    global battery_voltage, shutdown_initiated
    battery_voltage = voltage
    print("Battery voltage: {:.2f} V".format(battery_voltage))

    if shutdown_initiated or voltage <= 0:
        return

    if voltage <= SHUTDOWN_VOLTAGE:
        shutdown_initiated = True
        reason = "Battery {:.2f}V <= cutoff {:.2f}V".format(voltage, SHUTDOWN_VOLTAGE)
        if telemetry and "error_code" in telemetry:
            reason += " | ESC error {}".format(telemetry["error_code"])
        print(">>> SHUTDOWN: {} <<<".format(reason))
        controller.send_speed_command(0)
        if BRAKE_CURRENT_AMPS > 0:
            controller.send_brake_current(BRAKE_CURRENT_AMPS)
        utime.sleep_ms(200)
        print("Pico will be off now (power cutoff handler pending).")
        # TODO: Add hardware-specific power latch release / shutdown signal here.


def main() -> None:
    # Hardware: connect each button between 3V3 and its GPIO pin.
    # The internal pull-down keeps each signal low when released; pressing ties it to 3V3.
    button_states = {
        "forward": {"active": False, "last_irq": 0},
        "reverse": {"active": False, "last_irq": 0},
    }

    def make_handler(name: str):
        def handler(pin: Pin) -> None:
            state = button_states[name]
            now = utime.ticks_ms()
            if utime.ticks_diff(now, state["last_irq"]) < DEBOUNCE_MS:
                return
            state["last_irq"] = now
            state["active"] = pin.value() == 1  # Active high (pressed ties to 3V3)

        return handler

    forward_button = Pin(FORWARD_BUTTON_PIN, Pin.IN, Pin.PULL_DOWN)
    reverse_button = Pin(REVERSE_BUTTON_PIN, Pin.IN, Pin.PULL_DOWN)
    button_states["forward"]["active"] = forward_button.value() == 1
    button_states["reverse"]["active"] = reverse_button.value() == 1
    forward_button.irq(handler=make_handler("forward"), trigger=Pin.IRQ_FALLING | Pin.IRQ_RISING)
    reverse_button.irq(handler=make_handler("reverse"), trigger=Pin.IRQ_FALLING | Pin.IRQ_RISING)

    controller = FTESCController(
        keep_alive_interval_ms=KEEP_ALIVE_INTERVAL_MS,
        telemetry_interval_ms=TELEMETRY_INTERVAL_MS,
        log_frames=False,
    )

    commanded_erpm = 0
    prev_desired_erpm = 0
    last_ramp = utime.ticks_ms()
    last_telemetry = utime.ticks_ms()
    prev_forward_active = button_states["forward"]["active"]
    prev_reverse_active = button_states["reverse"]["active"]

    while True:
        if shutdown_initiated:
            break
        controller.send_keep_alive()

        forward_active = button_states["forward"]["active"]
        reverse_active = button_states["reverse"]["active"] and not forward_active  # forward takes priority

        desired_erpm = 0
        current_ramp_step = 0
        current_ramp_interval = 0

        if forward_active:
            desired_erpm = FORWARD_TARGET_SPEED_ERPM
            current_ramp_step = FORWARD_RAMP_STEP_ERPM
            current_ramp_interval = FORWARD_RAMP_INTERVAL_MS
        elif reverse_active:
            desired_erpm = -REVERSE_TARGET_SPEED_ERPM
            current_ramp_step = REVERSE_RAMP_STEP_ERPM
            current_ramp_interval = REVERSE_RAMP_INTERVAL_MS

        if forward_active and not prev_forward_active:
            print("Throttle button pressed")
        if reverse_active and not prev_reverse_active:
            print("Reverse button pressed")

        now = utime.ticks_ms()

        if desired_erpm == 0:
            if prev_desired_erpm != 0:
                if BRAKE_CURRENT_AMPS > 0:
                    controller.send_brake_current(BRAKE_CURRENT_AMPS)
                commanded_erpm = 0
                controller.send_speed_command(0)
        else:
            if prev_desired_erpm == 0 or (desired_erpm > 0 > prev_desired_erpm) or (desired_erpm < 0 < prev_desired_erpm):
                if BRAKE_CURRENT_AMPS > 0 and prev_desired_erpm != 0:
                    controller.send_brake_current(BRAKE_CURRENT_AMPS)
                commanded_erpm = 0
                controller.send_speed_command(0)
            if current_ramp_step > 0:
                if utime.ticks_diff(now, last_ramp) >= current_ramp_interval:
                    last_ramp = now
                    diff = desired_erpm - commanded_erpm
                    if diff != 0:
                        step = current_ramp_step if diff > 0 else -current_ramp_step
                        if abs(step) > abs(diff):
                            step = diff
                        commanded_erpm += step
                        controller.send_speed_command(commanded_erpm)
            else:
                if commanded_erpm != desired_erpm:
                    commanded_erpm = desired_erpm
                    controller.send_speed_command(commanded_erpm)

        if utime.ticks_diff(now, last_telemetry) >= TELEMETRY_INTERVAL_MS:
            telemetry = controller.request_telemetry()
            last_telemetry = now
            if telemetry and "battery_voltage" in telemetry:
                handle_battery_voltage(controller, telemetry["battery_voltage"], telemetry)

        prev_desired_erpm = desired_erpm
        prev_forward_active = forward_active
        prev_reverse_active = reverse_active
        utime.sleep_ms(KEEP_ALIVE_INTERVAL_MS)


if __name__ == "__main__":
    main()
