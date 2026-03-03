# Forward current controlled by pot; always show pot-mapped amps, drive only when throttle is active and opto is ON.
import utime
from machine import Pin, ADC
from ftesc_libary import FTESCController

CAR_INPUT_PIN = 18
OPTO_PIN = 0
FORWARD_PIN = 17
REVERSE_PIN = 16
SPEED_POT_PIN = 27
BRAKE_POT_PIN = 26
LED_PIN = "LED"
RELAY_PIN = 19
FORWARD_MAX_CURRENT_AMPS = 60.0
FORWARD_MIN_CURRENT_AMPS = 0.0
REVERSE_CURRENT_AMPS = 10.0  # Fixed reverse current (A)
BRAKE_MAX_CURRENT_AMPS = 30.0
BRAKE_MIN_CURRENT_AMPS = 0.0
BRAKE_DEADBAND_AMPS = 0.2  # ignore tiny brake values to avoid unintended reverse twitch
KEEP_ALIVE_INTERVAL_MS = 50


def main():
    car_input_pin = Pin(CAR_INPUT_PIN, Pin.OUT)
    opto = Pin(OPTO_PIN, Pin.IN, Pin.PULL_UP)
    forward_in = Pin(FORWARD_PIN, Pin.IN, Pin.PULL_DOWN)
    reverse_in = Pin(REVERSE_PIN, Pin.IN, Pin.PULL_DOWN)
    speed_pot = ADC(SPEED_POT_PIN)
    brake_pot = ADC(BRAKE_POT_PIN)
    led = Pin(LED_PIN, Pin.OUT)
    relay = Pin(RELAY_PIN, Pin.OUT)
    relay.value(1)  # Close NO relay as soon as Pico powers up

    controller = FTESCController(
        keep_alive_interval_ms=KEEP_ALIVE_INTERVAL_MS,
        telemetry_interval_ms=1000,
        log_frames=False,
    )

    while True:
        power_on = opto.value() == 1
        car_input_pin.value(1 if power_on else 0)
        led.value(1 if power_on else 0)

        pot_raw = speed_pot.read_u16()
        span = FORWARD_MAX_CURRENT_AMPS - FORWARD_MIN_CURRENT_AMPS
        mapped_current = FORWARD_MIN_CURRENT_AMPS + (pot_raw * span) / 65535.0

        brake_pot_raw = brake_pot.read_u16()
        brake_span = BRAKE_MAX_CURRENT_AMPS - BRAKE_MIN_CURRENT_AMPS
        mapped_brake_current = BRAKE_MIN_CURRENT_AMPS + (brake_pot_raw * brake_span) / 65535.0

        forward_raw = forward_in.value()
        reverse_raw = reverse_in.value()
        forward_on = power_on and (forward_raw == 1)
        reverse_on = power_on and (reverse_raw == 1) and not forward_on  # forward wins ties

        cmd_type = "zero"
        if forward_on:
            current_target = mapped_current
            controller.send_drive_current(current_target)
            cmd_type = "drive_fwd"
        elif reverse_on:
            current_target = -REVERSE_CURRENT_AMPS
            controller.send_drive_current(current_target)
            cmd_type = "drive_rev"
        elif power_on:
            if mapped_brake_current > BRAKE_DEADBAND_AMPS:
                current_target = mapped_brake_current
                controller.send_brake_current(current_target)  # regen/hold without reversing
                cmd_type = "brake"
            else:
                current_target = 0.0
                controller.send_drive_current(0.0)
                cmd_type = "zero"
        else:
            current_target = 0.0
            controller.send_drive_current(0.0)

        print(
            "opto:", "ON" if power_on else "OFF",
            "fwd_raw:", forward_raw,
            "rev_raw:", reverse_raw,
            "fwd_on:", forward_on,
            "rev_on:", reverse_on,
            "pot_raw:", pot_raw,
            "mapped_current_A:", "{:.3f}".format(mapped_current),
            "brake_pot_raw:", brake_pot_raw,
            "mapped_brake_A:", "{:.3f}".format(mapped_brake_current),
            "current_sent_A:", "{:.3f}".format(current_target),
            "cmd:", cmd_type,
        )

        utime.sleep_ms(KEEP_ALIVE_INTERVAL_MS)


if __name__ == "__main__":
    main()
