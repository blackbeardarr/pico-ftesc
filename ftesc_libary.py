# FTESC helper library for Raspberry Pi Pico W (MicroPython 1.20+)
# Wiring:
#   - ESC black (GND)  -> Pico GND
#   - ESC yellow (TX)  -> Pico GP5 / UART1 RX
#   - ESC blue (RX)    -> Pico GP4 / UART1 TX
#   - ESC red (5V) leave disconnected; Pico powered via USB.
from machine import UART, Pin
import ubinascii
import utime
import ustruct

START_BYTE_SHORT = 0xAA  # DLEN <= 255 (§2.2)
START_BYTE_LONG = 0xBB   # DLEN > 255
END_BYTE = 0xDD

CMD_OBTAIN_DATA_ONCE = 0x00
CMD_KEEP_ALIVE = 0x19
CMD_SET_SPEED = 0x27
CMD_SET_BRAKE_CURRENT = 0x06
CMD_SET_CURRENT = 0x04


class FTESCController:
    """High-level FTESC UART driver that logs every frame for easier debugging."""

    def __init__(
        self,
        uart_id: int = 1,
        baudrate: int = 115200,
        tx_pin: int = 4,
        rx_pin: int = 5,
        keep_alive_interval_ms: int = 150,
        telemetry_interval_ms: int = 1000,
        response_timeout_ms: int = 100,
        log_frames: bool = True,
    ) -> None:
        self.keep_alive_interval_ms = keep_alive_interval_ms
        self.telemetry_interval_ms = telemetry_interval_ms
        self.response_timeout_ms = response_timeout_ms
        self.log_frames = log_frames
        self.uart = UART(
            uart_id,
            baudrate=baudrate,
            bits=8,
            parity=None,
            stop=1,
            tx=Pin(tx_pin),
            rx=Pin(rx_pin),
        )

    def set_logging(self, enabled: bool) -> None:
        self.log_frames = bool(enabled)

    # -----------------------------
    # Low-level framing & CRC logic
    # -----------------------------
    def _calc_crc16(self, buffer: bytes) -> int:
        crc = 0xFFFF
        for byte in buffer:
            crc ^= byte
            for _ in range(8):
                if crc & 0x0001:
                    crc = (crc >> 1) ^ 0xA001
                else:
                    crc >>= 1
                crc &= 0xFFFF
        return crc

    def send_command(self, cmd: int, payload: bytes = b"") -> None:
        body = bytes([cmd]) + payload  # INFO = CMD + DATA (§2.2)
        dlen = len(body)
        if dlen <= 0xFF:
            frame = bytearray(1 + 1 + dlen + 2 + 1)
            frame[0] = START_BYTE_SHORT
            frame[1] = dlen
            body_start = 2
        else:
            frame = bytearray(1 + 2 + dlen + 2 + 1)
            frame[0] = START_BYTE_LONG
            frame[1] = (dlen >> 8) & 0xFF
            frame[2] = dlen & 0xFF
            body_start = 3
        frame[body_start : body_start + dlen] = body
        crc = self._calc_crc16(body)
        crc_index = body_start + dlen
        frame[crc_index] = (crc >> 8) & 0xFF
        frame[crc_index + 1] = crc & 0xFF
        frame[-1] = END_BYTE
        if self.log_frames:
            print("TX frame:", ubinascii.hexlify(frame).decode().upper())
        self.uart.write(frame)

    def read_response(self, expect_silence: bool = False):
        deadline = utime.ticks_add(utime.ticks_ms(), self.response_timeout_ms)
        buffer = bytearray()
        while utime.ticks_diff(deadline, utime.ticks_ms()) > 0:
            chunk = self.uart.read()
            if chunk:
                buffer.extend(chunk)
                if buffer[-1] == END_BYTE:
                    break
            utime.sleep_ms(1)

        if not buffer:
            if expect_silence:
                if self.log_frames:
                    print("RX idle (no response defined for this command)")
                return None
            if self.log_frames:
                print("RX timeout (no bytes)")
            return None

        if self.log_frames:
            print("RX raw  :", ubinascii.hexlify(buffer).decode().upper())

        start_byte = buffer[0]
        if start_byte not in (START_BYTE_SHORT, START_BYTE_LONG):
            if self.log_frames:
                print("RX error: bad STX")
            return None

        if buffer[-1] != END_BYTE:
            if self.log_frames:
                print("RX error: missing ETX")
            return None

        if start_byte == START_BYTE_SHORT:
            if len(buffer) < 1 + 1 + 1 + 2 + 1:
                if self.log_frames:
                    print("RX error: frame too short for header/CRC")
                return None
            data_len = buffer[1]
            body_start = 2
        else:
            if len(buffer) < 1 + 2 + 1 + 2 + 1:
                if self.log_frames:
                    print("RX error: frame too short for header/CRC")
                return None
            data_len = (buffer[1] << 8) | buffer[2]
            body_start = 3

        body_end = body_start + data_len
        if len(buffer) < body_end + 3:
            if self.log_frames:
                print("RX error: frame too short for CRC")
            return None

        body = buffer[body_start:body_end]
        received_crc = (buffer[body_end] << 8) | buffer[body_end + 1]
        calc_crc = self._calc_crc16(body)
        if received_crc != calc_crc:
            if self.log_frames:
                print("RX error: CRC mismatch", received_crc, "!=", calc_crc)
            return None

        cmd = body[0]
        data = body[1:]
        if self.log_frames:
            print("RX len  :", data_len)
            print("RX cmd  :", hex(cmd), "| data:", ubinascii.hexlify(data).decode().upper())
        return cmd, data

    # -----------------------------
    # Higher-level helpers
    # -----------------------------
    def send_keep_alive(self):
        self.send_command(CMD_KEEP_ALIVE)
        return self.read_response()

    def send_speed_command(self, erpm: int):
        payload = ustruct.pack(">i", erpm)
        self.send_command(CMD_SET_SPEED, payload)
        self.read_response(expect_silence=True)

    def send_brake_current(self, current_amps: float):
        """
        Command a braking current (amps). Positive values request stronger braking.
        Scaling: value * 1000 per FTESC spec §3.1.6 (int32 big endian).
        """
        if current_amps < 0:
            current_amps = 0.0
        milli_amps = int(current_amps * 1000)
        payload = ustruct.pack(">i", milli_amps)
        self.send_command(CMD_SET_BRAKE_CURRENT, payload)
        self.read_response(expect_silence=True)

    def send_drive_current(self, current_amps: float):
        """
        Command a motor drive current (amps). Positive = forward torque, negative = reverse.
        Scaling: value * 1000 per FTESC spec §3.1.4 (int32 big endian).
        """
        milli_amps = int(current_amps * 1000)
        payload = ustruct.pack(">i", milli_amps)
        self.send_command(CMD_SET_CURRENT, payload)
        self.read_response(expect_silence=True)

    def request_telemetry(self):
        self.send_command(CMD_OBTAIN_DATA_ONCE)
        resp = self.read_response()
        if not resp:
            return None
        cmd, data = resp
        if cmd != CMD_OBTAIN_DATA_ONCE:
            if self.log_frames:
                print("Telemetry warning: expected CMD 0x00, got", hex(cmd))
            return None
        return self._decode_telemetry(data)

    def _decode_telemetry(self, data: bytes) -> None:
        if len(data) < 28:
            print("Telemetry error: expected 28 data bytes, got", len(data))
            return

        mcu_id = data[0]
        error_code = data[1]
        battery_voltage = ustruct.unpack(">h", data[2:4])[0] / 100.0
        battery_current = ustruct.unpack(">i", data[4:8])[0] / 1000000.0
        motor_current = ustruct.unpack(">i", data[8:12])[0] / 1000000.0
        motor_erpm = ustruct.unpack(">i", data[12:16])[0]
        duty_percent = ustruct.unpack(">h", data[16:18])[0] / 100.0
        mos_temp = ustruct.unpack(">h", data[18:20])[0] / 100.0
        motor_temp = ustruct.unpack(">h", data[20:22])[0] / 100.0
        cpu_util = ustruct.unpack(">h", data[22:24])[0] / 100.0

        info = {
            "mcu_id": mcu_id,
            "error_code": error_code,
            "battery_voltage": battery_voltage,
            "battery_current": battery_current,
            "motor_current": motor_current,
            "motor_erpm": motor_erpm,
            "duty_percent": duty_percent,
            "mosfet_temp": mos_temp,
            "motor_temp": motor_temp,
            "cpu_utilization": cpu_util,
        }
        if self.log_frames:
            print(
                "Telemetry -> MCU:{:d} Err:{:d} Vbatt:{:.2f}V Ibatt:{:.2f}A Imotor:{:.2f}A "
                "eRPM:{} Duty:{:.1f}% MOS:{:.1f}°C Motor:{:.1f}°C CPU:{:.1f}%".format(
                    mcu_id,
                    error_code,
                    battery_voltage,
                    battery_current,
                    motor_current,
                    motor_erpm,
                    duty_percent,
                    mos_temp,
                    motor_temp,
                    cpu_util,
                )
            )
        return info
