"""What a faulted GIM6010 drive says is wrong, and getting it back without the power switch.

The heartbeat carries only the axis error and four flags (motor, encoder,
controller, system). The drive keeps the detail in four registers that
Get_Error (0x03) returns; the tables are those of gim6010/can_control
(ODrive 0.5.x bits, the protocol manual's section 4.1).

DriveBus is the panel's second writing socket on the bus, after the E-stop's:
it asks for those registers, sends Clear_Errors (0x18) and, for a drive that
keeps its fault, Reboot (0x16), which is what cycling the supply does to the
drive. It is used by the recovery only, on drives that are not armed.
"""

from __future__ import annotations

import socket
import struct
import time

GET_ERROR, REBOOT, CLEAR_ERRORS = 0x03, 0x16, 0x18
_FRAME = struct.Struct("=IB3x8s")
FLAG_NAMES = {1: "motor", 2: "encoder", 4: "controller", 8: "system"}
ERROR_TYPES = {"motor": 0, "encoder": 1, "controller": 3, "system": 4}

AXIS = {0x01: "INVALID_STATE", 0x40: "MOTOR_FAILED", 0x80: "SENSORLESS_ESTIMATOR_FAILED",
        0x100: "ENCODER_FAILED", 0x200: "CONTROLLER_FAILED", 0x800: "WATCHDOG_TIMER_EXPIRED",
        0x1000: "MIN_ENDSTOP_PRESSED", 0x2000: "MAX_ENDSTOP_PRESSED", 0x4000: "ESTOP_REQUESTED",
        0x20000: "HOMING_WITHOUT_ENDSTOP", 0x40000: "OVER_TEMP", 0x80000: "UNKNOWN_POSITION",
        0x100000: "CAN_BUS_FAILED"}
MOTOR = {0x01: "PHASE_RESISTANCE_OUT_OF_RANGE", 0x02: "PHASE_INDUCTANCE_OUT_OF_RANGE",
         0x08: "DRV_FAULT", 0x10: "CONTROL_DEADLINE_MISSED", 0x80: "MODULATION_MAGNITUDE",
         0x400: "CURRENT_SENSE_SATURATION", 0x1000: "CURRENT_LIMIT_VIOLATION",
         0x10000: "MODULATION_IS_NAN", 0x20000: "MOTOR_THERMISTOR_OVER_TEMP",
         0x40000: "FET_THERMISTOR_OVER_TEMP", 0x80000: "TIMER_UPDATE_MISSED",
         0x100000: "CURRENT_MEASUREMENT_UNAVAILABLE", 0x200000: "CONTROLLER_FAILED",
         0x400000: "I_BUS_OUT_OF_RANGE", 0x800000: "BRAKE_RESISTOR_DISARMED",
         0x1000000: "SYSTEM_LEVEL", 0x2000000: "BAD_TIMING", 0x4000000: "UNKNOWN_PHASE_ESTIMATE",
         0x8000000: "UNKNOWN_PHASE_VEL", 0x10000000: "UNKNOWN_TORQUE",
         0x20000000: "UNKNOWN_CURRENT_COMMAND", 0x40000000: "UNKNOWN_CURRENT_MEASUREMENT",
         0x80000000: "UNKNOWN_VBUS_VOLTAGE", 0x100000000: "UNKNOWN_VOLTAGE_COMMAND",
         0x200000000: "UNKNOWN_GAINS", 0x400000000: "CONTROLLER_INITIALIZING",
         0x800000000: "UNBALANCED_PHASES"}
ENCODER = {0x01: "UNSTABLE_GAIN", 0x02: "CPR_POLEPAIRS_MISMATCH", 0x04: "NO_RESPONSE",
           0x08: "UNSUPPORTED_ENCODER_MODE", 0x10: "ILLEGAL_HALL_STATE",
           0x20: "INDEX_NOT_FOUND_YET", 0x40: "ABS_SPI_TIMEOUT", 0x80: "ABS_SPI_COM_FAIL",
           0x100: "ABS_SPI_NOT_READY", 0x200: "HALL_NOT_CALIBRATED_YET",
           0x400: "SEC_ENC_COM_FAIL"}
CONTROLLER = {0x01: "OVERSPEED", 0x02: "INVALID_INPUT_MODE", 0x04: "UNSTABLE_GAIN",
              0x08: "INVALID_MIRROR_AXIS", 0x10: "INVALID_LOAD_ENCODER",
              0x20: "INVALID_ESTIMATE", 0x40: "INVALID_CIRCULAR_RANGE",
              0x80: "SPINOUT_DETECTED"}
SYSTEM = {0x01: "CONTROL_ITERATION_MISSED", 0x02: "DC_BUS_UNDER_VOLTAGE",
          0x04: "DC_BUS_OVER_VOLTAGE", 0x08: "DC_BUS_OVER_REGEN_CURRENT",
          0x10: "DC_BUS_OVER_CURRENT", 0x20: "BRAKE_DEADTIME_VIOLATION",
          0x40: "BRAKE_DUTY_CYCLE_NAN", 0x80: "INVALID_BRAKE_RESISTANCE"}
TABLES = {"motor": MOTOR, "encoder": ENCODER, "controller": CONTROLLER, "system": SYSTEM}

# What these mean on this robot, in a sentence, for the ones a hop or a fall brings.
HINTS = {
    "DC_BUS_OVER_VOLTAGE": "the supply rose above the drive's limit: braking energy with "
                           "nowhere to go (a landing, a hard stop)",
    "DC_BUS_OVER_REGEN_CURRENT": "more current came back into the supply than "
                                 "dc_max_negative_current allows (a landing, a hard stop)",
    "DC_BUS_UNDER_VOLTAGE": "the supply sagged below the drive's limit (a take-off, a weak "
                            "battery or thin cable)",
    "DC_BUS_OVER_CURRENT": "the drive drew more than dc_max_positive_current",
    "CURRENT_LIMIT_VIOLATION": "the phase current ran past its limit plus margin",
    "SPINOUT_DETECTED": "the motor turned without the torque to explain it",
    "OVERSPEED": "the motor turned faster than the drive's velocity limit allows",
}
# Clearing these from a phone would hide what must be looked at or waited for.
HOLD = {"OVER_TEMP": "a drive is too hot: let it cool",
        "MOTOR_THERMISTOR_OVER_TEMP": "a motor is too hot: let it cool",
        "FET_THERMISTOR_OVER_TEMP": "a drive's power stage is too hot: let it cool",
        "ENCODER_FAILED": "an encoder fault: check the drive before it moves again",
        "NO_RESPONSE": "an encoder does not answer: check the drive before it moves again",
        "ABS_SPI_COM_FAIL": "an encoder's link fails: check the drive before it moves again",
        "PHASE_RESISTANCE_OUT_OF_RANGE": "a motor phase measures wrong: check the wiring",
        "PHASE_INDUCTANCE_OUT_OF_RANGE": "a motor phase measures wrong: check the wiring",
        "DRV_FAULT": "the gate driver reports a fault: check the drive",
        "UNBALANCED_PHASES": "the motor's phases are unbalanced: check the wiring"}


def names(table: dict[int, str], value: int) -> list[str]:
    known = [name for bit, name in table.items() if value & bit]
    rest = value & ~sum(table)
    return known + ([f"0x{rest:X}"] if rest else [])


def describe(axis_error: int, flags: int, detail: dict[str, int] | None = None) -> dict:
    """{"names", "text", "hold"} of one drive's fault. `detail`: its Get_Error registers.

    names: every error name; text: them in a sentence, with what the known
    ones mean; hold: why this must not be cleared from the panel, or None.
    """
    found = names(AXIS, axis_error)
    for kind, value in (detail or {}).items():
        found += names(TABLES[kind], value)
    unread = [FLAG_NAMES[bit] for bit in FLAG_NAMES
              if flags & bit and FLAG_NAMES[bit] not in (detail or {})]
    text = ", ".join(found) or "no error"
    if unread:
        text += f" ({' and '.join(unread)} error, detail not read)"
    hints = [HINTS[name] for name in found if name in HINTS]
    if hints:
        text += ": " + "; ".join(hints)
    hold = next((HOLD[name] for name in found if name in HOLD), None)
    # An encoder flag whose register could not be read is held all the same.
    if hold is None and flags & 2 and "encoder" not in (detail or {}):
        hold = "an encoder error whose detail could not be read: check the drive"
    return {"names": found, "text": text, "hold": hold}


def frame(node: int, command: int, data: bytes = b"") -> bytes:
    if not 0 <= node <= 63:
        raise ValueError("GIM6010 node_id must be in [0, 63]")
    return _FRAME.pack(node << 5 | command, 8, data.ljust(8, b"\0"))


class DriveBus:
    """Get_Error, Clear_Errors and Reboot on the drives' bus, one short-lived socket a call."""

    def __init__(self, interface: str, nodes: list[int]) -> None:
        self.interface = interface
        self.nodes = list(nodes)

    def _socket(self, replies_from: int | None = None) -> socket.socket:
        sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            if replies_from is None:
                sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, b"")
            else:
                sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                                struct.pack("=II", replies_from << 5 | GET_ERROR, 0x7FF))
            sock.bind((self.interface,))
        except OSError:
            sock.close()
            raise
        return sock

    def errors(self, node: int, kinds: list[str] | None = None, timeout: float = 0.3) -> dict[str, int]:
        """The drive's error registers that answer: {"motor": bits, ...}."""
        out: dict[str, int] = {}
        try:
            sock = self._socket(node)
        except (OSError, AttributeError):
            return out
        try:
            for kind in kinds or list(ERROR_TYPES):
                try:
                    # The answer does not say which register it is: one that
                    # came after its time must not be taken for the next.
                    sock.setblocking(False)
                    try:
                        while True:
                            sock.recv(_FRAME.size)
                    except OSError:
                        pass
                    sock.settimeout(timeout)
                    sock.send(frame(node, GET_ERROR, bytes([ERROR_TYPES[kind]])))
                    _, length, data = _FRAME.unpack(sock.recv(_FRAME.size))
                    out[kind] = int.from_bytes(data[:length], "little")
                except OSError:        # no answer: the heartbeat's flag is all there is
                    continue
        finally:
            sock.close()
        return out

    def _send_all(self, command: int, nodes: list[int] | None) -> int:
        sock = self._socket()
        try:
            sock.settimeout(0.2)
            targets = self.nodes if nodes is None else nodes
            for node in targets:
                sock.send(frame(node, command))
                time.sleep(0.002)
            return len(targets)
        finally:
            sock.close()

    def clear(self, nodes: list[int] | None = None) -> int:
        return self._send_all(CLEAR_ERRORS, nodes)

    def reboot(self, nodes: list[int]) -> int:
        return self._send_all(REBOOT, nodes)
