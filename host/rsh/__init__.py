"""Протокол платы датчиков робота (robot_sensor_hub) со стороны хоста.

``codec`` - кадры COBS + CRC16, ``messages`` - разбор сообщений и сборка команд,
``monitor`` - просмотр потока в консоли (``python -m rsh.monitor``).
"""

from .codec import Frame, FrameParser, cobs_decode, cobs_encode, crc16_ccitt, encode_frame
from .messages import PROTOCOL_VERSION, Cmd, Msg, ProtocolError, parse

__all__ = [
    "Cmd",
    "Frame",
    "FrameParser",
    "Msg",
    "PROTOCOL_VERSION",
    "ProtocolError",
    "cobs_decode",
    "cobs_encode",
    "crc16_ccitt",
    "encode_frame",
    "parse",
]
