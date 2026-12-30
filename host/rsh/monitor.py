"""Просмотр потока платы датчиков в консоли и отправка команд.

    python -m rsh.monitor COM7
    python -m rsh.monitor /dev/sensor_hub --sim on --speed 10
    python -m rsh.monitor socket://127.0.0.1:4001          # прошивка в эмуляторе

Нужен pyserial. Выход - Ctrl+C.
"""

from __future__ import annotations

import argparse
import sys
import time
from typing import List, Optional, Tuple

from . import messages as m
from .codec import Frame, FrameParser, encode_frame

HEARTBEAT_PERIOD = 1.0


def describe(message: m.Message) -> str:
    """Одна строка на сообщение, без потери значимых полей."""
    if isinstance(message, m.Info):
        return (
            f"Info    прошивка {message.version_text}, протокол {message.protocol}, плата {message.board_name}, "
            f"сброс: {m.ResetReason(message.reset_reason).name}, возможности 0x{message.capabilities:04X}, "
            f"кристалл {message.uid}, сборка {message.build_id:08x}"
        )
    if isinstance(message, m.Status):
        marks = []
        if message.simulation:
            marks.append(f"ИМИТАЦИЯ x{message.sim_speed}")
        marks.append("в плате хаба" if message.hub_present else "голый модуль")
        if message.estop is not None:
            marks.append("ГРИБОК НАЖАТ" if message.estop else "грибок не нажат")
        if message.power_off_pending:
            marks.append("СНИМАЕМ ПИТАНИЕ")
        if message.water:
            marks.append("ВОДА")
        errors = ", ".join(m.error_names(message.errors)) or "нет"
        chip = "--" if message.chip_temp_c is None else f"{message.chip_temp_c:.1f}"
        return (
            f"Status  {message.uptime_ms / 1000:.0f} с, {', '.join(marks)}, флаги 0x{message.flags:04X}, ошибки: {errors}, "
            f"кристалл {chip} °C, цикл до {message.loop_max_ms:.1f} мс, "
            f"отброшено {message.tx_dropped}, битых {message.rx_errors}"
        )
    if isinstance(message, m.Temps):
        cells = ["--" if value is None else f"{value:.1f}" for value in message.temps_c]
        humidity = ["--" if value is None else f"{value:.0f}" for value in message.humidity_pct]
        return f"Temps   °C: {' '.join(cells)}   влажность %: {' '.join(humidity)}"
    if isinstance(message, m.Fans):
        cells = []
        for fan in message.fans:
            mode = "авто" if fan.automatic else "вручную"
            extra = (" СТОИТ" if fan.stalled else "") + (" АВАРИЙНЫЙ" if fan.failsafe else "")
            cells.append(f"{fan.rpm} об/мин {fan.duty_pct:.0f} % {mode}{extra}")
        return "Fans    " + " | ".join(cells)
    if isinstance(message, m.Power):
        if not message.valid:
            return "Power   входы не подключены"
        current = "--" if message.current_a is None else f"{message.current_a:+.2f} А"
        soc = "--" if message.soc_pct is None else f"{message.soc_pct} %"
        dock = "в доке" if message.docked else "не в доке"
        charge = ", заряжаемся" if message.charging else ""
        return (
            f"Power   батарея {message.battery_v:.2f} В ({soc}), ток {current}, док {message.dock_v:.2f} В, "
            f"12 В: {message.v12_v:.2f} В, {dock}{charge}"
        )
    if isinstance(message, m.Load):
        if not message.present:
            return "Load    весов нет"
        return f"Load    {message.grams:.1f} г (отсчёт {message.raw}{', ноль взят' if message.tared else ''})"
    if isinstance(message, m.Tof):
        silent = (m.TOF_NO_DATA, m.TOF_NO_TARGET)
        targets = [distance for distance in message.distances_mm if distance not in silent]
        nearest = f"ближайшее {min(targets)} мм" if targets else "целей нет"
        unknown = message.distances_mm.count(m.TOF_NO_DATA)
        gaps = f", без данных зон {unknown}" if unknown else ""
        return f"Tof     дальномер {message.sensor}, {message.cols}x{message.rows}, {nearest}{gaps}"
    if isinstance(message, m.Hazard):
        water = " ".join("МОКРО" if wet else "сухо" for wet in message.water)
        gas = "датчика нет" if message.gas_raw is None else f"{message.gas_raw}, отвечает {message.gas_heated_s} с"
        return f"Hazard  вода: {water}   газ: {gas}"
    if isinstance(message, m.Log):
        return f"Log     [{message.level}] {message.text}"
    if isinstance(message, m.Ack):
        return f"Ack     команда 0x{message.command:02X} №{message.seq}: {m.AckStatus(message.status).name}"
    return repr(message)


def build_commands(arguments: argparse.Namespace) -> List[Tuple[int, bytes]]:
    commands = [m.cmd_get_info()]
    if arguments.sim is not None:
        commands.append(m.cmd_set_sim(arguments.sim == "on", arguments.speed))
    if arguments.fan is not None:
        index, value = arguments.fan
        fan = m.ALL_FANS if index == "all" else int(index)
        duty = None if value == "auto" else round(float(value) * 255 / 100)
        commands.append(m.cmd_set_fan(fan, duty))
    if arguments.tare:
        commands.append(m.cmd_tare())
    if arguments.power_off is not None:
        commands.append(m.cmd_power_off(arguments.power_off) if arguments.power_off else m.cmd_cancel_power_off())
    if arguments.bootloader:
        commands.append(m.cmd_reboot(to_bootloader=True))
    return commands


def run(arguments: argparse.Namespace) -> int:
    try:
        import serial
    except ImportError:
        print("нужен pyserial: python -m pip install pyserial", file=sys.stderr)
        return 2

    port = serial.serial_for_url(arguments.port, baudrate=arguments.baud, timeout=0.05)
    parser = FrameParser()
    seq = 0
    last_frame_seq: Optional[int] = None
    lost = 0
    last_heartbeat = 0.0
    pending = build_commands(arguments)
    try:
        while True:
            now = time.monotonic()
            if pending or now - last_heartbeat >= HEARTBEAT_PERIOD:
                command = pending.pop(0) if pending else m.cmd_heartbeat()
                port.write(encode_frame(int(command[0]), seq, command[1]))
                seq = (seq + 1) & 0xFF
                last_heartbeat = now
            data = port.read(4096)
            for item in parser.feed(data):
                if isinstance(item, str):
                    print(f"текст   {item}")
                    continue
                assert isinstance(item, Frame)
                if last_frame_seq is not None:
                    lost += (item.seq - last_frame_seq - 1) & 0xFF
                last_frame_seq = item.seq
                try:
                    message = m.parse(item)
                except m.ProtocolError as error:
                    print(f"не разобран кадр 0x{item.type:02X}: {error}")
                    continue
                if isinstance(message, m.Tof) and not arguments.tof:
                    continue
                print(describe(message))
    except KeyboardInterrupt:
        pass
    finally:
        port.close()
    print(f"потеряно кадров: {lost}, битых блоков: {parser.errors}")
    return 0


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Поток платы датчиков робота в консоли")
    parser.add_argument("port", help="COM7, /dev/sensor_hub или socket://127.0.0.1:4001")
    parser.add_argument("--baud", type=int, default=115200, help="скорость UART (для USB не важна)")
    parser.add_argument("--sim", choices=["on", "off"], help="включить или выключить имитацию датчиков")
    parser.add_argument("--speed", type=int, default=0, help="ускорение времени имитации, 1..60")
    parser.add_argument("--fan", nargs=2, metavar=("КУЛЕР", "ПРОЦЕНТ"), help="кулер 0, 1 или all; 0..100 или auto")
    parser.add_argument("--tare", action="store_true", help="взять ноль весов")
    parser.add_argument("--tof", action="store_true", help="показывать кадры дальномеров")
    parser.add_argument(
        "--power-off",
        type=int,
        choices=range(256),
        metavar="СЕКУНД",
        help="снять питание со всего робота через 1..255 секунд; 0 - отменить",
    )
    parser.add_argument("--bootloader", action="store_true", help="перевести плату в загрузчик UF2")
    return run(parser.parse_args(argv))


if __name__ == "__main__":
    sys.exit(main())
