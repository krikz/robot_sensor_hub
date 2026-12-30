"""Прошивка в эмуляторе RP2040: запуск, «железо» и хост на линиях USB и UART.

Проверки с пометкой ``emulator`` гоняют настоящий собранный UF2 в rp2040js. Время в них -
время прошивки, а не настенное: эмулятор идёт медленнее железа, и ждать приходится по часам
самой платы. Если нет node, пакетов эмулятора или собранной прошивки, проверки пропускаются.
"""

from __future__ import annotations

import json
import shutil
import socket
import subprocess
import tempfile
import time
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Union

import pytest

from rsh import messages as m
from rsh.codec import Frame, FrameParser, encode_frame

ROOT = Path(__file__).resolve().parents[2]
EMULATOR_DIR = ROOT / "tools" / "emulator"
FIRMWARE = ROOT / ".pio" / "build" / "yd_rp2040" / "firmware.uf2"
#: Сборка под старую плату SENSOR_HUB v1.0 (``pio run -e yd_rp2040_v1``).
FIRMWARE_V1 = ROOT / ".pio" / "build" / "yd_rp2040_v1" / "firmware.uf2"
#: Сколько настенных секунд разрешено на одну секунду времени прошивки, прежде чем считать, что эмулятор завис.
WALL_PER_VIRTUAL = 25.0
#: Сколько раз пробовать запустить эмулятор, если порт перехватили между выбором и запуском.
START_ATTEMPTS = 3
#: Сколько настенных секунд подряд читать одну линию.
POLL_LIMIT_S = 0.05


class Board:
    """Управление «железом» вокруг модуля: входы АЦП, датчики, тахометры, весы, кнопка."""

    def __init__(self, port: int) -> None:
        self._socket = socket.create_connection(("127.0.0.1", port), timeout=10)
        self._file = self._socket.makefile("rw", encoding="utf-8", newline="\n")

    def call(self, **command) -> dict:
        self._file.write(json.dumps(command) + "\n")
        self._file.flush()
        reply = json.loads(self._file.readline())
        assert "error" not in reply, reply
        return reply

    def state(self) -> dict:
        return self.call(cmd="state")

    def now_ms(self) -> float:
        return self.state()["time_ms"]

    def close(self) -> None:
        self._socket.close()


class Host:
    """Хост на одной линии платы."""

    def __init__(self, port: int) -> None:
        self._socket = socket.create_connection(("127.0.0.1", port), timeout=10)
        self._socket.settimeout(0.02)
        self.parser = FrameParser()
        self.seq = 0
        self.bytes_received = 0

    def send(self, command) -> int:
        """Отправить команду ``(тип, данные)``; возвращает её номер."""
        msg_type, payload = command
        seq = self.seq
        self._socket.sendall(encode_frame(int(msg_type), seq, payload))
        self.seq = (self.seq + 1) & 0xFF
        return seq

    def send_raw(self, data: bytes) -> None:
        self._socket.sendall(data)

    def send_text(self, line: str) -> None:
        self._socket.sendall(line.encode("ascii") + b"\r\n")

    def poll(self) -> List[Union[Frame, str]]:
        """Что успело прийти к этому моменту.

        Не дольше ``POLL_LIMIT_S``: на быстрой машине плата шлёт чаще, чем кончается ожидание, и без
        предела чтение не возвращалось бы, пока время прошивки уходит вперёд.
        """
        found: List[Union[Frame, str]] = []
        limit = time.monotonic() + POLL_LIMIT_S
        while time.monotonic() < limit:
            try:
                data = self._socket.recv(8192)
            except socket.timeout:
                break
            if not data:
                break
            self.bytes_received += len(data)
            found.extend(self.parser.feed(data))
        return found

    def close(self) -> None:
        self._socket.close()


class Emulator:
    def __init__(self, process: subprocess.Popen, usb_port: int, uart_port: int, control_port: int) -> None:
        self.process = process
        self.usb_port = usb_port
        self.uart_port = uart_port
        self.board = Board(control_port)
        self._hosts: List[Host] = []
        #: Сколько времени прошивки на самом деле прошло за последний ``run``: он чуть длиннее заказанного.
        self.last_run_ms = 0.0

    def usb(self) -> Host:
        return self._open(self.usb_port)

    def uart(self) -> Host:
        return self._open(self.uart_port)

    def _open(self, port: int) -> Host:
        host = Host(port)
        self._hosts.append(host)
        return host

    def run(
        self,
        virtual_ms: float,
        hosts: Sequence[Host] = (),
        heartbeat: bool = True,
    ) -> Dict[Host, List[Union[Frame, str]]]:
        """Дать прошивке поработать ``virtual_ms`` её времени и собрать всё, что пришло хостам.

        ``heartbeat`` - слать ли с хостов «я жив», пока идёт ожидание.
        """
        received: Dict[Host, List[Union[Frame, str]]] = {host: [] for host in hosts}
        start_ms = self.board.now_ms()
        deadline = time.time() + 10.0 + virtual_ms / 1000.0 * WALL_PER_VIRTUAL
        last_beat = 0.0
        while self.board.now_ms() - start_ms < virtual_ms:
            assert time.time() < deadline, "эмулятор не успевает: прошивка зависла?"
            assert self.process.poll() is None, "эмулятор завершился"
            if heartbeat and time.time() - last_beat > 0.15:
                last_beat = time.time()
                for host in hosts:
                    host.send(m.cmd_heartbeat())
            for host in hosts:
                received[host].extend(host.poll())
            time.sleep(0.01)
        for host in hosts:
            received[host].extend(host.poll())
        self.last_run_ms = self.board.now_ms() - start_ms
        return received

    def close(self) -> None:
        for host in self._hosts:
            host.close()
        self.board.close()
        self.process.kill()
        self.process.wait(timeout=10)


def parsed(items: Iterable[Union[Frame, str]], kind: Optional[type] = None) -> list:
    """Сообщения из принятого (строки пропускаются); ``kind`` оставляет один тип."""
    out = []
    for item in items:
        if isinstance(item, str):
            continue
        message = m.parse(item)
        if kind is None or isinstance(message, kind):
            out.append(message)
    return out


def texts(items: Iterable[Union[Frame, str]]) -> List[str]:
    return [item for item in items if isinstance(item, str)]


def _free_ports(count: int) -> List[int]:
    """Разные свободные порты: ни один не отпускается, пока не выбраны все."""
    probes = [socket.socket() for _ in range(count)]
    try:
        for probe in probes:
            probe.bind(("127.0.0.1", 0))
        return [probe.getsockname()[1] for probe in probes]
    finally:
        for probe in probes:
            probe.close()


def _missing(firmware: Optional[Path] = None) -> Optional[str]:
    """Чего не хватает для запуска; ``firmware=None`` - проверить только эмулятор."""
    if shutil.which("node") is None:
        return "нет node"
    if not (EMULATOR_DIR / "node_modules" / "rp2040js").is_dir():
        return "нет пакетов эмулятора: npm install в tools/emulator"
    if not (EMULATOR_DIR / "bootrom.mjs").is_file():
        return "нет загрузчика RP2040: npm run bootrom в tools/emulator"
    if firmware is not None and not firmware.is_file():
        return f"прошивка не собрана: pio run -e {firmware.parent.name}"
    return None


class PortTaken(Exception):
    """Порт, выбранный для эмулятора, успел занять кто-то другой."""


def _start(extra_arguments: Sequence[str], firmware: Path = FIRMWARE) -> Emulator:
    for _ in range(START_ATTEMPTS - 1):
        try:
            return _launch(extra_arguments, firmware)
        except PortTaken:
            continue
    return _launch(extra_arguments, firmware)


def _launch(extra_arguments: Sequence[str], firmware: Path) -> Emulator:
    usb_port, uart_port, control_port = _free_ports(3)
    with tempfile.TemporaryFile() as errors:
        process = subprocess.Popen(
            [
                "node",
                "run.mjs",
                "--uf2",
                str(firmware),
                "--usb-port",
                str(usb_port),
                "--uart-port",
                str(uart_port),
                "--control-port",
                str(control_port),
                *extra_arguments,
            ],
            cwd=EMULATOR_DIR,
            stdout=subprocess.DEVNULL,
            stderr=errors,
        )
        instance = None
        try:
            deadline = time.time() + 30
            while instance is None:
                if process.poll() is not None:
                    errors.seek(0)
                    reason = errors.read().decode("utf-8", "replace")
                    if "EADDRINUSE" in reason:
                        raise PortTaken(reason)
                    raise AssertionError(f"эмулятор не запустился: {reason[-1500:]}")
                assert time.time() < deadline, "эмулятор не открыл порт управления"
                try:
                    instance = Emulator(process, usb_port, uart_port, control_port)
                except OSError:
                    time.sleep(0.1)
            while not instance.board.state()["usb_enumerated"]:
                assert time.time() < deadline, "плата не появилась на USB"
                time.sleep(0.05)
            return instance
        except BaseException:
            if instance is not None:
                instance.close()
            else:
                process.kill()
            raise


@pytest.fixture
def emulator_factory():
    """Запуск прошивки с ключами эмулятора (например ``--key-held``); всё запущенное гасится после проверки.

    ``firmware`` - другая сборка, например :data:`FIRMWARE_V1`.
    """
    reason = _missing()
    if reason:
        pytest.skip(reason)
    started: List[Emulator] = []

    def start(*extra_arguments: str, firmware: Path = FIRMWARE) -> Emulator:
        reason = _missing(firmware)
        if reason:
            pytest.skip(reason)
        instance = _start(extra_arguments, firmware)
        started.append(instance)
        return instance

    yield start
    for instance in started:
        instance.close()


@pytest.fixture
def emulator(emulator_factory):
    """Свежий запуск прошивки на голом модуле; хосты подключаются в самой проверке."""
    return emulator_factory()


@pytest.fixture(scope="module")
def shared_emulator():
    """Один запуск прошивки на все проверки файла - там, где долго запускается само «железо» вокруг неё."""
    reason = _missing(FIRMWARE)
    if reason:
        pytest.skip(reason)
    instance = _start(())
    yield instance
    instance.close()
