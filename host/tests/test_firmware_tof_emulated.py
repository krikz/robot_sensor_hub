"""Дальномеры VL53L5CX в эмуляторе: запуск, кадры, перенастройка и сбои.

Датчики и шину с мультиплексором изображают ``tools/emulator/vl53l5cx.mjs`` и ``i2c_bus.mjs``. Что прошивка
пишет датчику, сверяется с эталоном - журналом драйвера ST на той же модели (``tools/st_reference``).
Живой датчик эти проверки не заменяют.

Датчик запускается четыре секунды времени платы, поэтому плата одна на весь файл, а перед каждой проверкой
стенд возвращается к двум исправным датчикам.
"""

import json
from pathlib import Path

import pytest

from rsh import messages as m

from conftest import parsed, texts

pytestmark = pytest.mark.emulator

REFERENCE = json.loads((Path(__file__).parent / "data" / "vl53l5cx_reference.json").read_text(encoding="utf-8"))
SCENE = REFERENCE["scene"]
# Вызовы драйвера ST, которым отвечают действия прошивки; порядок - в tools/st_reference/main.c.
START_CALLS = REFERENCE["calls"][0:7]     # от «датчик на месте?» до пуска: 8x8, 5 Гц
RETUNE_CALLS = REFERENCE["calls"][7:13]   # останов, 4x4, 10 Гц, снова пуск
STOP_CALLS = REFERENCE["calls"][13:14]

SENSORS = (0, 1)
PAIR = 0b11
SIDE, RATE_HZ = 8, 5
ALL_FRAMES = [pytest.approx(1.0, abs=0.12)] * 2   # на краях окна набегает кадр-другой
HEALTHY = {
    "id": 0xF0, "revision": 0x02, "hang": False, "nack_every": 0, "corrupt_uploads": 0, "boot_status": 0x01, "step": 0,
}


class Stand:
    """Плата с дальномерами на каналах 0 и 1 и хост на её USB."""

    def __init__(self, emulator):
        self.emulator = emulator
        self.board = emulator.board
        self.usb = emulator.usb()
        self.board.call(cmd="hub", present=True)
        self.polled_ms = self.board.now_ms()
        self.span_ms = 0.0
        self.first_start = self.restore()
        self.first_logs = [self.sensor(channel, log=True)["log"] for channel in SENSORS]

    def sensor(self, channel, **options):
        """Поменять модель датчика и узнать её состояние."""
        return self.board.call(cmd="tof", channel=channel, **options)

    def counters(self):
        """Сколько раз датчикам загружали программу и запускали измерения."""
        states = [self.sensor(channel) for channel in SENSORS]
        return [(state["uploads"], state["starts"]) for state in states]

    def run(self, virtual_ms):
        """Дать плате поработать; ``span_ms`` - за сколько её времени накопилось принятое.

        Плата не ждёт проверку: пока та занята другим, кадры копятся, а быстрый эмулятор успевает уйти вперёд.
        """
        got = self.emulator.run(virtual_ms, [self.usb])[self.usb]
        now_ms = self.board.now_ms()
        self.span_ms, self.polled_ms = now_ms - self.polled_ms, now_ms
        return got

    def share_of_frames(self, got, sensor, rate_hz=RATE_HZ):
        """Какая доля кадров датчика пришла за последний ``run``."""
        return len(frames_of(got, sensor)) / (rate_hz * self.span_ms / 1000.0)

    def run_until(self, ready, limit_ms, waiting_for):
        """Копить принятое, пока ``ready(принятое)`` не станет правдой."""
        got = []
        started_ms = self.board.now_ms()
        while not ready(got):
            assert self.board.now_ms() - started_ms < limit_ms, f"не дождались за {limit_ms} мс: {waiting_for}"
            got.extend(self.run(100))
        return got

    def set_tof(self, mask, side=SIDE, rate_hz=RATE_HZ):
        """Отправить ``SetTof``; возвращает ответ платы и всё, что пришло до него."""
        seq = self.usb.send(m.cmd_set_tof(mask, side, rate_hz))

        def answers(got):
            return [ack for ack in parsed(got, m.Ack) if (ack.command, ack.seq) == (m.Cmd.SET_TOF, seq)]

        got = self.run_until(answers, 1000, "ответ на SetTof")
        return m.AckStatus(answers(got)[0].status), got

    def run_until_frames(self, sensors, side=SIDE, limit_ms=15000):
        def all_seen(got):
            return set(sensors) <= {tof.sensor for tof in parsed(got, m.Tof) if tof.cols == side}

        return self.run_until(all_seen, limit_ms, f"кадры {side}x{side} от датчиков {sorted(sensors)}")

    def restore(self):
        """Вернуть два исправных датчика: 8x8, 5 Гц, сцена из эталона. Возвращает всё, что при этом пришло."""
        for channel in range(m.TOF_SENSORS):
            self.sensor(channel, present=channel in SENSORS, **HEALTHY, **SCENE)
        self.board.call(cmd="mux", bus=1, present=True)
        self.usb.send(m.cmd_set_sim(False, 0))
        got = []
        for _ in range(6):   # мультиплексор плата ищет раз в две секунды, до этого отвечает «недоступно»
            status, before = self.set_tof(PAIR)
            got.extend(before)
            if status == m.AckStatus.OK:
                break
            got.extend(self.run(500))
        assert status == m.AckStatus.OK
        got.extend(self.run_until_frames(SENSORS, limit_ms=45000))
        return got


@pytest.fixture(scope="module")
def running_stand(shared_emulator):
    return Stand(shared_emulator)


@pytest.fixture
def stand(running_stand):
    """Два исправных датчика; после проверки у моделей не должно быть новых нарушений."""
    running_stand.restore()
    known = [len(running_stand.sensor(channel, reset_log=True)["violations"]) for channel in range(m.TOF_SENSORS)]
    yield running_stand
    for channel, count in enumerate(known):
        assert running_stand.sensor(channel)["violations"][count:] == [], f"датчику {channel} досталось не по правилам ST"
    state = running_stand.board.state()
    assert state["watchdog_triggers"] == 0 and not state["halted"]
    assert running_stand.usb.parser.errors == 0


def assert_same_writes(log, calls):
    """Датчику записано то же и в том же порядке, что пишет драйвер ST, а паузы не короче."""
    expected = [entry for call in calls for entry in call["log"]]
    assert [entry["what"] for entry in log] == [what for _, what in expected]
    hurried = [(entry["what"], entry["gap_ms"], pause) for entry, (pause, _) in zip(log, expected) if entry["gap_ms"] < pause]
    assert hurried == []


def expected_distances(frame):
    """Что плата должна отдать хосту, когда драйвер ST прочитал ``[состояние зоны, мм]``."""
    distances = []
    for status, distance_mm in frame["zones"]:
        if status == 255:
            distances.append(m.TOF_NO_TARGET)
        elif status in (5, 6, 9):
            distances.append(max(1, distance_mm))
        else:
            distances.append(m.TOF_NO_DATA)
    return tuple(distances)


def frames_of(got, sensor):
    return [tof for tof in parsed(got, m.Tof) if tof.sensor == sensor]


def rangefinder_lines(got):
    return [log.text for log in parsed(got, m.Log) if log.text.startswith("rangefinder")]


def error_names_seen(got):
    return {name for status in parsed(got, m.Status) for name in m.error_names(status.errors)}


def test_start_repeats_the_st_driver(running_stand):
    got = running_stand.first_start
    for channel, log in zip(SENSORS, running_stand.first_logs):
        assert_same_writes(log, START_CALLS)
        started = [line for line in rangefinder_lines(got) if line.startswith(f"rangefinder {channel}: 8x8 at 5 Hz")]
        assert len(started) == 1, rangefinder_lines(got)
    assert running_stand.counters() == [(1, 1), (1, 1)]
    assert error_names_seen(got) == set()
    statuses = parsed(got, m.Status)
    assert statuses[-1].tof_mask == PAIR and statuses[-1].flags & m.FLAG_TOF_ACTIVE
    assert max(status.loop_max_ms for status in statuses) < 5.0, "запуск датчика держит основной цикл"


def test_frames_match_the_st_driver(stand):
    stand.sensor(1, step=10)   # каждый кадр на сантиметр дальше прошлого, после восьмого - сначала
    stand.run(600)
    got = stand.run(4000)
    still, moving = frames_of(got, 0), frames_of(got, 1)
    assert [stand.share_of_frames(got, channel) for channel in SENSORS] == ALL_FRAMES
    assert {(tof.cols, tof.rows, tof.simulated) for tof in still + moving} == {(8, 8, False)}
    assert {tof.distances_mm for tof in still} == {expected_distances(REFERENCE["frames"][0])}

    zones = REFERENCE["frames"][0]["zones"]
    zone = next(zone for zone, (status, distance_mm) in enumerate(zones) if status == 5 and distance_mm > 1)
    track = [tof.distances_mm[zone] for tof in moving]
    steps = {after - before for before, after in zip(track, track[1:])}
    assert steps == {10, -70}, f"кадр потерян или пришёл дважды: {track}"
    assert error_names_seen(got) == set()


def test_grid_change_does_not_reload_the_program(stand):
    uploads = [uploads for uploads, _ in stand.counters()]
    status, _ = stand.set_tof(PAIR, side=4, rate_hz=10)
    assert status == m.AckStatus.OK
    stand.run_until_frames(SENSORS, side=4, limit_ms=3000)
    for channel in SENSORS:
        assert_same_writes(stand.sensor(channel, log=True)["log"], RETUNE_CALLS)
    assert [uploads for uploads, _ in stand.counters()] == uploads

    got = stand.run(2000)
    assert [stand.share_of_frames(got, channel, rate_hz=10) for channel in SENSORS] == ALL_FRAMES
    assert {tof.distances_mm for tof in parsed(got, m.Tof)} == {expected_distances(REFERENCE["frames"][1])}


def test_impossible_grid_or_rate_is_refused(stand):
    before = stand.counters()
    for side, rate_hz in ((8, 16), (4, 61), (5, 5), (8, 0)):
        status, _ = stand.set_tof(PAIR, side, rate_hz)
        assert status == m.AckStatus.BAD_VALUE, (side, rate_hz)
    got = stand.run(1000)
    assert {(tof.sensor, tof.cols) for tof in parsed(got, m.Tof)} == {(0, 8), (1, 8)}
    assert stand.counters() == before
    assert [stand.sensor(channel, log=True)["log"] for channel in SENSORS] == [[], []]


def test_removed_sensor_stops_measuring(stand):
    status, _ = stand.set_tof(0b10)
    assert status == m.AckStatus.OK
    stand.run(300)
    got = stand.run(4000)
    assert [stand.share_of_frames(got, channel) for channel in SENSORS] == [0, ALL_FRAMES[1]]
    assert_same_writes(stand.sensor(0, log=True)["log"], STOP_CALLS)
    assert stand.sensor(0)["stage"] == "ready", "датчик остался включённым"
    assert stand.sensor(1, log=True)["log"] == [], "второй датчик зачем-то перенастроили"
    assert error_names_seen(got) == set()


def test_lost_sensor_is_found_again(stand):
    before = stand.counters()
    stand.sensor(0, present=False)
    got = stand.run(4000)
    assert rangefinder_lines(got) == ["rangefinder 0: lost, searching"]
    assert error_names_seen(got) == {"tof_sensor"}
    assert stand.share_of_frames(got, 1) == ALL_FRAMES[1]

    stand.sensor(0, present=True)
    got = stand.run_until_frames([0])
    assert any(line.startswith("rangefinder 0: 8x8 at 5 Hz, started") for line in rangefinder_lines(got))
    (uploads, starts), second = before
    assert stand.counters() == [(uploads + 1, starts + 1), second]
    stand.run(1200)   # признак держится до следующего Status
    assert error_names_seen(stand.run(1500)) == set()


def test_foreign_chip_and_empty_channel_are_left_alone(stand):
    stand.sensor(2, present=True, revision=0x0C)   # так отвечает VL53L8CX
    before = stand.counters()
    uploads = stand.sensor(2)["uploads"]
    status, got = stand.set_tof(0b1111)
    assert status == m.AckStatus.OK
    later = stand.run(5000)   # датчик, которого нет, плата ищет раз в две секунды, но пишет об этом один раз
    assert [stand.share_of_frames(later, channel) for channel in SENSORS] == ALL_FRAMES
    got.extend(later)
    assert sorted(rangefinder_lines(got)) == [
        "rangefinder 2: chip F0/0C is not VL53L5CX, not supported",
        "rangefinder 3: not found, searching",
    ]
    assert error_names_seen(got) == {"tof_sensor"}
    assert stand.sensor(2)["uploads"] == uploads
    assert stand.counters() == before


def test_failed_start_is_repeated(stand):
    status, _ = stand.set_tof(0)
    assert status == m.AckStatus.OK
    stand.run(300)
    # Датчику 0 программа первый раз доходит с ошибкой, и каждое пятидесятое обращение он оставляет без ответа.
    # Датчик 1 после загрузки поднимает бит 80 с нулевым кодом: для драйвера ST это исправный запуск.
    stand.sensor(0, corrupt_uploads=1, nack_every=50)
    stand.sensor(1, boot_status=0x80)
    (uploads, starts), (other_uploads, other_starts) = stand.counters()
    status, got = stand.set_tof(PAIR)
    assert status == m.AckStatus.OK
    got.extend(stand.run_until_frames(SENSORS))
    lines = rangefinder_lines(got)
    assert lines[0] == "rangefinder 0: start failed at boot, retry in 2 s"
    assert [line.split(", ")[0] for line in lines[1:]] == ["rangefinder 1: 8x8 at 5 Hz", "rangefinder 0: 8x8 at 5 Hz"]
    assert stand.counters() == [(uploads + 2, starts + 1), (other_uploads + 1, other_starts + 1)]

    stand.run(1200)
    got = stand.run(3000)
    assert stand.share_of_frames(got, 0) == ALL_FRAMES[0], "редкий отказ на шине стоит датчику кадров"
    assert error_names_seen(got) == set()


def test_hung_sensor_does_not_silence_the_others(stand):
    """Зависший датчик держит SDA, пока открыт его канал, и закрывает собой всю шину."""
    stand.sensor(0, hang=True)
    got = stand.run(10000)
    assert stand.share_of_frames(got, 1) > 0.8, "сосед зависшего датчика потерял больше пятой части кадров"
    assert "rangefinder 0: lost, searching" in rangefinder_lines(got)
    assert error_names_seen(got) == {"tof_sensor"}, "мультиплексор исправен, а плата жалуется на него"
    assert max(status.loop_max_ms for status in parsed(got, m.Status)) < 10.0

    stand.sensor(0, hang=False)
    stand.run_until_frames(SENSORS, limit_ms=10000)


def test_missing_multiplexer(stand):
    before = stand.counters()
    stand.board.call(cmd="mux", bus=1, present=False)
    got = stand.run(3500)
    assert "tof_mux" in error_names_seen(got)
    status, _ = stand.set_tof(PAIR)
    assert status == m.AckStatus.UNAVAILABLE

    stand.board.call(cmd="mux", bus=1, present=True)
    got = stand.run_until_frames(SENSORS, limit_ms=3000)
    assert rangefinder_lines(got) == []
    assert stand.counters() == before, "датчики не выключались, а плата запустила их заново"
    stand.run(1200)
    assert error_names_seen(stand.run(1500)) == set()


def test_simulation_leaves_the_sensors(stand):
    before = stand.counters()
    stand.usb.send(m.cmd_set_sim(True, 1))
    stand.run(300)
    got = stand.run(1500)
    assert parsed(got, m.Tof) and all(tof.simulated for tof in parsed(got, m.Tof))

    stand.usb.send(m.cmd_set_sim(False, 0))
    stand.run(500)
    got = stand.run(2000)
    assert parsed(got, m.Tof) == []
    for channel in SENSORS:
        assert_same_writes(stand.sensor(channel, log=True)["log"], STOP_CALLS)

    status, _ = stand.set_tof(PAIR)
    assert status == m.AckStatus.OK
    got = stand.run_until_frames(SENSORS)
    assert not any(tof.simulated for tof in parsed(got, m.Tof))
    assert stand.counters() == [(uploads + 1, starts + 1) for uploads, starts in before]


def test_text_status_shows_the_nearest_target(stand):
    distance = [1000.0] * 64
    distance[17] = 532.0
    stand.sensor(0, distance=distance, status=[5] * 64, targets=[1] * 64)
    stand.sensor(1, targets=[0] * 64)
    status, _ = stand.set_tof(0b111)   # на канале 2 датчика нет
    assert status == m.AckStatus.OK
    uart = stand.emulator.uart()
    stand.emulator.run(600, [stand.usb, uart], heartbeat=False)
    uart.send_text("text")
    lines = texts(stand.emulator.run(2500, [stand.usb, uart], heartbeat=False)[uart])
    uart.send_text("bin")
    stand.emulator.run(300, [uart], heartbeat=False)
    status_lines = [line for line in lines if line.startswith("t=")]
    assert len(status_lines) >= 2, lines
    assert all(line.endswith(" tof0=532 tof1=far tof2=--") for line in status_lines), status_lines
