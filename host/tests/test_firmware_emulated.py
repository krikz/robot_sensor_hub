"""Собранная прошивка в эмуляторе RP2040: протокол, автоматика кулеров, датчики, имитация.

«Железо» вокруг модуля изображает ``tools/emulator/run.mjs``: мультиплексоры I2C с датчиками
AHT30, входы АЦП, тахометры, весы HX711, кнопка. Настоящую плату эти проверки не заменяют:
электрическая часть и драйверы на железе остаются непроверенными.
"""

import re
import time
from collections import Counter

import pytest

from rsh import messages as m
from rsh.codec import Frame, encode_frame

from conftest import parsed, texts

pytestmark = pytest.mark.emulator

# Каналы АЦП: GP26 док, GP27 батарея, GP28 датчик тока, GP29 клемма 12 В, датчик кристалла.
ADC_DOCK, ADC_BATTERY, ADC_CURRENT, ADC_V12, ADC_CHIP = 0, 1, 2, 3, 4
HIGH_VOLTAGE_GAIN = 56.0 / 1010.0   # 1 МОм в хабе и ещё 10 кОм на плате питания
V12_DIVIDER = 20.0 / 120.0
CURRENT_DIVIDER = 20.0 / 30.0


def set_power_inputs(board, v12=None, battery=None, dock=None, current_a=None):
    """Выставить напряжения на клеммах платы (пересчёт во входы АЦП - по схеме)."""
    if v12 is not None:
        board.call(cmd="adc", channel=ADC_V12, volts=v12 * V12_DIVIDER)
    if battery is not None:
        board.call(cmd="adc", channel=ADC_BATTERY, volts=battery * HIGH_VOLTAGE_GAIN)
    if dock is not None:
        board.call(cmd="adc", channel=ADC_DOCK, volts=dock * HIGH_VOLTAGE_GAIN)
    if current_a is not None:
        board.call(cmd="adc", channel=ADC_CURRENT, volts=(2.5 + current_a * 0.1) * CURRENT_DIVIDER)


def last(items, kind):
    found = parsed(items, kind)
    assert found, f"нет ни одного сообщения {kind.__name__}"
    return found[-1]


def error_names_seen(items):
    names = set()
    for status in parsed(items, m.Status):
        names.update(m.error_names(status.errors))
    return names


def test_bare_module_introduces_itself(emulator):
    usb = emulator.usb()
    quiet = emulator.run(1500, [usb], heartbeat=False)[usb]
    assert parsed(quiet) == [], "плата шлёт кадры, хотя хост ещё не заговорил"
    assert any("robot_sensor_hub" in line for line in texts(quiet)), "нет приветствия при открытии порта"

    seq = usb.send(m.cmd_get_info())
    got = emulator.run(2500, [usb])[usb]
    assert parsed(got, m.Ack)[0] == m.Ack(m.Cmd.GET_INFO, seq, m.AckStatus.OK)
    info = last(got, m.Info)
    assert (info.protocol, info.board, info.version) == (m.PROTOCOL_VERSION, m.BOARD_HUB_V2, (3, 5, 0))
    assert info.capabilities & m.CAP_SIMULATION and info.capabilities & m.CAP_TOF

    status = last(got, m.Status)
    assert not status.simulation and not status.hub_present
    assert status.errors == 0
    assert status.chip_temp_c == pytest.approx(31.0, abs=1.5)
    assert last(got, m.Temps).temps_c == (None,) * 8
    assert not last(got, m.Power).valid
    assert not last(got, m.Load).present
    assert all(fan.automatic for fan in last(got, m.Fans).fans)
    assert usb.parser.errors == 0


def test_fan_pwm_is_25_khz_and_inverted(emulator):
    usb = emulator.usb()
    usb.send(m.cmd_set_fan(0, 64))
    usb.send(m.cmd_set_fan(1, 255))
    emulator.run(1200, [usb])
    fans = emulator.board.state()["fans"]
    assert all(fan["pwm"] for fan in fans)
    assert fans[0]["pwm_hz"] == pytest.approx(25000, rel=0.001)
    # Кулер 25 %: на выводе модуля высокий уровень 75 % периода (каскад на транзисторе переворачивает).
    assert fans[0]["gpio_high"] == pytest.approx(1 - 64 / 255, abs=0.001)
    assert fans[1]["gpio_high"] == 0


def test_stream_rates_sequence_and_bandwidth(emulator):
    usb = emulator.usb()
    usb.send(m.cmd_get_info())
    emulator.run(1500, [usb])
    bytes_before = usb.bytes_received
    got = emulator.run(10000, [usb])[usb]
    frames = [item for item in got if isinstance(item, Frame)]
    counts = Counter(m.Msg(frame.type) for frame in frames)
    assert 9 <= counts[m.Msg.STATUS] <= 11
    assert 9 <= counts[m.Msg.TEMPS] <= 11
    for stream in (m.Msg.FANS, m.Msg.POWER, m.Msg.LOAD):
        assert 19 <= counts[stream] <= 21, (stream, counts[stream])
    assert counts[m.Msg.INFO] <= 2
    assert counts[m.Msg.TOF] == 0

    steps = [(second.seq - first.seq) & 0xFF for first, second in zip(frames, frames[1:])]
    assert set(steps) == {1}, "номера кадров идут не подряд"
    bytes_per_second = (usb.bytes_received - bytes_before) / 10
    assert bytes_per_second < 200, f"без дальномеров канал занят на {bytes_per_second:.0f} байт/с"
    assert max(status.loop_max_ms for status in parsed(frames, m.Status)) < 5.0
    assert usb.parser.errors == 0


def test_stream_stops_when_host_is_silent_and_resumes(emulator):
    usb = emulator.usb()
    usb.send(m.cmd_get_info())
    assert parsed(emulator.run(1500, [usb])[usb], m.Status)
    emulator.run(3600, [usb], heartbeat=False)
    assert emulator.run(3000, [usb], heartbeat=False)[usb] == [], "плата шлёт данные замолчавшему хосту"
    assert parsed(emulator.run(2500, [usb])[usb], m.Status), "поток не возобновился"


def test_both_links_stream_independently(emulator):
    usb, uart = emulator.usb(), emulator.uart()
    usb.send(m.cmd_get_info())
    emulator.run(2500, [usb])
    uart.send(m.cmd_get_info())
    got = emulator.run(3000, [usb, uart])
    for host in (usb, uart):
        frames = [item for item in got[host] if isinstance(item, Frame)]
        assert parsed(frames, m.Status) and parsed(frames, m.Fans)
        steps = [(second.seq - first.seq) & 0xFF for first, second in zip(frames, frames[1:])]
        assert set(steps) == {1}
        assert host.parser.errors == 0
    uart_frames = [item for item in got[uart] if isinstance(item, Frame)]
    assert uart_frames[0].seq == 0, "у линии UART свой счётчик кадров"


def test_stream_period_command(emulator):
    usb = emulator.usb()
    usb.send(m.cmd_set_period(m.Msg.TEMPS, 200))
    usb.send(m.cmd_set_period(m.Msg.LOAD, 0))
    emulator.run(1000, [usb])
    got = emulator.run(4000, [usb])[usb]
    assert len(parsed(got, m.Temps)) == pytest.approx(emulator.last_run_ms / 200, abs=2)
    assert parsed(got, m.Load) == []
    too_fast = usb.send(m.cmd_set_period(m.Msg.FANS, 5))
    no_such = usb.send(m.cmd_set_period(m.Msg.TOF, 100))
    acks = {ack.seq: ack.status for ack in parsed(emulator.run(500, [usb])[usb], m.Ack)}
    assert acks[too_fast] == m.AckStatus.BAD_VALUE and acks[no_such] == m.AckStatus.BAD_VALUE


def test_simulation_runs_the_whole_stack(emulator):
    usb = emulator.usb()
    usb.send(m.cmd_set_sim(True, 60))
    got = emulator.run(12500, [usb])[usb]   # при ускорении 60 это 750 с сценария: полный круг батареи

    assert any("simulation ON" in log.text for log in parsed(got, m.Log))
    statuses = parsed(got, m.Status)
    assert all(status.simulation for status in statuses)
    assert statuses[-1].sim_speed == 60 and statuses[-1].tof_mask == 0xFF
    assert error_names_seen(got) == set()

    temps = last(got, m.Temps).temps_c
    assert all(value is not None and 20.0 < value < 60.0 for value in temps)
    assert temps[7] > temps[0], "у точек разный нагрев"

    powers = parsed(got, m.Power)
    states = []
    for power in powers:
        state = (power.docked, power.charging)
        if not states or states[-1] != state:
            states.append(state)
    # Разряд -> встали в док и заряжаемся -> батарея полная, стоим в доке -> съехали.
    assert states[:4] == [(False, False), (True, True), (True, False), (False, False)], states
    assert min(power.battery_v for power in powers) < 37.0
    assert max(power.battery_v for power in powers) > 41.5
    assert all(power.valid and power.v12_ok and power.current_a is not None for power in powers)
    assert all(0 <= power.soc_pct <= 100 for power in powers)

    fans = parsed(got, m.Fans)
    assert all(fan.automatic for frame in fans for fan in frame.fans)
    assert max(frame.fans[0].rpm for frame in fans) > 1500
    # Настоящие кулеры по выдуманной температуре не ведутся: на выходах полные обороты.
    assert [fan["fan_duty"] for fan in emulator.board.state()["fans"]] == [1, 1]

    tofs = parsed(got, m.Tof)
    assert {tof.sensor for tof in tofs} == set(range(8))
    assert all(tof.simulated and (tof.cols, tof.rows) == (4, 4) for tof in tofs)
    assert all(40 <= distance <= 4000 for tof in tofs for distance in tof.distances_mm)
    assert last(got, m.Load).present
    assert usb.parser.errors == 0


def test_simulation_toggle_never_stalls_the_board(emulator):
    """Включение имитации не должно зависеть от того, на какую долю миллисекунды пришла команда.

    В первой сборке обработчик команды брал время сам, отметка оказывалась позже «сейчас» прохода
    цикла, и первый шаг имитации считал четыре миллиарда миллисекунд - плата висла до сторожевого
    таймера. Много переключений с разным сдвигом по времени ловят такой сбой наверняка.
    """
    usb = emulator.usb()
    usb.send(m.cmd_get_info())
    emulator.run(500, [usb])
    got = []
    for round_index in range(40):
        usb.send(m.cmd_set_sim(round_index % 2 == 0, 60))
        got.extend(emulator.run(23 + round_index % 7, [usb])[usb])
    got.extend(emulator.run(2500, [usb])[usb])

    acks = [ack for ack in parsed(got, m.Ack) if ack.command == m.Cmd.SET_SIM]
    assert len(acks) == 40 and all(ack.ok for ack in acks)
    statuses = parsed(got, m.Status)
    assert len(statuses) >= 3, "плата перестала отвечать"
    assert max(status.loop_max_ms for status in statuses) < 20.0, "основной цикл надолго останавливался"
    assert not statuses[-1].simulation
    state = emulator.board.state()
    assert state["watchdog_triggers"] == 0 and not state["halted"]
    assert usb.parser.errors == 0


def test_rangefinder_command(emulator):
    usb = emulator.usb()
    real = usb.send(m.cmd_set_tof(0xFF, 4, 5))
    acks = {ack.seq: ack.status for ack in parsed(emulator.run(500, [usb])[usb], m.Ack)}
    assert acks[real] == m.AckStatus.UNAVAILABLE, "мультиплексора дальномеров на голом модуле нет"

    usb.send(m.cmd_set_sim(True, 1))
    usb.send(m.cmd_set_tof(0b00000011, 8, 10))
    emulator.run(700, [usb])
    tofs = parsed(emulator.run(3000, [usb])[usb], m.Tof)
    assert {tof.sensor for tof in tofs} == {0, 1}
    assert all(len(tof.distances_mm) == 64 for tof in tofs)
    expected = 2 * 10 * emulator.last_run_ms / 1000   # два дальномера по 10 кадров в секунду
    assert len(tofs) == pytest.approx(expected, rel=0.17)

    usb.send(m.cmd_set_tof(0, 4, 5))
    emulator.run(500, [usb])
    assert parsed(emulator.run(1500, [usb])[usb], m.Tof) == []


def test_manual_fan_returns_to_automatic_when_host_goes_silent(emulator):
    usb = emulator.usb()
    usb.send(m.cmd_set_fan(0, 128))
    got = emulator.run(1500, [usb])[usb]
    manual, other = last(got, m.Fans).fans
    assert (manual.automatic, manual.duty) == (False, 128)
    assert other.automatic
    assert last(got, m.Status).flags & m.FLAG_FAN_MANUAL
    assert emulator.board.state()["fans"][0]["fan_duty"] == pytest.approx(128 / 255, abs=0.001)

    emulator.run(14000, [usb], heartbeat=False)
    got = emulator.run(2500, [usb])[usb]
    assert last(got, m.Fans).fans[0].automatic, "хост молчал дольше 10 с, а кулер остался в ручном режиме"
    assert not last(got, m.Status).flags & m.FLAG_FAN_MANUAL


def test_bad_frames_are_rejected_and_counted(emulator):
    usb = emulator.usb()
    usb.send(m.cmd_get_info())
    emulator.run(1200, [usb])
    usb.send_raw(encode_frame(m.Cmd.SET_FAN, 200, b"\x00\x01"))        # короче, чем нужно
    usb.send_raw(encode_frame(m.Cmd.SET_FAN, 201, b"\x05\x01\x10"))    # кулера 5 нет
    usb.send_raw(encode_frame(0xEE, 202, b""))                         # такой команды нет
    usb.send_raw(encode_frame(m.Cmd.REBOOT, 203, b"\x00\x00\x00"))     # перезапуск без ключа
    corrupted = bytearray(encode_frame(m.Cmd.GET_INFO, 204, b""))
    corrupted[2] ^= 0x01
    usb.send_raw(bytes(corrupted))
    usb.send_raw(b"\x05\x06\x07\x00")
    got = emulator.run(2500, [usb])[usb]
    acks = {ack.seq: m.AckStatus(ack.status) for ack in parsed(got, m.Ack)}
    assert acks == {
        200: m.AckStatus.BAD_LENGTH,
        201: m.AckStatus.BAD_VALUE,
        202: m.AckStatus.UNKNOWN_COMMAND,
        203: m.AckStatus.BAD_VALUE,
    }
    assert last(got, m.Status).rx_errors == 2
    assert "rx_errors" in error_names_seen(got)
    assert emulator.board.state()["watchdog_triggers"] == 0
    # Признак «были битые кадры» держится один Status и снимается.
    assert "rx_errors" not in error_names_seen(emulator.run(2500, [usb])[usb])


def test_text_commands_for_a_human(emulator):
    uart = emulator.uart()
    emulator.run(300, [uart], heartbeat=False)
    uart.send_text("help")
    uart.send_text("info")
    lines = texts(emulator.run(600, [uart], heartbeat=False)[uart])
    assert any(line.startswith("commands:") for line in lines)
    assert any("3.5.0" in line and "hub v2.0, bare module" in line for line in lines)

    uart.send_text("sim on 5")
    uart.send_text("text")
    got = emulator.run(3500, [uart], heartbeat=False)[uart]
    assert parsed(got) == [], "в текстовом режиме кадры не идут"
    lines = texts(got)
    assert any(line.startswith("simulation on") for line in lines), (lines, uart.parser.errors)
    assert any(line.startswith("text mode") for line in lines), (lines, uart.parser.errors)
    status_lines = [line for line in lines if line.startswith("t=")]
    assert len(status_lines) >= 2, (lines, uart.parser.errors, emulator.board.state())
    assert all(" SIM " in line and "bat=" in line and "fan=" in line for line in status_lines)

    uart.send_text("FAN ALL 40")
    uart.send_text("bogus")
    uart.send_text("bin")
    lines = texts(emulator.run(600, [uart], heartbeat=False)[uart])
    assert "ok" in lines and "binary mode" in lines
    assert any("unknown command 'bogus'" in line for line in lines)
    assert emulator.run(1500, [uart], heartbeat=False)[uart] == []

    # Заговорил двоичный хост - линия снова отдаёт кадры.
    uart.send(m.cmd_get_info())
    got = emulator.run(1500, [uart])[uart]
    fans = last(got, m.Fans).fans
    assert all(not fan.automatic and fan.duty == 102 for fan in fans)
    assert uart.parser.errors == 0


def test_hub_temperature_sensors(emulator):
    board = emulator.board
    board.call(cmd="hub", present=True)
    board.call(cmd="aht", channel=0, temp=25.3, humidity=41.0)
    board.call(cmd="aht", channel=5, temp=-7.25, humidity=80.5)
    usb = emulator.usb()
    usb.send(m.cmd_get_info())
    got = emulator.run(5500, [usb])[usb]

    assert last(got, m.Status).hub_present
    assert error_names_seen(got) == set()
    temps = last(got, m.Temps)
    assert temps.temps_c[0] == pytest.approx(25.3, abs=0.011)
    assert temps.humidity_pct[0] == pytest.approx(41.0, abs=0.26)
    assert temps.temps_c[5] == pytest.approx(-7.25, abs=0.011)
    assert temps.humidity_pct[5] == pytest.approx(80.5, abs=0.26)
    assert [index for index, value in enumerate(temps.temps_c) if value is not None] == [0, 5]

    # Датчик начал отдавать ответ с неверной контрольной суммой: три круга подряд - и он снят.
    board.call(cmd="aht", channel=0, corrupt=True)
    got = emulator.run(5000, [usb])[usb]
    assert last(got, m.Temps).temps_c[0] is None
    assert last(got, m.Temps).temps_c[5] == pytest.approx(-7.25, abs=0.011)
    assert "temp_sensor" in error_names_seen(got)

    board.call(cmd="aht", channel=0, temp=30.0, humidity=35.0)
    got = emulator.run(3000, [usb])[usb]
    assert last(got, m.Temps).temps_c[0] == pytest.approx(30.0, abs=0.011)
    assert usb.parser.errors == 0


def test_hung_temperature_sensor_does_not_silence_the_others(emulator):
    """Зависший датчик держит SDA, пока открыт его канал, и закрывает собой всю шину."""
    board = emulator.board
    board.call(cmd="hub", present=True)
    board.call(cmd="aht", channel=0, temp=25.0)
    board.call(cmd="aht", channel=5, temp=30.0)
    usb = emulator.usb()
    usb.send(m.cmd_get_info())
    got = emulator.run(4500, [usb])[usb]
    assert last(got, m.Temps).temps_c[0] == pytest.approx(25.0, abs=0.011)

    board.call(cmd="aht", channel=0, temp=25.0, hang=True)
    got = emulator.run(6000, [usb])[usb]
    temps = last(got, m.Temps).temps_c
    assert temps[0] is None and temps[5] == pytest.approx(30.0, abs=0.011)
    assert error_names_seen(got) == {"temp_sensor"}, "мультиплексор исправен, а плата жалуется на него"

    board.call(cmd="aht", channel=0, temp=26.0)
    got = emulator.run(3000, [usb])[usb]
    assert last(got, m.Temps).temps_c[0] == pytest.approx(26.0, abs=0.011)


def test_power_measurements_and_docking(emulator):
    board = emulator.board
    board.call(cmd="hub", present=True)
    set_power_inputs(board, v12=12.0, battery=38.5, dock=0.0, current_a=-1.5)
    usb = emulator.usb()
    usb.send(m.cmd_get_info())
    got = emulator.run(4500, [usb])[usb]
    power = last(got, m.Power)
    assert power.valid and power.v12_ok
    assert power.v12_v == pytest.approx(12.0, abs=0.05)
    assert power.battery_v == pytest.approx(38.5, abs=0.05)
    assert power.dock_v < 0.1
    assert power.current_a == pytest.approx(-1.5, abs=0.05)
    assert power.soc_pct == 60
    assert not power.docked and not power.charging
    assert last(got, m.Status).flags & m.FLAG_V12_OK

    # Встали в док: на контактах напряжение зарядки, ток пошёл в батарею.
    set_power_inputs(board, dock=42.0, battery=38.9, current_a=2.0)
    got = emulator.run(2000, [usb])[usb]
    power = last(got, m.Power)
    assert power.docked and power.charging
    assert power.dock_v == pytest.approx(42.0, abs=0.06)
    assert power.current_a == pytest.approx(2.0, abs=0.05)
    flags = last(got, m.Status).flags
    assert flags & m.FLAG_DOCKED and flags & m.FLAG_CHARGING

    # Батарея полная: ток упал, зарядка кончилась, но мы ещё в доке.
    set_power_inputs(board, battery=41.95, current_a=0.03)
    power = last(emulator.run(2000, [usb])[usb], m.Power)
    assert power.docked and not power.charging
    assert power.soc_pct >= 99

    # Съехали с дока.
    set_power_inputs(board, dock=0.0, battery=41.2, current_a=-2.0)
    power = last(emulator.run(2000, [usb])[usb], m.Power)
    assert not power.docked and not power.charging

    # Датчик тока отключён: вход притянут к земле, тока в сообщении нет.
    board.call(cmd="adc", channel=ADC_CURRENT, volts=0.0)
    power = last(emulator.run(1500, [usb])[usb], m.Power)
    assert power.current_a is None
    assert usb.parser.errors == 0


def test_module_without_adc_reference_reports_an_error_and_no_voltages(emulator_factory):
    """YD-RP2040 с незапаянной перемычкой VREF: АЦП читает 4095 на всех каналах (снято с модуля 13.12.2026).

    По формулам делителей это батарея 58,9 В и напряжение на контактах дока, то есть «стоим на зарядке»."""
    emulator = emulator_factory("--no-adc-reference")
    board = emulator.board
    board.call(cmd="hub", present=True)
    usb = emulator.usb()
    usb.send(m.cmd_get_info())
    got = emulator.run(4500, [usb])[usb]
    statuses = parsed(got, m.Status)
    assert statuses[-1].hub_present
    assert all(status.chip_temp_c is None for status in statuses)
    assert "adc_reference" in error_names_seen(got)
    powers = parsed(got, m.Power)
    assert powers and not any(power.valid or power.docked or power.charging or power.v12_ok for power in powers)
    assert not any(status.flags & (m.FLAG_DOCKED | m.FLAG_CHARGING | m.FLAG_V12_OK) for status in statuses)

    # Перемычку запаяли: опора появилась, на входах настоящие напряжения.
    board.call(cmd="chip", temp=33)
    set_power_inputs(board, v12=12.0, battery=38.5, dock=0.0, current_a=-1.5)
    emulator.run(3500, [usb])
    got = emulator.run(2500, [usb])[usb]
    assert "adc_reference" not in error_names_seen(got)
    power = last(got, m.Power)
    assert power.valid and power.battery_v == pytest.approx(38.5, abs=0.05) and not power.docked
    assert last(got, m.Status).chip_temp_c == pytest.approx(33.0, abs=1.5)
    assert usb.parser.errors == 0


def test_adc_fault_takes_two_readings_in_a_row(emulator):
    board = emulator.board
    board.call(cmd="hub", present=True)
    set_power_inputs(board, v12=12.0, battery=38.5, dock=0.0, current_a=-1.0)
    usb = emulator.usb()
    usb.send(m.cmd_get_info())
    got = emulator.run(4500, [usb])[usb]
    assert last(got, m.Power).valid and "adc_reference" not in error_names_seen(got)

    # Датчик кристалла читается раз в секунду: за 0,9 с - не больше одного невозможного показания.
    board.call(cmd="adc", channel=ADC_CHIP, volts=3.3)
    got = emulator.run(900, [usb])[usb]
    assert "adc_reference" not in error_names_seen(got), "один выброс датчика кристалла - ещё не отказ АЦП"
    assert all(power.valid for power in parsed(got, m.Power))

    got = emulator.run(3000, [usb])[usb]
    assert "adc_reference" in error_names_seen(got)
    assert not last(got, m.Power).valid and last(got, m.Status).chip_temp_c is None

    board.call(cmd="chip", temp=31)
    emulator.run(3500, [usb])
    got = emulator.run(2500, [usb])[usb]
    assert "adc_reference" not in error_names_seen(got)
    assert last(got, m.Power).battery_v == pytest.approx(38.5, abs=0.05)


def test_simulation_does_not_blame_the_adc(emulator_factory):
    emulator = emulator_factory("--no-adc-reference")
    usb = emulator.usb()
    usb.send(m.cmd_set_sim(True, 10))
    emulator.run(2500, [usb])   # ошибка, поднятая до включения имитации, уходит с первым Status
    got = emulator.run(3500, [usb])[usb]
    status = last(got, m.Status)
    assert status.simulation and status.chip_temp_c is None
    assert "adc_reference" not in error_names_seen(got)
    assert last(got, m.Power).valid, "в имитации напряжения выдуманные и от АЦП не зависят"


def test_adc_text_command_shows_raw_counts(emulator_factory):
    def adc_line(emulator):
        uart = emulator.uart()
        emulator.run(300, [uart], heartbeat=False)
        uart.send_text("adc")
        lines = texts(emulator.run(600, [uart], heartbeat=False)[uart])
        found = [line for line in lines if line.startswith("adc counts")]
        assert len(found) == 1, lines
        counts = {name: int(value) for name, value in re.findall(r"(\w+)=(\d+)", found[0])}
        return found[0], counts

    healthy = emulator_factory()
    healthy.board.call(cmd="adc", channel=ADC_BATTERY, volts=1.65)
    line, counts = adc_line(healthy)
    assert line.endswith("reference ok")
    assert counts["battery"] == pytest.approx(2048, abs=1) and counts["dock"] == 0
    assert counts["chip"] == pytest.approx(868, abs=2), "31 °C на датчике кристалла - около 868 отсчётов"

    floating = emulator_factory("--no-adc-reference")
    line, counts = adc_line(floating)
    assert counts == {"dock": 4095, "battery": 4095, "current": 4095, "v12": 4095, "chip": 4095}
    assert "reference MISSING" in line and "VREF" in line


def test_docking_is_reported_without_waiting_for_the_schedule(emulator):
    board = emulator.board
    board.call(cmd="hub", present=True)
    set_power_inputs(board, v12=12.0, battery=38.5, dock=0.0, current_a=-1.0)
    usb = emulator.usb()
    usb.send(m.cmd_set_period(m.Msg.POWER, 5000))
    emulator.run(6000, [usb])
    set_power_inputs(board, dock=42.0, current_a=1.5)
    powers = parsed(emulator.run(1500, [usb])[usb], m.Power)
    assert any(power.docked for power in powers), "о постановке в док хост узнал бы только через 5 с"


def test_fan_speed_measurement_and_stall(emulator):
    board = emulator.board
    board.call(cmd="hub", present=True)
    set_power_inputs(board, v12=12.0)
    board.call(cmd="tach", fan=0, rpm=1500)
    usb = emulator.usb()
    usb.send(m.cmd_set_fan(m.ALL_FANS, 128))
    got = emulator.run(6500, [usb])[usb]
    spinning, stuck = last(got, m.Fans).fans
    assert spinning.rpm == pytest.approx(1500, rel=0.02) and not spinning.stalled
    assert stuck.rpm == 0 and stuck.stalled
    names = error_names_seen(got)
    assert "fan1_stalled" in names and "fan0_stalled" not in names

    board.call(cmd="tach", fan=1, rpm=3000)
    got = emulator.run(4000, [usb])[usb]
    assert last(got, m.Fans).fans[1].rpm == pytest.approx(3000, rel=0.02)
    assert not last(got, m.Fans).fans[1].stalled
    assert m.error_names(last(got, m.Status).errors) == []

    board.call(cmd="tach", fan=0, rpm=0)
    got = emulator.run(6500, [usb])[usb]
    assert last(got, m.Fans).fans[0].rpm == 0 and last(got, m.Fans).fans[0].stalled


def test_fans_do_not_stall_without_12v(emulator):
    emulator.board.call(cmd="hub", present=True)
    usb = emulator.usb()
    usb.send(m.cmd_set_fan(m.ALL_FANS, 200))
    got = emulator.run(6000, [usb])[usb]
    assert not any(fan.stalled for fan in last(got, m.Fans).fans), "без 12 В кулерам крутиться не с чего"
    assert error_names_seen(got) == set()


def test_automatic_fan_curve_and_failsafe(emulator):
    board = emulator.board
    board.call(cmd="hub", present=True)
    board.call(cmd="aht", channel=2, temp=40.0, humidity=30.0)
    usb = emulator.usb()
    usb.send(m.cmd_get_info())
    got = emulator.run(6000, [usb])[usb]
    # 30 °C - 25 %, 50 °C - 100 %: при 40 °C заполнение 64 + 95 = 159.
    assert [fan.duty for fan in last(got, m.Fans).fans] == [159, 159]
    assert all(output["fan_duty"] == pytest.approx(159 / 255, abs=0.001) for output in board.state()["fans"])

    board.call(cmd="aht", channel=2, temp=56.0)
    assert [fan.duty for fan in last(emulator.run(3500, [usb])[usb], m.Fans).fans] == [255, 255]
    board.call(cmd="aht", channel=2, temp=21.0)
    assert [fan.duty for fan in last(emulator.run(3500, [usb])[usb], m.Fans).fans] == [64, 64]

    # Свой закон для кулера 1: следит только за каналом 7, а на нём датчика нет.
    usb.send(m.cmd_set_fan_curve(1, 25.0, 35.0, 80, 200, 0b10000000))
    got = emulator.run(3500, [usb])[usb]
    normal, orphan = last(got, m.Fans).fans
    assert (normal.duty, normal.failsafe) == (64, False)
    assert (orphan.duty, orphan.failsafe) == (153, True), "без датчиков кулер должен идти на 60 %"
    assert last(got, m.Status).flags & m.FLAG_FAN_FAILSAFE

    # Мультиплексор датчиков перестал отвечать: авария, оба кулера на 60 %.
    board.call(cmd="mux", bus=0, present=False)
    got = emulator.run(7000, [usb])[usb]
    assert "temp_mux" in error_names_seen(got)
    assert last(got, m.Temps).temps_c == (None,) * 8
    assert [(fan.duty, fan.failsafe) for fan in last(got, m.Fans).fans] == [(153, True), (153, True)]
    assert last(got, m.Status).hub_present, "пропавший мультиплексор - не «голый модуль»"


def test_load_cell(emulator):
    board = emulator.board
    board.call(cmd="hx", present=True, raw=100000)
    usb = emulator.usb()
    usb.send(m.cmd_get_info())
    got = emulator.run(3500, [usb])[usb]
    load = last(got, m.Load)
    assert load.present and not load.tared
    assert load.raw == pytest.approx(100000, abs=2)
    assert load.grams == pytest.approx(238.1, abs=0.2)   # 420 000 отсчётов на килограмм по умолчанию

    tare = usb.send(m.cmd_tare())
    got = emulator.run(1500, [usb])[usb]
    assert {ack.seq: ack.status for ack in parsed(got, m.Ack)}[tare] == m.AckStatus.OK
    assert last(got, m.Load).grams == pytest.approx(0.0, abs=0.1) and last(got, m.Load).tared

    # Отсчёты сглаживаются (четверть нового значения на шаг, 10 отсчётов в секунду): ждём, пока сойдётся.
    board.call(cmd="hx", present=True, raw=142000)
    assert last(emulator.run(4500, [usb])[usb], m.Load).grams == pytest.approx(100.0, abs=0.2)
    board.call(cmd="hx", present=True, raw=-8000)
    assert last(emulator.run(4500, [usb])[usb], m.Load).grams == pytest.approx(-257.1, abs=0.2)

    usb.send(m.cmd_set_scale(210000))
    assert last(emulator.run(1500, [usb])[usb], m.Load).grams == pytest.approx(-514.3, abs=0.3)

    board.call(cmd="hx", present=False)
    got = emulator.run(4000, [usb])[usb]
    assert not last(got, m.Load).present
    assert "load_cell" in error_names_seen(got)
    tare = usb.send(m.cmd_tare())
    acks = {ack.seq: ack.status for ack in parsed(emulator.run(500, [usb])[usb], m.Ack)}
    assert acks[tare] == m.AckStatus.UNAVAILABLE


def test_user_key_toggles_simulation_only_on_a_bare_module(emulator):
    board = emulator.board
    usb = emulator.usb()
    usb.send(m.cmd_get_info())
    emulator.run(1000, [usb])

    board.call(cmd="key", pressed=True)
    emulator.run(500, [usb])
    board.call(cmd="key", pressed=False)
    assert not last(emulator.run(1500, [usb])[usb], m.Status).simulation, "короткое нажатие ничего не меняет"

    board.call(cmd="key", pressed=True)
    emulator.run(2000, [usb])
    board.call(cmd="key", pressed=False)
    assert last(emulator.run(1500, [usb])[usb], m.Status).simulation

    board.call(cmd="key", pressed=True)
    emulator.run(2000, [usb])
    board.call(cmd="key", pressed=False)
    assert not last(emulator.run(1500, [usb])[usb], m.Status).simulation

    board.call(cmd="hub", present=True)
    emulator.run(2500, [usb])
    board.call(cmd="key", pressed=True)
    emulator.run(2000, [usb])
    board.call(cmd="key", pressed=False)
    status = last(emulator.run(1500, [usb])[usb], m.Status)
    assert status.hub_present and not status.simulation, "на плате хаба кнопка имитацию не включает"


def test_long_key_hold_toggles_simulation_once(emulator):
    usb = emulator.usb()
    usb.send(m.cmd_get_info())
    emulator.run(800, [usb])
    emulator.board.call(cmd="key", pressed=True)
    got = emulator.run(6000, [usb])[usb]
    switches = [log.text for log in parsed(got, m.Log) if "simulation" in log.text]
    assert switches == ["simulation ON: sensor data is synthetic"], switches


def test_key_line_low_since_power_up_is_not_a_press(emulator_factory):
    # Вывод кнопки прижат к земле с включения (другой модуль, перемычка): имитация сама не включается.
    emulator = emulator_factory("--key-held")
    usb = emulator.usb()
    usb.send(m.cmd_get_info())
    assert not last(emulator.run(4000, [usb])[usb], m.Status).simulation

    # Отпустили и нажали по-настоящему - кнопка работает.
    emulator.board.call(cmd="key", pressed=False)
    emulator.run(300, [usb])
    emulator.board.call(cmd="key", pressed=True)
    assert last(emulator.run(2500, [usb])[usb], m.Status).simulation


def test_reboot_command(emulator):
    usb = emulator.usb()
    usb.send(m.cmd_get_info())
    emulator.run(800, [usb])
    seq = usb.send(m.cmd_reboot(False))
    # Перезапуск идёт через сторожевой таймер; эмулятор на нём останавливает прошивку,
    # поэтому дальше ждём по настенным часам.
    got = []
    deadline = time.time() + 30
    while not emulator.board.state()["halted"]:
        assert time.time() < deadline, "перезапуск через сторожевой таймер не сработал"
        got.extend(usb.poll())
        time.sleep(0.05)
    got.extend(usb.poll())
    assert {ack.seq: ack.status for ack in parsed(got, m.Ack)}[seq] == m.AckStatus.OK, "ответ на команду не успел уйти"
    assert emulator.board.state()["watchdog_triggers"] == 1


def test_led_blinks_and_emulator_reports_no_errors(emulator):
    usb = emulator.usb()
    usb.send(m.cmd_get_info())
    seen = set()
    for _ in range(12):
        emulator.run(150, [usb])
        seen.add(emulator.board.state()["led"])
    assert seen == {True, False}, "синий светодиод не мигает при живом хосте"
    assert emulator.board.state()["emulator_errors"] == []
