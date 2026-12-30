"""Датчики воды и газа и прошивка в эмуляторе RP2040.

Воду изображает ``WaterProbe`` в ``tools/emulator/run.mjs``: сухой вывод поднимает только его собственная подтяжка, и
не сразу, а мокрый стоит на нуле. Газ - ``Sgp40`` в ``i2c_bus.mjs``, на порту J3 рядом с датчиком температуры.
"""

import pytest

from rsh import messages as m

from conftest import parsed, texts
from test_firmware_emulated import error_names_seen, last

pytestmark = pytest.mark.emulator

BATTERY_PORT = 2  # J3: здесь датчик температуры батареи и датчик газа


def in_hub(emulator):
    """Хост на связи с модулем, который стоит в плате хаба."""
    emulator.board.call(cmd="hub", present=True)
    usb = emulator.usb()
    usb.send(m.cmd_get_info())
    got = emulator.run(2500, [usb])[usb]
    assert last(got, m.Info).capabilities & m.CAP_HAZARD
    return usb


def gas(emulator, **options):
    return emulator.board.call(cmd="gas", channel=BATTERY_PORT, **options)


def test_dry_and_without_gas_sensor(emulator):
    usb = in_hub(emulator)
    got = emulator.run(3000, [usb])[usb]
    assert all(report == m.Hazard((False, False), None, 0) for report in parsed(got, m.Hazard))
    assert len(parsed(got, m.Hazard)) in (2, 3, 4)
    assert not any(status.water for status in parsed(got, m.Status))
    assert "gas_sensor" not in error_names_seen(got), "датчика не было и нет - это не ошибка"


def test_water_is_reported_at_once_and_dries_slowly(emulator):
    usb = in_hub(emulator)
    emulator.board.call(cmd="water", sensor=1, wet=True)
    got = emulator.run(900, [usb])[usb]
    assert last(got, m.Hazard).water == (False, True), "о воде хост узнаёт сразу, а не раз в секунду"
    assert last(got, m.Status).water
    assert [log.text for log in parsed(got, m.Log)] == ["water sensor 1: WET"]

    emulator.board.call(cmd="water", sensor=1, wet=False)
    got = emulator.run(3500, [usb])[usb]
    assert last(got, m.Hazard).water == (False, True), "плеснуло и отхлынуло - ещё не сухо"
    got = emulator.run(3000, [usb])[usb]
    assert last(got, m.Hazard).water == (False, False) and not last(got, m.Status).water
    assert [log.text for log in parsed(got, m.Log)] == ["water sensor 1: dry"]


def test_a_splash_is_not_water(emulator):
    usb = in_hub(emulator)
    emulator.board.call(cmd="water", sensor=0, wet=True)
    got = emulator.run(250, [usb])[usb]
    emulator.board.call(cmd="water", sensor=0, wet=False)
    got += emulator.run(2500, [usb])[usb]
    assert not any(status.water for status in parsed(got, m.Status))


def test_water_electrodes_are_powered_one_percent_of_the_time(emulator):
    """Под постоянным напряжением мокрые дорожки растворяются."""
    usb = in_hub(emulator)
    emulator.board.call(cmd="water", sensor=0, wet=True)
    before = emulator.board.state()
    emulator.run(3000, [usb])
    after = emulator.board.state()
    for index in (0, 1):
        powered_ms = after["water_pull_up_ms"][index] - before["water_pull_up_ms"][index]
        share = powered_ms / (after["time_ms"] - before["time_ms"])
        assert 0.003 < share < 0.03


def test_gas_is_measured_once_a_second_with_the_air_next_to_it(emulator):
    emulator.board.call(cmd="aht", channel=BATTERY_PORT, temp=31.0, humidity=62.0)
    gas(emulator, raw=29850)
    usb = in_hub(emulator)
    before = gas(emulator, raw=29850)
    got = emulator.run(4000, [usb])[usb]
    state = gas(emulator, raw=29850)
    assert state["measurements"] - before["measurements"] in (3, 4, 5)
    assert state["temp"] == pytest.approx(31.0, abs=0.1) and state["humidity"] == pytest.approx(62.0, abs=0.6)
    assert state["violations"] == []
    report = last(got, m.Hazard)
    assert report.gas_raw == 29850 and report.gas_heated_s >= 3
    assert last(got, m.Temps).temps_c[BATTERY_PORT] == pytest.approx(31.0, abs=0.02), "соседу по шине не мешает"
    assert last(got, m.Status).errors == 0

    gas(emulator, raw=21000)
    assert last(emulator.run(2200, [usb])[usb], m.Hazard).gas_raw == 21000


def test_gas_without_a_thermometer_uses_room_air(emulator):
    gas(emulator)
    usb = in_hub(emulator)
    emulator.run(1500, [usb])
    state = gas(emulator)
    assert state["temp"] == pytest.approx(25.0, abs=0.1) and state["humidity"] == pytest.approx(50.0, abs=0.1)


def test_lost_gas_sensor_is_an_error_and_comes_back(emulator):
    gas(emulator)
    usb = in_hub(emulator)
    assert last(emulator.run(1500, [usb])[usb], m.Hazard).gas_raw == 30000

    gas(emulator, present=False)
    got = emulator.run(5500, [usb])[usb]
    assert last(got, m.Hazard) == m.Hazard((False, False), None, 0)
    assert "gas_sensor" in m.error_names(last(got, m.Status).errors)
    assert any(log.level == 2 and log.text == "gas sensor: lost" for log in parsed(got, m.Log))

    gas(emulator, present=True)
    got = emulator.run(3500, [usb])[usb]
    report = last(got, m.Hazard)
    assert report.gas_raw == 30000 and report.gas_heated_s < 4, "нагреватель остывал: отсчёт времени заново"
    assert "gas_sensor" not in m.error_names(last(got, m.Status).errors)


def test_gas_answer_with_a_broken_checksum_is_not_believed(emulator):
    gas(emulator)
    usb = in_hub(emulator)
    emulator.run(1500, [usb])
    gas(emulator, raw=12345, corrupt=True)
    got = emulator.run(5500, [usb])[usb]
    assert all(report.gas_raw in (30000, None) for report in parsed(got, m.Hazard))
    assert last(got, m.Hazard).gas_raw is None


def test_gas_is_unknown_while_the_multiplexer_is_silent(emulator):
    gas(emulator)
    usb = in_hub(emulator)
    emulator.run(1500, [usb])
    emulator.board.call(cmd="mux", bus=0, present=False)
    got = emulator.run(5000, [usb])[usb]
    assert last(got, m.Hazard).gas_raw is None
    assert "temp_mux" in m.error_names(last(got, m.Status).errors)


def test_simulation_is_dry_and_clean(emulator):
    usb = in_hub(emulator)
    usb.send(m.cmd_set_sim(True, 1))
    emulator.run(500, [usb])
    emulator.board.call(cmd="water", sensor=0, wet=True)
    got = emulator.run(2500, [usb])[usb]
    assert not any(status.water for status in parsed(got, m.Status))
    assert last(got, m.Hazard).gas_raw == pytest.approx(30000, abs=20)

    usb.send(m.cmd_set_sim(False))
    got = emulator.run(2500, [usb])[usb]
    assert last(got, m.Hazard).water == (True, False), "имитацию выключили - видна настоящая вода"


def test_terminal_shows_water_and_gas(emulator):
    def last_status_line(virtual_ms):
        lines = texts(emulator.run(virtual_ms, [usb], heartbeat=False)[usb])
        return [line for line in lines if line.startswith("t=")][-1]

    gas(emulator, raw=28000)
    emulator.board.call(cmd="hub", present=True)
    usb = emulator.usb()
    usb.send_text("text")
    line = last_status_line(5000)
    assert "gas=28000" in line and "WATER" not in line
    emulator.board.call(cmd="water", sensor=0, wet=True)
    assert "WATER0" in last_status_line(2500)
