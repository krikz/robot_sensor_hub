"""Сборка под старую плату SENSOR_HUB v1.0 (``pio run -e yd_rp2040_v1``) в эмуляторе RP2040.

На той плате модуль YD-RP2040 припаян проводами вместо ESP32 (``docs/sensor_hub_v1.md``): ШИМ кулеров
идёт с вывода модуля напрямую, мультиплексора дальномеров и входов АЦП (12 В, док, батарея, ток) нет.
Эмулятор запускается с ``--direct-pwm``: кулер видит ту же долю высокого уровня, что и вывод.
Остальное - те же драйверы, что у платы v2.0; их проверяет ``test_firmware_emulated.py``.
"""

import pytest

from rsh import messages as m

from conftest import FIRMWARE_V1, parsed, texts

pytestmark = pytest.mark.emulator

# Каналы АЦП: GP26 док, GP27 батарея, GP28 датчик тока, GP29 клемма 12 В.
ADC_DOCK, ADC_BATTERY, ADC_CURRENT, ADC_V12 = 0, 1, 2, 3


def last(items, kind):
    found = parsed(items, kind)
    assert found, f"нет ни одного сообщения {kind.__name__}"
    return found[-1]


def error_names_seen(items):
    names = set()
    for status in parsed(items, m.Status):
        names.update(m.error_names(status.errors))
    return names


def start_old_board(emulator_factory, *extra_arguments):
    """Модуль в старой плате: отвечает только мультиплексор датчиков температуры на I2C0."""
    emulator = emulator_factory("--direct-pwm", *extra_arguments, firmware=FIRMWARE_V1)
    emulator.board.call(cmd="mux", bus=0, present=True)
    return emulator


@pytest.fixture
def old_board(emulator_factory):
    return start_old_board(emulator_factory)


def test_old_board_introduces_itself(old_board):
    usb = old_board.usb()
    usb.send(m.cmd_get_info())
    got = old_board.run(2500, [usb])[usb]
    info = last(got, m.Info)
    assert (info.protocol, info.board, info.version) == (m.PROTOCOL_VERSION, m.BOARD_SENSOR_HUB_V1, (3, 5, 0))
    assert info.board_name == "SENSOR_HUB v1.0"
    present = m.CAP_TEMPS | m.CAP_FANS | m.CAP_LOAD
    assert info.capabilities & present == present
    missing = m.CAP_POWER | m.CAP_TOF | m.CAP_POWER_BOARD | m.CAP_HAZARD
    assert not info.capabilities & missing, "на старой плате нет входов АЦП, дальномеров, платы питания и воды"
    assert parsed(got, m.Hazard) == []

    uart = old_board.uart()
    old_board.run(300, [uart], heartbeat=False)
    uart.send_text("info")
    lines = texts(old_board.run(600, [uart], heartbeat=False)[uart])
    assert any("3.5.0" in line and "for SENSOR_HUB v1.0, in hub" in line for line in lines), lines


def test_old_board_fan_pwm_is_direct(old_board):
    usb = old_board.usb()
    usb.send(m.cmd_set_fan(0, 64))
    usb.send(m.cmd_set_fan(1, 255))
    old_board.run(1200, [usb])
    fans = old_board.board.state()["fans"]
    assert all(fan["pwm"] for fan in fans)
    assert fans[0]["pwm_hz"] == pytest.approx(25000, rel=0.001)
    # Кулер 25 %: вывод в высоком уровне 25 % периода - транзистора, который переворачивал бы ШИМ, нет.
    assert fans[0]["gpio_high"] == pytest.approx(64 / 255, abs=0.001)
    assert fans[1]["gpio_high"] == 1


def test_old_board_automatic_fans_follow_temperature(old_board):
    board = old_board.board
    board.call(cmd="aht", channel=2, temp=40.0, humidity=30.0)
    usb = old_board.usb()
    usb.send(m.cmd_get_info())
    got = old_board.run(6000, [usb])[usb]
    assert last(got, m.Temps).temps_c[2] == pytest.approx(40.0, abs=0.011)
    # 30 °C - 25 %, 50 °C - 100 %: при 40 °C заполнение 159 из 255, и на выводе та же доля.
    assert [fan.duty for fan in last(got, m.Fans).fans] == [159, 159]
    for output in board.state()["fans"]:
        assert output["gpio_high"] == pytest.approx(159 / 255, abs=0.001)
        assert output["fan_duty"] == pytest.approx(159 / 255, abs=0.001)


def test_old_board_has_no_rangefinder_bus_and_no_errors(old_board):
    board = old_board.board
    board.call(cmd="aht", channel=0, temp=25.0, humidity=40.0)
    board.call(cmd="tach", fan=0, rpm=1500)
    usb = old_board.usb()
    usb.send(m.cmd_get_info())
    got = old_board.run(6500, [usb])[usb]
    assert last(got, m.Status).hub_present
    assert error_names_seen(got) == set(), "мультиплексора дальномеров на старой плате нет - это не авария"
    assert board.state()["i2c_transactions"][1] == 0, "вторую шину I2C на старой плате опрашивать незачем"
    assert last(got, m.Fans).fans[0].rpm == pytest.approx(1500, rel=0.02)

    tof = usb.send(m.cmd_set_tof(0xFF, 4, 5))
    acks = {ack.seq: ack.status for ack in parsed(old_board.run(500, [usb])[usb], m.Ack)}
    assert acks[tof] == m.AckStatus.UNAVAILABLE
    assert usb.parser.errors == 0


def test_old_board_ignores_floating_adc_inputs(old_board):
    """Входы GP26..GP29 на старой плате висят в воздухе: что бы на них ни было, дока и батареи нет."""
    board = old_board.board
    # Наводка на висящих входах; по делителям платы v2.0 это 12 В, батарея 38,5 В и 42 В на доке.
    board.call(cmd="adc", channel=ADC_V12, volts=2.0)
    board.call(cmd="adc", channel=ADC_BATTERY, volts=2.156)
    board.call(cmd="adc", channel=ADC_DOCK, volts=2.352)
    board.call(cmd="adc", channel=ADC_CURRENT, volts=1.8)
    usb = old_board.usb()
    usb.send(m.cmd_get_info())
    got = old_board.run(4500, [usb])[usb]
    powers = parsed(got, m.Power)
    assert powers and not any(power.valid or power.docked or power.charging or power.v12_ok for power in powers)
    statuses = parsed(got, m.Status)
    assert statuses[-1].hub_present
    assert not any(status.flags & (m.FLAG_DOCKED | m.FLAG_CHARGING | m.FLAG_V12_OK) for status in statuses)
    assert error_names_seen(got) == set()


def test_old_board_never_signals_the_power_board(old_board):
    """Проводов платы питания на старой плате нет: команда отклоняется, вывод GP16 не трогается."""
    usb = old_board.usb()
    usb.send(m.cmd_get_info())
    old_board.run(1500, [usb])
    asked = usb.send(m.cmd_power_off(1))
    got = old_board.run(2500, [usb])[usb]
    acks = {ack.seq: ack.status for ack in parsed(got, m.Ack)}
    assert acks[asked] == m.AckStatus.UNAVAILABLE
    assert all(status.estop is None and not status.power_off_pending for status in parsed(got, m.Status))
    power_board = old_board.board.state()["power_board"]
    assert not power_board["signal"] and power_board["finished_signals_ms"] == []


def test_old_board_does_not_need_the_adc_reference(emulator_factory):
    """Модуль с незапаянной перемычкой VREF: плате v1.0 АЦП не нужен, ошибки нет."""
    emulator = start_old_board(emulator_factory, "--no-adc-reference")
    usb = emulator.usb()
    usb.send(m.cmd_get_info())
    got = emulator.run(4500, [usb])[usb]
    assert "adc_reference" not in error_names_seen(got)
    status = last(got, m.Status)
    assert status.hub_present and status.chip_temp_c is None
    assert not last(got, m.Power).valid
