"""Плата питания РОББОКСа и прошивка в эмуляторе RP2040: «снять питание» и аварийный грибок.

Плату питания изображает ``PowerBoard`` в ``tools/emulator/run.mjs``: сигнал «выключись» длиннее 5 мс снимает 12 В
через 0,8 с, а сам модуль живёт дальше от USB, как на столе. На роботе хаб гаснет вместе со всеми.
"""

import pytest

from rsh import messages as m

from conftest import parsed, texts
from test_firmware_emulated import error_names_seen, last, set_power_inputs

pytestmark = pytest.mark.emulator


def connect_power_board(emulator, estop=False, obeys=True):
    """Модуль в плате хаба, плата питания включена: батарея 38 В, её 12 В, грибок."""
    emulator.board.call(cmd="hub", present=True)
    set_power_inputs(emulator.board, v12=12.0, battery=38.0, dock=0.0, current_a=-0.5)
    emulator.board.call(cmd="power_board", estop=estop, obeys=obeys)


def powered(emulator, **options):
    """Хост на связи с хабом, к которому подключена плата питания."""
    connect_power_board(emulator, **options)
    usb = emulator.usb()
    usb.send(m.cmd_get_info())
    got = emulator.run(3500, [usb])[usb]
    assert last(got, m.Info).capabilities & m.CAP_POWER_BOARD
    assert last(got, m.Status).flags & m.FLAG_POWER_BOARD
    return usb


def signal(emulator):
    return emulator.board.state()["power_board"]


def ack_of(items, seq):
    return {ack.seq: ack.status for ack in parsed(items, m.Ack)}[seq]


def test_power_off_counts_down_and_cuts_the_power(emulator):
    usb = powered(emulator)
    asked_ms = emulator.board.now_ms()
    seq = usb.send(m.cmd_power_off(3))
    got = emulator.run(500, [usb])[usb]
    assert ack_of(got, seq) == m.AckStatus.OK
    assert last(got, m.Status).power_off_pending, "о назначенном сроке хост узнаёт сразу"
    assert not signal(emulator)["signal"]

    got = emulator.run(4800, [usb])[usb]
    state = signal(emulator)
    assert state["signal_started_ms"] - asked_ms == pytest.approx(3000, abs=250)
    assert not state["signal"] and len(state["finished_signals_ms"]) == 1
    # 5 мс плата питания слушает, через 0,8 с снимает питание, ещё 0,5 с хаб убеждается, что 12 В пропали.
    assert state["finished_signals_ms"][0] == pytest.approx(1330, abs=250)
    status = last(got, m.Status)
    assert not status.power_off_pending and status.estop is None
    assert "power_off" not in error_names_seen(got)
    assert any("done" in log.text for log in parsed(got, m.Log))


def test_power_off_does_not_need_the_host_that_asked(emulator):
    """Попросившая плата гаснет первой: хаб досчитывает сам."""
    usb = powered(emulator)
    usb.send(m.cmd_power_off(5))
    emulator.run(300, [usb])
    emulator.run(7500, [usb], heartbeat=False)
    state = signal(emulator)
    assert len(state["finished_signals_ms"]) == 1 and not state["signal"]


def test_power_off_can_be_cancelled_and_moved(emulator):
    usb = powered(emulator)
    usb.send(m.cmd_power_off(2))
    emulator.run(800, [usb])
    cancel = usb.send(m.cmd_cancel_power_off())
    got = emulator.run(3000, [usb])[usb]
    assert ack_of(got, cancel) == m.AckStatus.OK
    assert not last(got, m.Status).power_off_pending
    assert signal(emulator)["finished_signals_ms"] == [] and not signal(emulator)["signal"]

    # Повторная просьба отодвигает срок, а не складывается с прежней.
    usb.send(m.cmd_power_off(2))
    emulator.run(1000, [usb])
    moved_ms = emulator.board.now_ms()
    usb.send(m.cmd_power_off(4))
    emulator.run(4700, [usb])
    assert signal(emulator)["signal_started_ms"] - moved_ms == pytest.approx(4000, abs=250)


def test_deaf_power_board_is_reported_after_three_signals(emulator):
    usb = powered(emulator, obeys=False)
    usb.send(m.cmd_power_off(1))
    got = emulator.run(14500, [usb])[usb]
    state = signal(emulator)
    assert not state["signal"] and len(state["finished_signals_ms"]) == 3
    assert all(length == pytest.approx(3000, abs=50) for length in state["finished_signals_ms"])
    assert any(log.level == 3 and "FAILED" in log.text for log in parsed(got, m.Log))

    # Ошибка стоит в каждом Status, пока не попросят ещё раз или не отменят.
    got = emulator.run(2500, [usb])[usb]
    assert all(status.errors & m.ERR_POWER_OFF for status in parsed(got, m.Status))
    usb.send(m.cmd_cancel_power_off())
    emulator.run(1200, [usb])
    assert "power_off" not in error_names_seen(emulator.run(2500, [usb])[usb])


def test_power_off_is_refused_when_it_cannot_work(emulator):
    usb = emulator.usb()
    usb.send(m.cmd_get_info())
    emulator.run(1500, [usb])
    bare = usb.send(m.cmd_power_off(1))
    wrong_key = usb.send((m.Cmd.POWER_OFF, bytes([1, 0x07, 0xB0])))
    short = usb.send((m.Cmd.POWER_OFF, bytes([1])))
    nothing_to_cancel = usb.send(m.cmd_cancel_power_off())
    got = emulator.run(2500, [usb])[usb]
    assert ack_of(got, bare) == m.AckStatus.UNAVAILABLE
    assert ack_of(got, wrong_key) == m.AckStatus.BAD_VALUE
    assert ack_of(got, short) == m.AckStatus.BAD_LENGTH
    assert ack_of(got, nothing_to_cancel) == m.AckStatus.OK
    assert not any(status.power_off_pending for status in parsed(got, m.Status))
    assert signal(emulator)["finished_signals_ms"] == [] and not signal(emulator)["signal"]


def test_estop_is_reported_at_once(emulator):
    usb = powered(emulator)
    assert last(emulator.run(1200, [usb])[usb], m.Status).estop is False
    emulator.board.call(cmd="power_board", estop=True)
    got = emulator.run(300, [usb])[usb]
    assert last(got, m.Status).estop is True, "о грибке хост узнаёт сразу, а не раз в секунду"
    emulator.board.call(cmd="power_board", estop=False)
    assert last(emulator.run(300, [usb])[usb], m.Status).estop is False


def test_estop_ignores_a_glitch_shorter_than_20_ms(emulator):
    usb = powered(emulator)
    emulator.board.call(cmd="power_board", glitch_ms=10)
    got = emulator.run(2500, [usb])[usb]
    assert all(status.estop is False for status in parsed(got, m.Status))
    emulator.board.call(cmd="power_board", glitch_ms=60)
    got = emulator.run(2500, [usb])[usb]
    assert any(status.estop for status in parsed(got, m.Status))
    assert last(got, m.Status).estop is False


def test_estop_is_unknown_without_the_power_board(emulator):
    """Без 12 В от платы питания ноль на выводе ничего не значит: «нажат» было бы выдумкой."""
    emulator.board.call(cmd="hub", present=True)
    set_power_inputs(emulator.board, v12=0.0, battery=38.0)
    usb = emulator.usb()
    usb.send(m.cmd_get_info())
    got = emulator.run(3500, [usb])[usb]
    assert all(status.estop is None for status in parsed(got, m.Status))
    seq = usb.send(m.cmd_power_off(1))
    assert ack_of(emulator.run(500, [usb])[usb], seq) == m.AckStatus.UNAVAILABLE


def test_simulated_power_off_does_not_touch_the_pin(emulator):
    connect_power_board(emulator)
    usb = emulator.usb()
    usb.send(m.cmd_set_sim(True, 1))
    emulator.run(1500, [usb])
    seq = usb.send(m.cmd_power_off(2))
    got = emulator.run(3500, [usb])[usb]
    assert ack_of(got, seq) == m.AckStatus.OK
    assert any(status.power_off_pending for status in parsed(got, m.Status))
    assert not last(got, m.Status).power_off_pending
    assert "power_off" not in error_names_seen(got)
    assert signal(emulator)["finished_signals_ms"] == [] and not signal(emulator)["signal"]


def test_power_off_from_a_terminal(emulator):
    connect_power_board(emulator)
    usb = emulator.usb()
    usb.send_text("text")
    emulator.run(2500, [usb], heartbeat=False)
    for line in ("poweroff 0", "poweroff 300", "poweroff soon"):
        usb.send_text(line)
        assert any("usage" in reply for reply in texts(emulator.run(300, [usb], heartbeat=False)[usb])), line
    usb.send_text("poweroff 20")
    lines = texts(emulator.run(1500, [usb], heartbeat=False)[usb])
    assert "ok" in lines
    assert any("estop=ok" in line and "poweroff=" in line for line in lines), lines
    usb.send_text("poweroff cancel")
    lines = texts(emulator.run(1500, [usb], heartbeat=False)[usb])
    assert "ok" in lines and "poweroff=" not in lines[-1]
    assert signal(emulator)["finished_signals_ms"] == [] and not signal(emulator)["signal"]
