"""Reporting gate (spec 10.10): closed until GO, then operator-set."""

from lite3_perception.core.reporting_gate import OFF, ON, ReportingGate, WAITING


def test_closed_until_go():
    g = ReportingGate()
    assert not g.open and g.status() == WAITING
    assert not g.allows(5.0)
    c = g.on_start(10.0)
    assert c.open and c.status == ON
    assert g.first_open == 10.0
    assert not g.allows(9.9)            # captured before GO
    assert g.allows(10.0) and g.allows(11.0)


def test_second_start_ignored():
    g = ReportingGate()
    g.on_start(10.0)
    assert g.on_start(20.0) is None
    assert g.allows(15.0)


def test_operator_off_and_on_during_the_run():
    g = ReportingGate()
    g.on_start(10.0)
    c = g.set_operator(False, 20.0)
    assert not c.open and g.status() == OFF
    assert not g.allows(21.0)
    assert not g.allows(15.0)           # arrives while off: dropped
    c = g.set_operator(True, 30.0)
    assert c.open and g.status() == ON
    assert not g.allows(25.0)           # captured during the carry
    assert g.allows(30.5)
    assert g.first_open == 10.0


def test_repeated_operator_press_is_no_change():
    g = ReportingGate()
    g.on_start(10.0)
    assert g.set_operator(True, 12.0) is None
    assert g.allows(11.0)               # still open since 10


def test_operator_on_before_go_opens():
    g = ReportingGate()
    c = g.set_operator(True, 5.0)
    assert c.open and g.allows(5.0)
    assert g.on_start(10.0) is None     # already open
    assert g.allows(6.0)


def test_operator_off_before_go_cleared_by_go():
    g = ReportingGate()
    assert g.set_operator(False, 5.0) is None   # closed already
    assert g.status() == OFF
    c = g.on_start(10.0)
    assert c.open and 'cleared' in c.reason


def test_operator_off_after_go_survives_a_second_start():
    g = ReportingGate()
    g.on_start(10.0)
    g.set_operator(False, 20.0)
    assert g.on_start(30.0) is None
    assert not g.open


def test_before_start_open_from_the_beginning():
    g = ReportingGate(before_start=True)
    assert g.open and g.allows(-1e9)
    assert g.first_open is None
    g.set_operator(False, 3.0)
    assert not g.open
    g.set_operator(True, 4.0)
    assert g.allows(4.0) and not g.allows(3.5)
