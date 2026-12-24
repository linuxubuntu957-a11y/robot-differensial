import pytest
from robot_control.pid import PID


def test_proporsional():
    assert PID(kp=2.0).update(10.0, 4.0, 0.1) == pytest.approx(12.0)


def test_integral_terakumulasi():
    pid = PID(kp=0.0, ki=1.0)
    pid.update(1.0, 0.0, 0.5)
    assert pid.update(1.0, 0.0, 0.5) == pytest.approx(1.0)


def test_dt_tidak_valid():
    with pytest.raises(ValueError):
        PID(kp=1.0).update(1.0, 0.0, 0.0)


def test_keluaran_dibatasi():
    pid = PID(kp=10.0, output_limit=5.0)
    assert pid.update(10.0, 0.0, 0.1) == 5.0
    assert pid.update(-10.0, 0.0, 0.1) == -5.0


def test_integral_tidak_windup():
    pid = PID(kp=1.0, ki=1.0, output_limit=5.0)
    for _ in range(100):
        pid.update(10.0, 0.0, 0.1)
    assert pid.integral == 0.0


def test_reset():
    pid = PID(kp=1.0, ki=1.0)
    pid.update(1.0, 0.0, 0.5)
    pid.reset()
    assert pid.integral == 0.0
    assert pid.prev_error is None


def test_integral_tidak_windup_negatif():
    pid = PID(kp=1.0, ki=1.0, output_limit=5.0)
    for _ in range(100):
        assert pid.update(-10.0, 0.0, 0.1) == -5.0
    assert pid.integral == 0.0
