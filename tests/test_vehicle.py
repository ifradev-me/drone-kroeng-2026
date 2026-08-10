from types import SimpleNamespace
from aeronusa.control.vehicle import Vehicle


def test_get_rangefinder_from_rangefinder_msg():
    v = Vehicle("udp:127.0.0.1:14550")
    v._messages["RANGEFINDER"] = SimpleNamespace(distance=2.45)
    assert v.get_rangefinder() == 2.45


def test_get_rangefinder_from_distance_sensor_msg():
    v = Vehicle("udp:127.0.0.1:14550")
    v._messages["DISTANCE_SENSOR"] = SimpleNamespace(current_distance=180)
    assert v.get_rangefinder() == 1.80


def test_get_rangefinder_none():
    v = Vehicle("udp:127.0.0.1:14550")
    assert v.get_rangefinder() is None
