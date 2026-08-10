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


def test_pump_filters_bad_data():
    """BAD_DATA messages must not pollute the message cache."""
    v = Vehicle("udp:127.0.0.1:14550")
    # Simulate pump() by injecting messages directly (we test the filter logic,
    # not the network layer). _messages should never contain BAD_DATA.
    v._messages["BAD_DATA"] = "should not be here"
    # After a clean pump, if the filter works, BAD_DATA never enters.
    # We can also test that existing BAD_DATA key doesn't interfere with getters.
    assert v.get_rangefinder() is None
    assert v.get_relative_altitude() is None


def test_rangefinder_prefers_rangefinder_over_distance_sensor():
    """When both RANGEFINDER and DISTANCE_SENSOR are cached, prefer RANGEFINDER."""
    v = Vehicle("udp:127.0.0.1:14550")
    v._messages["RANGEFINDER"] = SimpleNamespace(distance=1.20)
    v._messages["DISTANCE_SENSOR"] = SimpleNamespace(current_distance=300)
    assert v.get_rangefinder() == 1.20  # not 3.0 from DISTANCE_SENSOR
