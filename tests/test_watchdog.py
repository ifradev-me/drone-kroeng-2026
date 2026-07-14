import threading
import time

from aeronusa.control.watchdog import HeartbeatWatchdog


class FakeVehicle:
    def __init__(self):
        self.land_called = False
        self._stale = False
        
    def is_link_stale(self, timeout_s):
        return self._stale
        
    def land(self):
        self.land_called = True


def test_watchdog_triggers_land_on_stale():
    v = FakeVehicle()
    w = HeartbeatWatchdog(v, timeout_s=0.1, check_interval_s=0.01)
    
    w.start()
    assert w._running
    assert not v.land_called
    
    # Simulate link stale
    v._stale = True
    time.sleep(0.05) # give thread time to react
    
    assert v.land_called
    w.stop()
    assert not w._running

def test_watchdog_thread_cleanup_no_leak():
    v = FakeVehicle()
    w = HeartbeatWatchdog(v, timeout_s=0.1, check_interval_s=0.01)
    
    start_threads = threading.active_count()
    w.start()
    assert threading.active_count() == start_threads + 1
    
    w.stop()
    # Wait for thread to actually die
    time.sleep(0.05)
    assert threading.active_count() == start_threads
