from aeronusa.sensors.lidar import corridor_error, sector_distance


def _scan(left_mm, right_mm):
    """Synthetic scan: left wall near 270 deg, right wall near 90 deg."""
    scan = []
    for a in range(255, 286):
        scan.append((float(a), float(left_mm)))
    for a in range(75, 106):
        scan.append((float(a), float(right_mm)))
    return scan


def test_sector_median_in_meters():
    d = sector_distance([(90.0, 1000.0), (91.0, 1200.0), (89.0, 800.0)], 90, 20)
    assert abs(d - 1.0) < 1e-9


def test_sector_ignores_zero_returns():
    assert abs(sector_distance([(90.0, 0.0), (90.0, 1000.0)], 90, 20) - 1.0) < 1e-9


def test_sector_none_when_empty():
    assert sector_distance([(0.0, 1000.0)], 90, 20) is None


def test_sector_angle_wraparound():
    d = sector_distance([(359.0, 1000.0), (1.0, 1000.0)], 0, 20)
    assert abs(d - 1.0) < 1e-9


def test_corridor_centered_zero_error():
    found, err, left, right = corridor_error(_scan(750, 750), 270, 90, 20, 2.0)
    assert found and abs(err) < 1e-9 and left == right


def test_corridor_off_left_moves_right():
    found, err, _, _ = corridor_error(_scan(500, 1000), 270, 90, 20, 2.0)
    assert found and err > 0          # closer to left wall -> +vy (right)


def test_corridor_no_walls_not_found():
    found, _, _, _ = corridor_error(_scan(3000, 3000), 270, 90, 20, 2.0)
    assert not found                  # beyond max_wall -> camera should lead


def test_rplidar_timeout():
    import time
    from aeronusa.sensors.lidar import RPLidar
    
    class FakeMeas:
        angle = 0
        distance = 0
        start_flag = False
        
    def missing_flags_gen():
        while True:
            yield FakeMeas()
            time.sleep(0.01) # Simulate slow measurements without start_flag
    
    lidar = RPLidar("dummy", scan_timeout_s=0.1)
    lidar._iter = missing_flags_gen()
    
    start_time = time.time()
    scan = lidar._read_one_scan()
    elapsed = time.time() - start_time
    
    # Should return early due to timeout
    assert elapsed < 0.2
    assert len(scan) > 1 # Got some measurements before timeout, but not start_flag

def test_rplidar_thread_no_leak():
    import threading
    from aeronusa.sensors.lidar import RPLidar
    
    lidar = RPLidar("dummy")
    # Don't start real hardware, just spoof enough to test thread
    lidar._iter = [] 
    lidar._running = True
    
    start_threads = threading.active_count()
    lidar._thread = threading.Thread(target=lidar._scan_loop, daemon=True)
    lidar._thread.start()
    
    assert threading.active_count() == start_threads + 1
    
    lidar.stop()
    assert threading.active_count() == start_threads
