from rover_navigation.drive_trace_node import resource_sample
from pathlib import Path


def test_resource_sample_uses_available_ram_and_reports_pressure_without_controls(tmp_path):
    (tmp_path / 'meminfo').write_text(
        'MemTotal: 8000000 kB\nMemFree: 1000 kB\n'
        'MemAvailable: 1500000 kB\nSwapFree: 2000000 kB\n')
    (tmp_path / 'loadavg').write_text('3.20 2.00 1.00 1/2 10\n')
    (tmp_path / 'pressure').mkdir()
    (tmp_path / 'pressure/memory').write_text(
        'some avg10=1.50 avg60=0.00 avg300=0.00 total=100\n')
    result = resource_sample(tmp_path)
    assert result['MemAvailable_kib'] == 1500000
    assert result['memory_some_avg10_pct'] == 1.5
    assert result['load_1m'] == 3.2


def test_unreadable_jetson_thermal_zone_does_not_kill_recorder(monkeypatch):
    original = Path.read_text

    def read(path, *args, **kwargs):
        if str(path).startswith('/sys/class/thermal/'):
            # Python FileIO on a temporarily unavailable sysfs attribute can
            # return None internally instead of raising OSError.
            raise TypeError("can't concat NoneType to bytes")
        return original(path, *args, **kwargs)

    monkeypatch.setattr(Path, 'read_text', read)
    assert 'MemAvailable_kib' in resource_sample()
