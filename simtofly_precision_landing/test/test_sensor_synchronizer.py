from types import SimpleNamespace

from simtofly_precision_landing.sensor_synchronizer import SensorSynchronizer


def image(stamp_ns):
    return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(
        sec=stamp_ns // 1_000_000_000,
        nanosec=stamp_ns % 1_000_000_000)))


def test_sequence_is_exposed_for_observation_cache():
    sync = SensorSynchronizer(image_queue_size=2)
    sync.add_image(image(1_000_000_000), 10)
    assert sync.last_added_sequence == 1
    sync.add_image(image(1_100_000_000), 20)
    assert sync.last_added_sequence == 2


def test_overflow_returns_dropped_sequence_and_keeps_latest_sequence():
    sync = SensorSynchronizer(image_queue_size=1)
    sync.add_image(image(1_000_000_000), 10)
    dropped = sync.add_image(image(1_100_000_000), 20)
    assert dropped.sequence == 1
    assert sync.last_added_sequence == 2
    assert sync.oldest_image().sequence == 2
