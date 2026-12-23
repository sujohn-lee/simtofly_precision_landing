from simtofly_precision_landing.timestamp_manager import TimestampManager

def test_valid_timestamp():
    assert TimestampManager(.5, .03).validate(1_000_000_000, 1_200_000_000).valid

def test_stale_timestamp():
    r = TimestampManager(.5, .03).validate(1_000_000_000, 1_700_000_001)
    assert not r.valid and r.reason == "stale_stamp"

def test_future_timestamp():
    r = TimestampManager(.5, .03).validate(1_100_000_000, 1_000_000_000)
    assert not r.valid and r.reason == "future_stamp"
