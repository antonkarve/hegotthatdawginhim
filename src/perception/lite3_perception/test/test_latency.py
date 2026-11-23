"""Tests for core/latency.py."""

from lite3_perception.core.latency import LatencyStats
import pytest


def test_latency_median_p95_and_reset():
    s = LatencyStats()
    assert s.summary() == (0, 0.0, 0.0)
    for i in range(100):
        s.add(10.0 + i * 0.001, 10.0)
    n, med, p95 = s.summary()
    assert n == 100
    assert med == pytest.approx(0.050)
    assert p95 == pytest.approx(0.095)
    assert s.text() == 'detection latency: none'
    s.add(5.2, 5.0)
    assert s.text() == 'detection latency median 200 ms, p95 200 ms (1)'
