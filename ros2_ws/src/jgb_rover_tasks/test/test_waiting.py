import types

import rclpy

from jgb_rover_tasks.pick_object import Picker


def test_a_clock_jump_is_not_a_timeout(monkeypatch):
    """After planning, simulation time jumps by seconds with the first message."""
    clock = iter([10.0, 18.0] + [18.0 + 0.02 * k for k in range(1, 2000)])
    fake = types.SimpleNamespace(now_s=lambda: next(clock), abort=False)
    monkeypatch.setattr(rclpy, 'ok', lambda: True)
    monkeypatch.setattr(rclpy, 'spin_once', lambda node, timeout_sec: None)
    calls = []
    assert Picker.spin_until(fake, lambda: calls.append(1) or len(calls) > 20, 5.0)
    assert not Picker.spin_until(fake, lambda: False, 5.0)             # still ends
