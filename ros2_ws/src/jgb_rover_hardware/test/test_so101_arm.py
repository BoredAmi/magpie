"""So101Arm (C++, via so101_probe) against six simulated servos (fake_so101.py). Run by colcon test."""
import math
import os
import subprocess
import sys

import pytest

sys.path.insert(0, os.path.dirname(__file__))
from fake_so101 import FakeSo101  # noqa: E402

PROBE = os.environ.get('SO101_PROBE', '')
pytestmark = pytest.mark.skipif(not os.path.exists(PROBE), reason='SO101_PROBE not built')

# made-up calibration; the middle of a range is not 2048 on purpose
CAL = {'pan': dict(id=1, homing_offset=1990, range_min=700, range_max=3440),
       'lift': dict(id=2, homing_offset=700, range_min=840, range_max=3250),
       'elbow': dict(id=3, homing_offset=-970, range_min=930, range_max=3150),
       'flex': dict(id=4, homing_offset=-1700, range_min=740, range_max=3160),
       'roll': dict(id=5, homing_offset=-1330, range_min=0, range_max=4095),
       'gripper': dict(id=6, homing_offset=1770, range_min=2010, range_max=3560)}
TICK = 2 * math.pi / 4096
GOAL, TORQUE, EPROM_END = 42, 40, 40


def joints(cal=CAL, rest=0.0):
    out = []
    for name, c in cal.items():
        lim = (-0.17, 1.75, 1, 500) if name == 'gripper' else (-1.6, 1.6, 0, 1000)
        out.append(f'{name}:{c["id"]}:{c["range_min"]}:{c["range_max"]}:{c["homing_offset"]}'
                   f':{lim[0]}:{lim[1]}:{lim[2]}:{lim[3]}:{rest}')
    return out


def run(arm, *commands, cal=CAL, rest=0.0):
    p = subprocess.run([PROBE, arm.port, *joints(cal, rest), '--', *map(str, commands)],
                       capture_output=True, text=True, timeout=20)
    states = [[tuple(map(float, j.split(','))) for j in line.split()[1:]]
              for line in p.stdout.splitlines() if line.startswith('state')]
    return p.returncode, states, p.stdout


@pytest.fixture
def make():
    arms = []

    def _make(positions=None):
        arms.append(FakeSo101(CAL, positions))
        return arms[-1]
    yield _make
    for a in arms:
        a.stop()


def test_zero_is_the_middle_of_the_calibrated_range(make):
    arm = make([2070, 2045 + 512, 2040, 1950, 2048, 2010])
    code, (s,), out = run(arm, 'read')
    assert code == 0, out
    assert abs(s[0][0]) < 2 * TICK
    assert math.isclose(s[1][0], math.pi / 4, abs_tol=2 * TICK)
    assert math.isclose(s[5][0], -0.17, abs_tol=1e-6)              # gripper closed = its lower limit
    assert s[0][3] == 12.1 and s[0][4] == 30


def test_reading_writes_nothing(make):
    arm = make()
    run(arm, 'wait', 0.2, 'read')
    assert arm.log == []


def test_torque_on_does_not_move_the_arm(make):
    start = [2300, 1200, 2900, 1900, 1000, 2500]
    arm = make(start)
    code, states, out = run(arm, 'hold', 'wait', 0.3, 'read')
    assert code == 0, out
    assert all(abs(s.pos - p) <= 1 for s, p in zip(arm.servos.values(), start))
    for sid in arm.servos:                                         # goal first, then torque
        order = [a for _, i, a, _ in arm.log if i == sid]
        assert order.index(GOAL) < order.index(TORQUE)
    assert all(a >= EPROM_END for _, _, a, _ in arm.log)           # EPROM never written


def test_moves_to_a_goal_with_limited_speed(make):
    arm = make()
    code, (s,), out = run(arm, 'hold', 'goal', '1.0,0.5,-0.5,0.3,0,1.0', 'wait', 1.0, 'read')
    assert code == 0, out
    for got, want in zip(s, (1.0, 0.5, -0.5, 0.3, 0.0, 1.0)):
        assert math.isclose(got[0], want, abs_tol=3 * TICK)
    goals = [(t, d[0] | d[1] << 8) for t, i, a, d in arm.log if i == 1 and a == GOAL]
    steps = [abs(b[1] - a[1]) * TICK for a, b in zip(goals, goals[1:])]
    assert max(steps) <= 2.4 * 0.05 + 2 * TICK                      # never a jump, even after a hiccup
    assert goals[-1][0] - goals[0][0] > 0.35                        # 1 rad at 2.4 rad/s


def test_goals_are_clamped(make):
    arm = make()
    run(arm, 'hold', 'goal', '9,9,9,9,-9,9', 'wait', 1.6, 'read')
    for s, c in zip(arm.servos.values(), CAL.values()):
        assert c['range_min'] <= s.pos <= c['range_max']
    assert math.isclose((arm.servos[1].pos - 2070) * TICK, 1.6, abs_tol=2 * TICK)


def test_starting_outside_the_limits(make):
    arm = make([2070, 700, 2040, 1950, 2048, 2500])                 # lift below its calibrated range
    code, _, out = run(arm, 'hold', 'wait', 0.3, 'read')
    assert code == 0 and arm.servos[2].pos == 700, out              # stays put without a command
    arm.log.clear()
    arm.servos[2].reg[TORQUE] = 0
    run(arm, 'hold', 'goal', '0,-1.5,0,0,0,0', 'wait', 0.5, 'read')
    assert arm.servos[2].pos >= 840                                 # a command brings it in, without a jump
    first = [d[0] | d[1] << 8 for _, i, a, d in arm.log if i == 2 and a == GOAL]
    assert first[0] == 700
    assert max(abs(b - a) for a, b in zip(first, first[1:])) * TICK <= 2.4 * 0.05 + 2 * TICK


def test_refuses_a_different_calibration(make):
    arm = make()
    other = {k: dict(v) for k, v in CAL.items()}
    other['elbow']['homing_offset'] += 50
    code, _, out = run(arm, 'hold', cal=other)
    assert code == 1 and 'elbow' in out and 'calibration' in out
    assert arm.log == []


def test_missing_servo(make):
    arm = make()
    del arm.servos[4]
    code, _, out = run(arm, 'hold')
    assert code == 1 and 'flex' in out and 'no answer' in out and arm.log == []


def test_release_only_at_rest(make):
    arm = make()
    _, _, out = run(arm, 'hold', 'release')
    assert 'release 1' in out and all(not s.reg[TORQUE] for s in arm.servos.values())
    arm = make()
    _, _, out = run(arm, 'hold', 'release', rest=1.0)
    assert 'release 0' in out and 'KEEPS HOLDING' in out and all(s.reg[TORQUE] for s in arm.servos.values())


def test_bad_checksums_are_dropped(make):
    arm = make()
    arm_run = subprocess.Popen([PROBE, arm.port, *joints(), '--', 'hold', 'wait', '0.5', 'read'],
                               stdout=subprocess.PIPE, text=True)
    import time
    time.sleep(0.3)
    arm.corrupt = 5
    out, _ = arm_run.communicate(timeout=10)
    failures = int(out.split('failures')[1].split()[0])
    assert arm_run.returncode == 0 and failures >= 1 and 'fresh 1' in out


def test_silent_bus_is_noticed(make):
    arm = make()
    p = subprocess.Popen([PROBE, arm.port, *joints(), '--', 'hold', 'wait', '1.5', 'read'],
                         stdout=subprocess.PIPE, text=True)
    import time
    time.sleep(0.4)
    arm.silent = True
    out, _ = p.communicate(timeout=10)
    assert 'fresh 0' in out
