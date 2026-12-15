#!/usr/bin/env python3
"""
When a waypoint counts as reached.

On 5 November 2026 the settle test passed 0.3 s after the move into the
0.50 m aisle, on position alone, while the vehicle was still swinging. It
began the next leg 25 degrees off its heading and 15 cm off its lane and
lost the codes it passed in that state. The settle test now asks for the
vehicle to be still and on its heading too. These cases are taken from that
flight's log (out/flight_log.csv, the start of leg 20).

No simulator.
"""

import sys

import scanner as ws

results = []


def case(name, want, alt_err=0.0, lateral=0.0, speed=0.0, yaw_err=0.0):
    got = ws.waypoint_settled(alt_err, lateral, speed, yaw_err)
    ok = got == want
    results.append(ok)
    print(f"  [{'PASS' if ok else 'FAIL'}] {name}: "
          f"{'settled' if got else 'not settled'}"
          f"{'' if ok else ' (wrong)'}")


print("=" * 68)
print("  WAYPOINT SETTLE TEST")
print("=" * 68)

case("on target, still, on heading", True)
case("on target, 1.9 deg off heading", True, yaw_err=1.9)
case("heading across the wrap, 359 vs 0 deg", True, yaw_err=359.0)
case("heading across the wrap, -359 deg", True, yaw_err=-359.0)

# The 5 November state: in position, but turning and moving.
case("25 deg off heading (5 Nov, start of leg 20)", False, yaw_err=25.0)
case("still swinging, 0.3 m/s", False, speed=0.3)
case("drifting, 0.06 m/s", False, speed=0.06)
case("3 deg off heading", False, yaw_err=3.0)

# Position still matters.
case("6 cm low", False, alt_err=0.06)
case("9 cm off the lane", False, lateral=0.09)


def timing(name, want, clock_start, clock_now, wall):
    got = ws.settle_elapsed(clock_start, clock_now, wall)
    ok = abs(got - want) < 1e-9
    results.append(ok)
    print(f"  [{'PASS' if ok else 'FAIL'}] {name}: {got:.2f} s"
          f"{'' if ok else f' (want {want:.2f})'}")


print()
print("  How long the vehicle has had to settle")
# 5 November, realistic warehouse, real time factor 0.42: after 8 s on the
# wall the vehicle had flown 3.36 s. Counting the wall timed every waypoint
# out before the vehicle had had the time it takes to stop.
timing("RTF 0.42, 8 s on the wall", 3.36, 100.0, 103.36, 8.0)
timing("RTF 1.0", 4.5, 100.0, 104.5, 4.5)
timing("no odometry yet, the wall is all there is", 2.0, 0.0, 0.0, 2.0)
timing("clock went backwards (restart), the wall", 1.0, 100.0, 50.0, 1.0)

left = ws.settle_elapsed(100.0, 103.36, 8.0) < ws.SETTLE_TIMEOUT_S
results.append(left)
print(f"  [{'PASS' if left else 'FAIL'}] RTF 0.42, 8 s on the wall: "
      f"{'still waiting' if left else 'timed out'} "
      f"(timeout {ws.SETTLE_TIMEOUT_S:.0f} s)")

print()
print("  How far the setpoint moves each step, on the vehicle's clock")
# CRUISE_SPEED is 1 m/s, but the setpoint used to advance speed x 0.1 s per
# loop on the wall clock. With the simulator below real time that is faster
# in simulated time: groundtruth on 7 and 8 November 2026 had the vehicle at
# 2.93 m/s in Harmonic and on Classic, pinned at MPC_XY_VEL_MAX. Ten wall
# steps of 0.1 s at a real time factor of 0.25 are 0.25 s of simulation.
clock, moved = 100.0, 0.0
prev = clock
for _ in range(10):
    clock += 0.1 * 0.25
    moved += ws.CRUISE_SPEED * ws.setpoint_step(prev, clock, 0.1)
    prev = clock
ok = abs(moved - 0.25) < 1e-9
results.append(ok)
print(f"  [{'PASS' if ok else 'FAIL'}] RTF 0.25, 1 s on the wall: "
      f"setpoint moved {moved:.3f} m, 0.250 m at 1 m/s of simulated time")
ok = ws.setpoint_step(0.0, 0.0, 0.1) == 0.1
results.append(ok)
print(f"  [{'PASS' if ok else 'FAIL'}] no vehicle clock yet: falls back to the wall step")
ok = ws.setpoint_step(100.0, 130.0, 0.1) == ws.SETPOINT_STEP_MAX
results.append(ok)
print(f"  [{'PASS' if ok else 'FAIL'}] a clock jump is capped at "
      f"{ws.SETPOINT_STEP_MAX} s, not flown as one leap")
import inspect  # noqa: E402
src = inspect.getsource(ws.goto_waypoint)
ok = "setpoint_step(" in src and "speed * dt)" not in src
results.append(ok)
print(f"  [{'PASS' if ok else 'FAIL'}] goto_waypoint advances by setpoint_step, "
      f"not by the wall step")

print()
passed = sum(results)
print(f"  {passed}/{len(results)} passed")
if passed != len(results):
    sys.exit(1)
