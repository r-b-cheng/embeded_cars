"""Exercise production C motion logic and Android pilot together, at simulated time."""
import ctypes as ct
import math
import os
import subprocess
import sys
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch

root = Path(__file__).resolve().parents[1]
sim = ct.CDLL(str(root / "build/sim_car.so"))
sim.sim_line.argtypes = [ct.c_char_p, ct.c_uint32]
sim.sim_line.restype = ct.c_char_p
for mission in ("route", "explore", "detour", "blocked"):
    sim.sim_reset()
    if mission == "detour":
        sim.sim_set_course()
    elif mission == "blocked":
        sim.sim_set_narrow_course()
    app = subprocess.Popen(["java", "-ea", "-cp", str(root/"build/java"),
                            "org.embeddedcars.patrol.NavigationTest", mission],
                           stdin=subprocess.PIPE, stdout=subprocess.PIPE)
    cmd = b"S"
    farthest = 0
    try:
        for frame in range(1000 if mission in ("detour", "blocked") else 240):
            for j in range(10):
                now = frame*100 + 10*j
                sim.sim_tick(now)
            app.stdin.write(sim.sim_line(b"42 I "+cmd, now))
            app.stdin.flush()
            action, x, state = app.stdout.readline().decode().strip().split("|", 2)
            cmd = action.encode()
            farthest = max(farthest, int(x))
            if state == "路线已完成":
                break
            if mission == "blocked" and cmd == b"S" and ("净空" in state or "空间不足" in state or "未找到可达路径" in state):
                break
        if mission == "route":
            assert cmd == b"S" and state == "路线已完成" and 700 <= int(x) <= 900
        elif mission == "detour":
            assert cmd == b"S" and state == "路线已完成" and sim.sim_contacts() == 0, (farthest, state, sim.sim_contacts())
        elif mission == "blocked":
            assert cmd == b"S" and state != "路线已完成" and sim.sim_true_x() < 600 and sim.sim_contacts() == 0, (farthest, state, sim.sim_contacts())
        else:
            assert farthest >= 600, (mission, farthest, state)
        gx, gy = sim.sim_true_x(), sim.sim_true_y()
        if mission in ("route", "detour"):
            target = 800 if mission == "route" else 1600
            assert math.hypot(gx-target, gy) < 250 and sim.sim_contacts() == 0, (gx, gy)
        print("true (mm)", gx, gy, mission, "max x (estimated mm)", farthest, state)
    finally:
        app.stdin.close()
        assert app.wait(timeout=5)==0

sim.sim_reset()
upload = (b"K C 0 2", b"K H 11 2 60", b"K W 11 0 600 0", b"K W 11 1 600 600", b"K T 11")
for i, action in enumerate(upload, 1):
    reply = sim.sim_line(str(i).encode() + b" " + action, 10*i).split()
assert reply[65] == b"2" and reply[-4:] == [b"11", b"2", b"0", b"2"]
# Drive both legs without any incoming Wi-Fi commands or progress queries.
for now in range(60, 10010, 10):
    sim.sim_tick(now)
reply = sim.sim_line(b"6 K Q", 10010).split()
assert reply[-4:] == [b"11", b"3", b"2", b"2"] and reply[44:46] == [b"0", b"0"]
assert math.hypot(sim.sim_true_x() - 600, sim.sim_true_y() - 600) < 60 and sim.sim_contacts() == 0
print("Two onboard navigation legs completed and stopped with no link traffic")

sys.path.insert(0, str(root / "tools"))
import motion_route


def parked_reply(sequence):
    fields = [b"1234567890"] * 70
    fields[0], fields[1], fields[2] = b"T", str(sequence).encode(), b"0"
    fields[44], fields[45], fields[46], fields[53] = b"0", b"0", b"S", b"0"
    return b" ".join(fields) + b"\n"


sent = []
receiver, sender = os.pipe()
try:
    link = motion_route.Link(receiver, sent.append)
    link.link_diagnostics = True
    with patch.object(motion_route.select, "select", return_value=([], [], [])), patch.object(motion_route, "emit") as events:
        try:
            link.request("S")
        except TimeoutError:
            pass
        else:
            raise AssertionError("expected an initial telemetry timeout")
    assert events.call_args.kwargs["reason"] == "reply_timeout" and events.call_args.kwargs["sequence"] == 1
    replies = parked_reply(1) + parked_reply(2)
    assert len(replies) > 896
    os.write(sender, replies)
    assert link.request("S").parked()
    assert not link.expired and sent == [b"1 I S\n", b"2 I S\n"]
finally:
    os.close(receiver)
    os.close(sender)

sim.sim_reset()
ordinary = motion_route.Frame.parse(sim.sim_line(b"1 I S", 10), 1)
encoder = motion_route.Frame.parse(sim.sim_line(b"2 I E", 20), 2, encoder_diagnostics=True)
incident = motion_route.Frame.parse(sim.sim_line(b"3 I N", 30), 3, link_diagnostics=True)
assert ordinary.parked() and not ordinary.encoder_rises
assert encoder.parked() and encoder.encoder_rises == (0, 0) and encoder.encoder_same_level_irqs == (0, 0)
assert incident.parked() and incident.link_incident == (0, 0, 0, 0)
sonar = motion_route.Frame.parse(sim.sim_line(b"4 P O", 40), 4, precise_heading=True, sonar_diagnostics=True)
assert sonar.parked() and sonar.sonar_observations == ((0, -1, 0, 0, 0, 0),) * 3
assert sonar.sonar_flags == 0

# A 0.47 degree error from rounding the reference yields about 20 mm over 2.4 m.
receiver, sender = os.pipe()
sent.clear()
try:
    fields = sim.sim_line(b"1 P S", 40).split()
    fields[5] = b"-74530"
    os.write(sender, b" ".join(fields) + b"\n")
    start = motion_route.Link(receiver, sent.append, precise_heading=True).request("S")
    assert start.heading == -74.53 and sent == [b"1 P S\n"]
    direction = math.radians(start.heading)
    end = replace(start, x=round(2400*math.cos(direction)), y=round(2400*math.sin(direction)))
    precise = motion_route.StraightLeg(0, 0, start.heading, 2400)
    coarse = motion_route.StraightLeg(0, 0, round(start.heading), 2400)
    assert abs(precise.project(end)[1]) < 1 and abs(coarse.project(end)[1]) > 19
finally:
    os.close(receiver)
    os.close(sender)


class RouteSimLink:
    sequence = now = 0
    injected = False
    precise_heading = False
    stop = motion_route.Link.stop

    def request(self, action):
        self.sequence += 1
        self.now += 100
        for tick in range(self.now - 90, self.now + 1, 10):
            sim.sim_tick(tick)
        version = "P" if self.precise_heading else "I"
        request = f"{self.sequence} {version} {action}".encode()
        frame = motion_route.Frame.parse(sim.sim_line(request, self.now), self.sequence,
                                         precise_heading=self.precise_heading)
        if not self.injected and action.startswith("D ") and frame.center >= 550 and frame.state == 1:
            self.injected = True
            return replace(frame, state=7, fault=1, imu_ready=False)
        return frame


for precise_heading in (False, True):
    sim.sim_reset()
    link = RouteSimLink()
    link.precise_heading = precise_heading
    with patch.object(motion_route.time, "sleep"):
        route = motion_route.Route(link, 55, True)
        route.run([("D", 900), ("A", 90), ("D", 300)])
        stopped = link.stop()
    assert link.injected and route.recoveries == 1 and stopped.parked()
    assert 1195 <= stopped.center <= 1225 and 85 <= stopped.heading <= 100
    assert sim.sim_contacts() == 0


class ResetRouteSimLink(RouteSimLink):
    injected = True

    def __init__(self, reset_while_parking):
        self.reset_while_parking = reset_while_parking
        self.drive_done = False
        self.reset_at = None
        self.drive_after_reset = False

    def request(self, action):
        frame = super().request(action)
        if action.startswith("D "):
            self.drive_after_reset |= self.reset_at is not None
            self.drive_done = frame.state == 6
            if not self.reset_while_parking and frame.center >= 100 and self.reset_at is None:
                self.reset_at = frame.now
        elif self.reset_while_parking and self.drive_done and self.reset_at is None:
            self.reset_at = frame.now
        if self.reset_at is not None:
            return replace(frame, now=frame.now - self.reset_at + 10, pulses=(0, 0), center=0)
        return frame


for reset_while_parking in (False, True):
    sim.sim_reset()
    link = ResetRouteSimLink(reset_while_parking)
    with patch.object(motion_route.time, "sleep"), patch.object(motion_route, "emit"):
        route = motion_route.Route(link, 55, True)
        try:
            route.run([("D", 900)])
        except RuntimeError as error:
            expected = "while parking" if reset_while_parking else "during the route"
            assert expected in str(error), error
        else:
            raise AssertionError("route accepted reset counters")
    assert link.reset_at is not None and not link.drive_after_reset and link.stop().parked()


for endpoint_heading in (-4, 2, 2.3, 18):
    sim.sim_reset()
    with patch.object(motion_route.time, "sleep"):
        route = motion_route.Route(RouteSimLink(), 55, True)
        route.frame = replace(route.frame, x=1806, y=-4, heading=endpoint_heading)

        def finish_pivot(action, target, reference):
            assert action == "A" and target == round(-endpoint_heading) and reference == endpoint_heading
            route.frame = replace(route.frame, heading=0)
            return True

        with patch.object(route, "perform", side_effect=finish_pivot) as motion:
            route.track_straight(motion_route.StraightLeg(0, 0, 0, 1800))
        if endpoint_heading == 2:
            motion.assert_not_called()
        else:
            motion.assert_called_once_with("A", round(-endpoint_heading), endpoint_heading)
        assert (route.frame.x, route.frame.y) == (1806, -4)
        assert abs(route.frame.heading) <= 2


class OffsetRouteSimLink(RouteSimLink):
    injected = True

    def __init__(self, offset):
        self.offset = offset

    def request(self, action):
        frame = super().request(action)
        if frame.center >= 350:
            return replace(frame, y=frame.y + self.offset)
        return frame


def coordinate_trial(offset, track):
    sim.sim_reset()
    link = OffsetRouteSimLink(offset)
    with patch.object(motion_route.time, "sleep"), patch.object(motion_route, "emit") as events:
        route = motion_route.Route(link, 55, True)
        run = route.track if track else route.run
        run([("D", 900), ("A", 90), ("D", 300)])
        end = link.stop()
    assert end.parked() and sim.sim_contacts() == 0
    if track:
        waypoints = [call.kwargs for call in events.call_args_list if call.kwargs["event"] == "waypoint_done"]
        assert len(waypoints) == 3 and abs(waypoints[0]["lateral_mm"]) <= 20
        assert all(abs(point["heading_error_deg"]) <= (2 if point["action"] == "D" else 4)
                   for point in waypoints)
    return math.hypot(end.x - 900, end.y - 300)


for offset in (-35, 35):
    baseline = coordinate_trial(offset, False)
    tracked = coordinate_trial(offset, True)
    assert tracked <= 15 and tracked < baseline / 2, (offset, baseline, tracked)
    print(f"Injected lateral pose offset {offset} mm: endpoint error {baseline:.1f} -> {tracked:.1f} mm")
