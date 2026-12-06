"""Run an ordered relative route on a patrol vehicle using its I protocol."""

import argparse
from collections import deque
from contextlib import contextmanager
from dataclasses import dataclass
import json
import math
import os
import select
import socket
import subprocess
import time


def angle_delta(target, origin):
    return (target - origin + 180) % 360 - 180


@dataclass(frozen=True)
class Frame:
    state: int
    x: int
    y: int
    heading: float
    now: int
    task: int
    imu_ready: bool
    imu_stamp: int
    center: int
    pulses: tuple
    pwm: tuple
    action: str
    target: int
    fault: int
    encoder_rises: tuple = ()
    encoder_same_level_irqs: tuple = ()
    link_incident: tuple = ()
    trace: tuple = ()
    sonar_observations: tuple = ()
    sonar_flags: int = 0

    @classmethod
    def parse(cls, line, sequence, encoder_diagnostics=False, link_diagnostics=False,
              precise_heading=False, sonar_diagnostics=False):
        fields = line.decode('ascii').split()
        expected_fields = 74 if encoder_diagnostics or link_diagnostics or sonar_diagnostics else 70
        if len(fields) != expected_fields or fields[:2] != ['T', str(sequence)]:
            raise ValueError('unexpected I protocol response')
        get = lambda index: int(fields[index])
        rises = (get(70), get(71)) if encoder_diagnostics else ()
        same_level = (get(72), get(73)) if encoder_diagnostics else ()
        incident = tuple(int(field) for field in fields[70:74]) if link_diagnostics else ()
        heading = get(5) / 1000 if precise_heading else get(5)
        observations = tuple(
            tuple(int(field) for field in fields[index:index+5]) + (get(70+sector),)
            for sector, index in enumerate((6, 11, 16))
        ) if sonar_diagnostics else ()
        return cls(get(2), get(3), get(4), heading, get(21), get(26), get(25) == 1, get(48), get(43),
                   (get(22), get(37)), (get(44), get(45)), fields[46], get(47), get(53), rises, same_level,
                   incident, tuple(int(value) for value in fields[58:64]), observations,
                   get(73) if sonar_diagnostics else 0)

    def fresh(self):
        return self.imu_ready and ((self.now - self.imu_stamp) & 0xffffffff) <= 100

    def parked(self):
        return self.state == 0 and self.action == 'S' and self.pwm == (0, 0) and not self.fault

    def continuous_after(self, earlier):
        return all(((new - old) & 0xffffffff) < 0x80000000
                   for new, old in zip((self.now, *self.pulses), (earlier.now, *earlier.pulses)))


class Link:
    def __init__(self, receiver, send, precise_heading=False):
        self.receiver, self.send = receiver, send
        self.sequence, self.pending = 0, b''
        self.expired = deque(maxlen=8)
        self.link_diagnostics = False
        self.last_link_reply = None
        self.precise_heading = precise_heading

    def report_link_error(self, reason, action, sent_ms):
        if self.link_diagnostics:
            emit(event='link_error', reason=reason, sequence=self.sequence, action=action,
                 sent_ms=sent_ms, host_ms=time.time_ns() // 1000000,
                 buffered_bytes=len(self.pending), last_reply=self.last_link_reply)

    def request(self, action):
        self.sequence = (self.sequence + 1) & 65535
        sent_ms = time.time_ns() // 1000000 if self.link_diagnostics else None
        try:
            version = 'P' if self.precise_heading else 'I'
            self.send(f'{self.sequence} {version} {action}\n'.encode('ascii'))
        except OSError:
            self.report_link_error('send_failed', action, sent_ms)
            raise
        deadline = time.monotonic() + 0.55
        while True:
            left = deadline - time.monotonic()
            if left <= 0:
                break
            if b'\n' in self.pending:
                line, self.pending = self.pending.split(b'\n', 1)
                if len(line) >= 896:
                    raise ValueError('oversize response')
                head = line.split(b' ', 2)
                if len(head) == 3 and head[0] == b'T' and head[1] in self.expired:
                    self.expired.remove(head[1])
                    continue
                frame = Frame.parse(line, self.sequence, encoder_diagnostics=action == 'E',
                                    link_diagnostics=action == 'N', precise_heading=self.precise_heading,
                                    sonar_diagnostics=action == 'O')
                if self.link_diagnostics:
                    fields = line.split()
                    self.last_link_reply = dict(host_ms=time.time_ns() // 1000000, board_ms=frame.now,
                        state=frame.state, fault=frame.fault, imu_ready=frame.fresh(),
                        uart_errors=int(fields[54]), radio_resets=int(fields[55]), imu_diag=int(fields[67]),
                        trace=[int(value) for value in fields[58:64]])
                self.expired.clear()
                return frame
            if len(self.pending) >= 896:
                raise ValueError('oversize response')
            if not select.select([self.receiver], [], [], left)[0]:
                break
            chunk = os.read(self.receiver, 1024)
            if not chunk:
                self.report_link_error('stream_closed', action, sent_ms)
                raise ConnectionError('car closed the route connection')
            self.pending += chunk
        self.expired.append(str(self.sequence).encode('ascii'))
        self.report_link_error('reply_timeout', action, sent_ms)
        raise TimeoutError('route telemetry timed out')

    def stop(self):
        previous = None
        for _ in range(5):
            try:
                frame = self.request('S')
                if (frame.parked() and previous and frame.pulses == previous.pulses and
                        frame.now != previous.now and frame.continuous_after(previous)):
                    return frame
                previous = frame if frame.parked() else None
            except (OSError, ValueError):
                previous = None
            time.sleep(0.18)
        raise RuntimeError('parking could not be verified')


class ImuInterrupted(RuntimeError):
    pass


@dataclass(frozen=True)
class StraightLeg:
    x: float
    y: float
    heading: int
    length: int

    def direction(self):
        angle = math.radians(self.heading)
        return math.cos(angle), math.sin(angle)

    def project(self, frame):
        ux, uy = self.direction()
        dx, dy = frame.x - self.x, frame.y - self.y
        return dx * ux + dy * uy, -dx * uy + dy * ux

    def end(self):
        ux, uy = self.direction()
        return self.x + self.length * ux, self.y + self.length * uy


@contextmanager
def connect(host, port, through_phone, precise_heading=False):
    if not through_phone:
        with socket.create_connection((host, port), 3) as peer:
            yield Link(peer.fileno(), peer.sendall, precise_heading)
        return
    process = subprocess.Popen(['adb', '-d', 'shell', '-T', 'toybox', 'nc', '-w', '3', '-W', '3', host, str(port)],
                               stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)
    try:
        yield Link(process.stdout.fileno(), process.stdin.write, precise_heading)
    finally:
        process.terminate()
        try:
            process.wait(timeout=1)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


class Route:
    LOOKAHEAD_MM = 180
    POSITION_TOLERANCE_MM = 20
    MAX_HEADING_OFFSET = 15
    FINAL_HEADING_TOLERANCE_DEG = 2

    def __init__(self, link, pwm, bypass):
        self.link, self.pwm, self.bypass = link, pwm, bypass
        self.frame = link.stop()
        self.task = self.frame.task
        self.recoveries = 0

    def wait_for_imu(self):
        self.recoveries += 1
        if self.recoveries > 3:
            raise RuntimeError('IMU interruptions exceeded the route retry limit')
        before = self.frame
        previous = before
        deadline = time.monotonic() + 10
        good = 0
        emit(event='waiting_for_imu', attempt=self.recoveries)
        while time.monotonic() < deadline:
            frame = self.link.request('S')
            if not frame.parked() or frame.pulses != before.pulses or not frame.continuous_after(previous):
                raise RuntimeError('vehicle moved or reset while waiting for the IMU')
            if frame.now != previous.now:
                good = good + 1 if frame.fresh() else 0
            previous = frame
            if good == 3:
                self.frame = frame
                emit(event='imu_recovered', attempt=self.recoveries)
                return
            time.sleep(0.18)
        raise RuntimeError('IMU did not recover within 10 seconds')

    def perform(self, action, target, reference):
        try:
            self.run_task(action, target, reference)
        except ImuInterrupted:
            self.wait_for_imu()
            return False
        return True

    def run_task(self, action, target, reference):
        before = self.frame
        if not before.fresh():
            raise ImuInterrupted('IMU unavailable at the start of a segment')
        self.task = self.task % 65535 + 1
        command = f'{action} {self.task} {target} {self.pwm} {int(self.bypass)}'
        limit = 4.8 if self.bypass else 5 + max(0, target) * 0.05
        deadline = time.monotonic() + limit
        frame = before
        try:
            while time.monotonic() < deadline:
                previous = frame
                frame = self.link.request(command)
                if not frame.continuous_after(previous):
                    raise RuntimeError('vehicle clock or wheel counters reset during the route')
                if action == 'D' and frame.trace and frame.trace[2] == 8 and frame.trace[1] >= before.now:
                    emit(event='distance_stop', cutoff_mm=frame.trace[3], settled_mm=frame.trace[4])
                if frame.fault not in (0, 1) or frame.state in (4, 5, 8):
                    raise RuntimeError(f'motion feedback unavailable (state {frame.state}, fault {frame.fault})')
                if not frame.fresh() or frame.fault == 1:
                    raise ImuInterrupted('IMU feedback was interrupted')
                if frame.state == 7:
                    raise RuntimeError('car reported a feedback fault')
                if frame.state in (2, 3):
                    raise RuntimeError('sonar stopped the segment')
                if frame.task != self.task or frame.action != action or frame.target != target:
                    raise RuntimeError('car did not accept the current route segment')
                if action == 'D' and abs(angle_delta(frame.heading, reference)) >= 12:
                    raise RuntimeError('drive strayed from the route heading')
                if frame.state == 6:
                    if frame.pwm != (0, 0):
                        raise RuntimeError('completion still has wheel output')
                    break
                time.sleep(0.065)
            else:
                raise RuntimeError('segment timed out')
        finally:
            self.frame = self.link.stop()
            if not self.frame.continuous_after(frame):
                raise RuntimeError('vehicle clock or wheel counters reset while parking')
            emit(event='segment', action=action, target=target, task=self.task, state=frame.state,
                 distance_mm=self.frame.center - before.center,
                 angle_deg=round(angle_delta(self.frame.heading, before.heading), 3), pwm=self.frame.pwm)
        if not self.frame.fresh():
            raise ImuInterrupted('IMU unavailable after stopping')
        expected_both_wheels = target >= 40 if action == 'D' else abs(target) >= 20
        if expected_both_wheels and any(end == start for start, end in zip(before.pulses, self.frame.pulses)):
            raise RuntimeError('both wheel encoders did not confirm motion')

    def run(self, legs):
        for index, (action, value) in enumerate(legs, 1):
            start = self.frame
            if action == 'A':
                target_heading = start.heading + value
                remaining = value
                while not self.perform('A', round(max(-90, min(90, remaining))), self.frame.heading):
                    remaining = angle_delta(target_heading, self.frame.heading)
                    if abs(remaining) <= 3:
                        break
                if abs(angle_delta(target_heading, self.frame.heading)) > 15:
                    raise RuntimeError('angle at the turn exit is outside tolerance')
            else:
                maximum = 300 if self.bypass else 10000
                remaining = value
                while remaining >= 10:
                    error = angle_delta(self.frame.heading, start.heading)
                    if abs(error) >= 12:
                        raise RuntimeError('drive stopped outside the route heading limit')
                    if abs(error) >= 5:
                        if not self.perform('A', round(-error), self.frame.heading):
                            continue
                        if abs(angle_delta(self.frame.heading, start.heading)) > 7:
                            raise RuntimeError('heading correction did not converge')
                    self.perform('D', min(remaining, maximum), start.heading)
                    remaining = value - (self.frame.center - start.center)
                self.align(start.heading, self.FINAL_HEADING_TOLERANCE_DEG)
            emit(event='leg_done', leg=index, action=action, target=value,
                 distance_mm=self.frame.center - start.center,
                 angle_deg=round(angle_delta(self.frame.heading, start.heading), 3))

    def align(self, heading, tolerance=4):
        for _ in range(3):
            error = angle_delta(heading, self.frame.heading)
            if abs(error) <= tolerance:
                return
            self.perform('A', round(max(-90, min(90, error))), self.frame.heading)
        if abs(angle_delta(heading, self.frame.heading)) > tolerance:
            raise RuntimeError('car did not settle at the planned heading')

    def track_straight(self, line):
        along_tolerance = min(self.POSITION_TOLERANCE_MM, line.length / 3)
        while True:
            along, cross = line.project(self.frame)
            remaining = line.length - along
            if abs(remaining) <= along_tolerance and abs(cross) <= self.POSITION_TOLERANCE_MM:
                self.align(line.heading, self.FINAL_HEADING_TOLERANCE_DEG)
                final_along, final_cross = line.project(self.frame)
                if (abs(line.length - final_along) > along_tolerance or
                        abs(final_cross) > self.POSITION_TOLERANCE_MM):
                    raise RuntimeError('route position changed outside tolerance while restoring the final heading')
                return
            if remaining < 10 or abs(cross) > 120:
                raise RuntimeError(f'route position outside correction limits (remaining {remaining:.0f} mm, lateral {cross:.0f} mm)')

            lookahead = min(self.LOOKAHEAD_MM, remaining)
            offset = math.degrees(math.atan2(-cross, lookahead))
            heading = line.heading + max(-self.MAX_HEADING_OFFSET, min(self.MAX_HEADING_OFFSET, offset))
            self.align(heading)
            deviation = math.radians(angle_delta(self.frame.heading, line.heading))
            distance = min(self.LOOKAHEAD_MM, round(lookahead / math.cos(deviation)))
            completed = self.perform('D', max(10, distance), self.frame.heading)
            if completed and line.project(self.frame)[0] - along < 2:
                raise RuntimeError('wheel travel did not move the estimated position along the route')

    def track(self, legs):
        """Follow the route anchored to its original pose, even after drifting."""
        if not self.frame.fresh():
            self.wait_for_imu()
        x, y, heading = self.frame.x, self.frame.y, self.frame.heading
        for index, (action, value) in enumerate(legs, 1):
            cross = None
            if action == 'D':
                line = StraightLeg(x, y, heading, value)
                self.track_straight(line)
                _, cross = line.project(self.frame)
                x, y = line.end()
            else:
                heading += value
                self.align(heading)
            emit(event='waypoint_done', leg=index, action=action, target=value,
                 goal_mm=[round(x), round(y)], position_mm=[self.frame.x, self.frame.y],
                 lateral_mm=None if cross is None else round(cross, 1),
                 heading_error_deg=round(angle_delta(self.frame.heading, heading), 3))


def emit(**message):
    print(json.dumps(message, ensure_ascii=False), flush=True)


def report_link_incident(link):
    frame = link.request('N')
    incident_id, board_ms, reason, detail = frame.link_incident
    emit(event='link_incident', host_ms=time.time_ns() // 1000000, current_board_ms=frame.now,
         incident_id=incident_id, incident_board_ms=board_ms, reason=reason, phase=detail & 255,
         setup_step=(detail >> 8) & 255, detail=detail >> 16)


def report_sonar(link):
    previous = [None, None, None]
    for _ in range(12):
        frame = link.request('O')
        for i, (name, ray) in enumerate(zip(('front', 'left', 'right'), frame.sonar_observations)):
            stamp, mm, x, y, angle, width = ray
            if stamp == previous[i]:
                continue
            previous[i] = stamp
            emit(event='sonar_echo', sector=name, sample_ms=stamp, raw_mm=mm, echo_us=width,
                 position_mm=[x, y], heading_deg=angle, pending=bool(frame.sonar_flags & (1 << i)),
                 close_stop=bool(frame.sonar_flags & (1 << (3+i))),
                 ambiguous=bool(frame.sonar_flags & (1 << (6+i))))
        time.sleep(0.15)


def leg(text):
    try:
        action, value = text.upper().split(':')
        value = int(value)
        if action == 'D' and 10 <= value <= 10000 or action == 'A' and 1 <= abs(value) <= 90:
            return action, value
    except ValueError:
        pass
    raise argparse.ArgumentTypeError('use D:millimetres (10–10000) or A:signed-degrees (±1–90)')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('host')
    parser.add_argument('legs', nargs='*', type=leg)
    parser.add_argument('--port', type=int, default=7070)
    parser.add_argument('--adb', action='store_true', help='connect through the USB-connected Android hotspot')
    parser.add_argument('--pwm', type=int, default=55)
    parser.add_argument('--bypass-sonar', action='store_true', help='supervised route only, with the entire track clear')
    parser.add_argument('--track-path', action='store_true', help='correct lateral error relative to the original route coordinates')
    parser.add_argument('--precise-heading', action='store_true', help='use fractional heading telemetry on compatible firmware')
    parser.add_argument('--encoder-diagnostics', action='store_true', help='log raw and qualified encoder counts at the route endpoints')
    parser.add_argument('--link-diagnostics', action='store_true', help='log link faults, or read the last link incident without a route')
    parser.add_argument('--sonar-diagnostics', action='store_true', help='read raw Echo samples from the parked car')
    args = parser.parse_args()
    if not args.legs and not (args.link_diagnostics or args.sonar_diagnostics):
        parser.error('provide route legs or select a diagnostic')
    if args.legs and args.sonar_diagnostics:
        parser.error('--sonar-diagnostics is only available when parked')
    if not 1 <= args.pwm <= (60 if args.bypass_sonar else 100):
        parser.error('PWM is out of range for this route')
    try:
        with connect(args.host, args.port, args.adb, args.precise_heading) as link:
            link.link_diagnostics = args.link_diagnostics
            if not args.legs:
                link.stop()
                if args.link_diagnostics:
                    report_link_incident(link)
                if args.sonar_diagnostics:
                    report_sonar(link)
                return 0
            try:
                route = Route(link, args.pwm, args.bypass_sonar)
                if args.link_diagnostics:
                    report_link_incident(link)
                if args.encoder_diagnostics:
                    start = link.request('E')
                    if not start.parked() or not start.continuous_after(route.frame) or start.pulses != route.frame.pulses:
                        raise RuntimeError('vehicle moved or reset while reading the encoder baseline')
                    emit(event='encoder_start', pulses=start.pulses, raw_rises=start.encoder_rises,
                         same_level_irqs=start.encoder_same_level_irqs)
                if args.track_path:
                    route.track(args.legs)
                else:
                    route.run(args.legs)
            finally:
                stopped = link.stop()
                emit(event='parked', pwm=stopped.pwm, heading=stopped.heading, imu_ready=stopped.fresh())
            if args.encoder_diagnostics:
                end = link.request('E')
                if not end.parked() or not end.continuous_after(stopped) or end.pulses != stopped.pulses:
                    raise RuntimeError('vehicle moved or reset while reading the final encoder counts')
                emit(event='encoder_end', pulses=end.pulses, raw_rises=end.encoder_rises,
                     same_level_irqs=end.encoder_same_level_irqs)
    except (OSError, ValueError, RuntimeError) as error:
        emit(event='route_stopped', reason=str(error))
        return 1
    emit(event='route_done')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
