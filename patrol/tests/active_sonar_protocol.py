"""Exercise production Java controller and C firmware with deterministic 100 ms wire requests."""
import ctypes as ct
import math
from pathlib import Path
import subprocess

ROOT=Path(__file__).resolve().parents[1]
sim=ct.CDLL(str(ROOT/"build/sim_car.so"))
sim.sim_line.argtypes=[ct.c_char_p,ct.c_uint32]
sim.sim_line.restype=ct.c_char_p
sim.sim_reset()
sim.sim_set_course()
child=subprocess.Popen(["java","-ea","-cp",str(ROOT/"build/java"),
    "org.embeddedcars.patrol.ActiveSonarProtocolTest"],stdin=subprocess.PIPE,stdout=subprocess.PIPE)
now=0
max_radius=0
try:
    for line in child.stdout:
        if now>115000:
            raise AssertionError("protocol mission exceeded simulated test budget")
        for tick in range(now+10,now+101,10):
            sim.sim_tick(tick)
            max_radius=max(max_radius,math.hypot(sim.sim_true_x(),sim.sim_true_y()))
        now+=100
        reply=sim.sim_line(line.rstrip(b"\r\n"),now)
        if not reply:
            raise AssertionError(f"firmware rejected {line!r}")
        child.stdin.write(reply if reply.endswith(b"\n") else reply+b"\n")
        child.stdin.flush()
    if child.wait(timeout=10)!=0:
        raise AssertionError("Java protocol regression failed")
    x,y=sim.sim_true_x(),sim.sim_true_y()
    contacts=sim.sim_contacts()
    print(f"C firmware loop: ground-truth final ({x}, {y}) mm; maximum radius {max_radius:.1f} mm; contacts {contacts}")
    assert contacts==0
    assert max_radius<=500
    assert math.hypot(x,y)<=30
finally:
    if child.poll() is None:
        child.kill()
        child.wait()
