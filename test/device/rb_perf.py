#!/usr/bin/env python3
"""
Black-box performance baseline of an RB-09 (or any build with "Enable NMEA
Output" on) over its USB port, with no firmware change.

What it can see: rb_increase_lvgl_tick() prints $RBATT from a 100 ms LVGL timer
(RB02_Workflow.c) that runs in the same task as rendering (LVGL_Driver.c,
lvgl_port_task). In LVGL 8 a late timer restarts its period from when it ran,
so the measured $RBATT interval is 100 ms plus however long the LVGL task was
busy (rendering, flush, vsync wait) or asleep past the deadline (FreeRTOS tick
granularity). Its mean and tail are a proxy for LVGL task load. Frame rate,
CPU load and heap are NOT visible; they need an instrumented build.

Scenarios, each with the attitude screen showing:
  idle          no input at all (attitude goes INOP after 1 s)
  static_10hz   master at 10 Hz with a constant attitude: no redraw needed
  moving_10hz   master at 10 Hz with roll/pitch sweeping: realistic RB-02 master
  moving_50hz   roll/pitch changing at 50 Hz: a redraw at every 30 ms refresh
  flood_200hz   $RBATT at 200 Hz: USB console task + parser stress

Also measured: "data age" = time from writing a sample to the $RBATT echo that
first carries it (includes up to one 100 ms print period), and the ratio of
"Slave Data:" acknowledgements to lines sent (input loss).

  test/device/rb_perf.py                       # /dev/ttyACM0, all scenarios
  test/device/rb_perf.py --duration 60 --json out.json moving_50hz

Opens the port with DTR high / RTS low so the running firmware is not reset.
"""
import argparse
import json
import math
import statistics
import sys
import threading
import time

import serial

sys.path.insert(0, __import__("os").path.dirname(__file__))
from rb09_slave import CRASH_MARKERS, TAIL, fields, nmea, parse_echo  # noqa: E402

WARMUP = 2.0


def sample(t):
    """Roll/pitch sweep: 60 deg roll over 4 s, 20 deg pitch over 3 s, both
    rounded as the RB-09 echoes them so samples can be matched."""
    roll = round(60.0 * math.sin(2 * math.pi * t / 4.0), 2)
    pitch = round(20.0 * math.sin(2 * math.pi * t / 3.0), 2)
    return roll, pitch


def rbatt(roll, pitch):
    att = (roll, pitch, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)
    return nmea("RBATT," + fields(att + TAIL))


class Port:
    def __init__(self, path):
        self.s = serial.Serial()
        self.s.port = path
        self.s.baudrate = 115200
        self.s.timeout = 0.02
        self.s.write_timeout = 5
        self.s.dtr = True
        self.s.rts = False
        self.s.open()
        self.lock = threading.Lock()
        self.lines = []  # (t, text)
        self.closed = False
        self.t = threading.Thread(target=self._read, daemon=True)
        self.t.start()

    def _read(self):
        pending = b""
        while not self.closed:
            data = self.s.read(self.s.in_waiting or 1)
            if not data:
                continue
            t = time.monotonic()
            pending += data
            *complete, pending = pending.split(b"\n")
            with self.lock:
                for raw in complete:
                    self.lines.append((t, raw.decode("ascii", "replace").strip()))

    def since(self, t0, t1=float("inf")):
        with self.lock:
            return [(t, x) for t, x in self.lines if t0 <= t < t1]

    def write(self, line):
        self.s.write((line + "\n").encode("ascii"))

    def close(self):
        self.closed = True
        self.t.join(1)
        self.s.close()


def pct(values, p):
    if not values:
        return None
    v = sorted(values)
    k = (len(v) - 1) * p / 100.0
    lo, hi = math.floor(k), math.ceil(k)
    return v[lo] + (v[hi] - v[lo]) * (k - lo)


def stats_ms(values):
    if not values:
        return None
    ms = [x * 1000 for x in values]
    return {
        "n": len(ms),
        "mean": round(statistics.fmean(ms), 1),
        "stdev": round(statistics.pstdev(ms), 1),
        "p50": round(pct(ms, 50), 1),
        "p95": round(pct(ms, 95), 1),
        "p99": round(pct(ms, 99), 1),
        "max": round(max(ms), 1),
        "min": round(min(ms), 1),
    }


def run(port, name, duration, rate, moving):
    sent = []  # (t, roll, pitch)
    stop = threading.Event()

    def sender():
        t0 = time.monotonic()
        nxt = t0
        while not stop.is_set():
            now = time.monotonic()
            if now >= nxt:
                roll, pitch = sample(now - t0) if moving else (12.5, 3.25)
                port.write(rbatt(roll, pitch))
                sent.append((time.monotonic(), roll, pitch))
                nxt += 1.0 / rate
                if nxt < now:
                    nxt = now
            time.sleep(0.0005)

    start = time.monotonic()
    th = None
    if rate:
        th = threading.Thread(target=sender, daemon=True)
        th.start()
    time.sleep(duration)
    stop.set()
    if th:
        th.join(1)
    end = time.monotonic()
    time.sleep(0.3)  # let trailing acknowledgements arrive

    lines = port.since(start, end + 0.3)
    crashes = [x for _, x in lines if any(m in x for m in CRASH_MARKERS)]
    echoes = []
    for t, x in lines:
        e = parse_echo(x)
        if e and e[0] == "RBATT" and start + WARMUP <= t < end:
            echoes.append((t, e[1]))
    intervals = [b[0] - a[0] for a, b in zip(echoes, echoes[1:])]
    window = (echoes[-1][0] - echoes[0][0]) if len(echoes) > 1 else 0
    rate_hz = (len(echoes) - 1) / window if window else 0

    ages = []
    if moving and sent:
        # The sweep repeats every 12 s: match each echo to the most recent
        # write of that value before it, and count each write once.
        last_write = {}
        used = set()
        i = 0
        for t, v in echoes:
            while i < len(sent) and sent[i][0] <= t:
                last_write[(sent[i][1], sent[i][2])] = sent[i][0]
                i += 1
            key = (round(v[0], 2), round(v[1], 2))
            tw = last_write.get(key)
            if tw is not None and tw not in used:
                used.add(tw)
                ages.append(t - tw)

    acks = sum(1 for t, x in lines if x.startswith("Slave Data: $RBATT"))
    n_sent = len(sent)
    result = {
        "scenario": name,
        "duration_s": duration,
        "input_rate_hz": rate,
        "lines_sent": n_sent,
        "acks": acks,
        "ack_ratio": round(acks / n_sent, 3) if n_sent else None,
        "echo_rate_hz": round(rate_hz, 2),
        "echo_interval_ms": stats_ms(intervals),
        "late_over_150ms": sum(1 for i in intervals if i > 0.150),
        "data_age_ms": stats_ms(ages),
        "crash_lines": crashes[:5],
    }
    return result


SCENARIOS = {
    "idle": (0, False),
    "static_10hz": (10, False),
    "moving_10hz": (10, True),
    "moving_50hz": (50, True),
    "flood_200hz": (200, True),
}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    ap.add_argument("scenarios", nargs="*", default=list(SCENARIOS))
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--duration", type=float, default=30.0)
    ap.add_argument("--rest", type=float, default=3.0, help="pause between scenarios")
    ap.add_argument("--json", help="write results here")
    a = ap.parse_args()

    port = Port(a.port)
    time.sleep(1.0)
    if not any(parse_echo(x) for _, x in port.since(0)):
        print("no $RBATT in 1 s: is 'Enable NMEA Output' on?", file=sys.stderr)
        port.close()
        return 2
    results = []
    for name in a.scenarios:
        rate, moving = SCENARIOS[name]
        r = run(port, name, a.duration, rate, moving)
        results.append(r)
        ei, da = r["echo_interval_ms"] or {}, r["data_age_ms"] or {}
        print("%-12s echo %.2f Hz  interval mean %s p50 %s p95 %s p99 %s max %s ms  "
              "late>150 %d  age p50 %s p95 %s ms  ack %s  crash %d" % (
                  name, r["echo_rate_hz"], ei.get("mean"), ei.get("p50"), ei.get("p95"),
                  ei.get("p99"), ei.get("max"), r["late_over_150ms"], da.get("p50"),
                  da.get("p95"), r["ack_ratio"], len(r["crash_lines"])), flush=True)
        time.sleep(a.rest)
    port.close()
    if a.json:
        with open(a.json, "w") as f:
            json.dump({"port": a.port, "when": time.strftime("%Y-%m-%dT%H:%M:%S"),
                       "results": results}, f, indent=2)
    return 1 if any(r["crash_lines"] for r in results) else 0


if __name__ == "__main__":
    sys.exit(main())
