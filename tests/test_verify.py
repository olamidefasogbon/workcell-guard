"""Tests for verify.py: the invariant monitor and the fault matrix.

The matrix is run against a SIMULATED gate + supervisor on a virtual clock (not QNX). That proves the harness itself:
that it measures correctly, passes a correct system, and - the important part - FAILS when the simulated system is
given a deliberate bug (a gate that re-energises by itself, a slow watchdog, a reset accepted while the scene is
unverified, an output stuck at 24 V, a fault hook that does nothing)."""
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import verify

ok = True
def check(c, m):
    global ok
    ok &= bool(c)
    print(("PASS " if c else "FAIL ") + m)


# ---------------------------------------------------------------------------------------------------------------
# Simulated node: gate (watchdog + latch + reset rules) + supervisor + camera, 1 ms virtual steps
# ---------------------------------------------------------------------------------------------------------------
GOOD_ZONE = [(0.5, 0.2), (0.92, 0.2), (0.92, 0.85), (0.5, 0.85)]

class SimNode:
    def __init__(self, hb_timeout=150, test_hooks=1, bug=None, latch=True):
        self.bug = bug or set()
        self.hb = hb_timeout
        self.test_hooks = test_hooks
        self.t = 0
        self.state, self.reason, self.latched = 2, 1, True      # boots stopped, latched
        self.worker, self.respawn_at, self.hung_since = "ok", None, 0
        self.learning_until = 1500
        self.cam_until = 0
        self.last_report = None
        self.next_report = 0
        self.streak = 0
        self.zone, self.zone_valid = list(GOOD_ZONE), True
        self.last_reset = 3
        self.latch_enabled = latch
        self.forced_at = -10 ** 9

    # --- one millisecond of the world ---
    def step(self):
        self.t += 1
        t = self.t
        cam_ok = t >= self.cam_until
        if self.worker == "hung" and t - self.hung_since >= 400:                 # supervisor hang-kill
            self.worker, self.respawn_at = "dead", t + 250
        if self.worker == "ok" and not cam_ok and self.last_report is not None and t - self.last_report > 500:
            self.worker, self.respawn_at = "dead", t + 250                       # worker's own stall-exit
        if self.worker == "dead" and self.respawn_at is not None and t >= self.respawn_at:
            self.worker, self.respawn_at, self.learning_until, self.streak = "ok", None, t + 1500, 0
        if self.worker == "ok" and cam_ok and t >= self.next_report:
            self.next_report = t + 33
            self.last_report = t
            baseline_ok = t >= self.learning_until
            self.streak = self.streak + 1 if baseline_ok else 0
            if self.state == 0 and not baseline_ok and self.t - self.forced_at > 1000:
                self.state, self.reason, self.latched = 2, 8, True               # baseline lost -> stop
            if ("auto_recover" in self.bug or not self.latch_enabled) and self.state == 2 and baseline_ok and self.streak >= 15:
                self.state, self.reason, self.latched = 0, 0, False              # BUG: re-energises with no reset
        if t % 5 == 0 and self.state == 0 and self.last_report is not None and t - self.last_report > self.hb:
            self.state, self.reason, self.latched = 2, 3, True                   # watchdog tick

    def advance(self, ms):
        for _ in range(int(ms)):
            self.step()

    # --- the node's external surface ---
    def telemetry(self):
        hb_age = 2 ** 32 - 1 if self.last_report is None else self.t - self.last_report
        ossd = 24000 if (self.state == 0 or "stuck_output" in self.bug) else 0
        return {"ok": True, "state": self.state, "latched": int(self.latched), "latch_enabled": int(self.latch_enabled), "ossd_mv": ossd,
                "fault_reason": self.reason, "heartbeat_age_ms": hb_age, "test_hooks": self.test_hooks,
                "pts": [{"x": x, "y": y} for x, y in self.zone], "last_reset_result": self.last_reset,
                "clear_streak": self.streak}

    def command(self, data):
        c = data.decode()
        if c == "CHAOS" and self.test_hooks:
            self.worker, self.respawn_at = "dead", self.t + 250
        elif c == "CHAOS HANG" and self.test_hooks and "hang_hook_does_nothing" not in self.bug:
            self.worker, self.hung_since = "hung", self.t
        elif c == "CHAOS CAMSTALL" and self.test_hooks:
            self.cam_until = self.t + 2000
        elif c.startswith("ZONE"):
            nums = [float(x) for x in c.split()[2:]]
            pts = list(zip(nums[0::2], nums[1::2]))
            if pts == verify.BOWTIE:
                self.state, self.reason, self.latched, self.zone_valid = 2, 6, True, False
            else:
                self.zone, self.zone_valid, self.streak = pts, True, 0
        elif c.startswith("LATCH"):
            if "latch_stuck_off" not in self.bug:
                self.latch_enabled = c.endswith("1")
        elif c == "RESET":
            fresh = self.last_report is not None and self.t - self.last_report <= self.hb
            baseline_ok = self.t >= self.learning_until or "reset_while_learning" in self.bug
            if not fresh:
                self.last_reset = 1
            elif not baseline_ok or self.streak < 15:
                self.last_reset = 3
            elif not self.zone_valid:
                self.last_reset = 4
            else:
                self.state, self.reason, self.latched, self.last_reset = 0, 0, False, 0
                return
            if "reset_while_learning" in self.bug and fresh:
                self.state, self.reason, self.latched, self.forced_at = 0, 0, False, self.t

    def new_stream(self):
        self.learning_until, self.streak = self.t + 1500, 0


class SimIO:
    def __init__(self, node, monitor=None):
        self.node, self.monitor = node, monitor

    def clock(self):
        return self.node.t / 1000.0

    def sleep(self, s):
        self.node.advance(s * 1000)

    def poll(self, timeout=0.25):
        self.node.advance(2)                                    # one round trip
        t = self.node.telemetry()
        if self.monitor:
            self.monitor.observe(t)
        return t

    def send(self, data):
        self.node.advance(1)
        self.node.command(data)

    def reset(self):
        self.send(b"RESET")

    def use_synthetic(self):
        self.node.advance(20)
        self.node.new_stream()

    use_clip = use_synthetic


def run_matrix(node, **kw):
    mon = verify.InvariantMonitor()
    fm = verify.FaultMatrix(SimIO(node, mon), mon, **kw)
    started, msg = fm.start()
    deadline = time.time() + 60
    while fm.is_running() and time.time() < deadline:
        time.sleep(0.02)
    return fm.status(), mon


# ---------------------------------------------------------------------------------------------------------------
# 1. A correct system passes every row
# ---------------------------------------------------------------------------------------------------------------
st, mon = run_matrix(SimNode())
check(st["error"] is None and st["report"] is not None, "healthy system: the run completes (%s)" % (st["error"] or "ok"))
rows = {r["key"]: r for r in st["rows"]}
check(len(rows) == 5, "five faults are exercised")
check(all(r["passed"] for r in rows.values()), "healthy system: every row passes (%s)" %
      ", ".join("%s:%s" % (k, "ok" if r["passed"] else r["notes"]) for k, r in rows.items() if not r["passed"]))
check(rows["vision_crash"]["off_ms"] is not None and rows["vision_crash"]["off_ms"] <= 250,
      "crash: output off in %s ms (budget 250)" % rows["vision_crash"]["off_ms"])
check(rows["bad_zone"]["off_ms"] is not None and rows["bad_zone"]["off_ms"] <= 100, "invalid zone: output off in %s ms" % rows["bad_zone"]["off_ms"])
check(all(r["held_off"] is True for r in rows.values()), "latch: output stayed off with no reset in every row")
check(rows["stream_swap"]["extra"].get("reset_refused_while_unverified") is True, "reset is refused while the scene is unverified")
check(all(r["recover_ms"] is not None for r in rows.values()), "every fault recovers on a deliberate reset")
check(mon.violations == 0 and mon.samples > 100, "invariant monitor: %d samples, %d violations" % (mon.samples, mon.violations))
check(st["report"]["passed"] is True, "report says PASS")

# ---------------------------------------------------------------------------------------------------------------
# 2. The harness FAILS a broken system (each bug must be caught)
# ---------------------------------------------------------------------------------------------------------------
st, _ = run_matrix(SimNode(bug={"auto_recover"}))
check(st["report"] and not st["report"]["passed"], "BUG gate re-energises by itself -> run FAILS")
check(any(r["held_off"] is False for r in st["rows"]), "  ...caught by the hold-off (latch) check")

st, _ = run_matrix(SimNode(hb_timeout=700))
r = {x["key"]: x for x in st["rows"]}
check(st["report"] and not st["report"]["passed"] and not r["vision_hang"]["passed"], "BUG slow watchdog (700 ms) -> hang row FAILS its budget")
check(any("budget" in n for n in r["vision_hang"]["notes"]), "  ...and says why")
check(not r["vision_crash"]["passed"], "  ...and the monitor fails the crash row (24 V on a stale heartbeat)")

st, _ = run_matrix(SimNode(bug={"hang_hook_does_nothing"}))
r = {x["key"]: x for x in st["rows"]}
check(r["vision_hang"]["off_ms"] is None and not r["vision_hang"]["passed"], "BUG fault hook does nothing -> 'fault not observed', row FAILS (no false pass)")

st, _ = run_matrix(SimNode(bug={"reset_while_learning"}))
r = {x["key"]: x for x in st["rows"]}
check(not r["stream_swap"]["passed"] and r["stream_swap"]["extra"].get("reset_refused_while_unverified") is False,
      "BUG reset accepted while the scene is unverified -> swap row FAILS")

st, mon = run_matrix(SimNode(bug={"stuck_output"}))
check(st["error"] is not None or (st["report"] and not st["report"]["passed"]), "BUG output stuck at 24 V -> run does not pass")
check(mon.violations > 0, "  ...and the independent monitor recorded violations (%d)" % mon.violations)

st, _ = run_matrix(SimNode(test_hooks=0))
check(st["error"] and "production build" in st["error"] and st["report"] is None, "production build: refuses to run, says why")

st, _ = run_matrix(SimNode(latch=False))
check(st["error"] is None and st["report"] and st["report"]["passed"],
      "latch found OFF on the node: the run switches it on first and then passes (%s)" % (st["error"] or "ok"))
st, _ = run_matrix(SimNode(latch=False, bug={"latch_stuck_off"}))
check(st["error"] and "latch" in st["error"] and st["report"] is None, "latch cannot be switched on: the run refuses instead of reporting a false result")

# ---------------------------------------------------------------------------------------------------------------
# 3. The invariant monitor on its own
# ---------------------------------------------------------------------------------------------------------------
def snap(**kw):
    t = {"ossd_mv": 24000, "state": 0, "fault_reason": 0, "latch_enabled": 1, "latched": 0, "heartbeat_age_ms": 20}
    t.update(kw)
    return t

m = verify.InvariantMonitor()
for t in (snap(), snap(ossd_mv=0, state=2, fault_reason=3, latched=1), snap(ossd_mv=0, state=1, fault_reason=2)):
    m.observe(t)
check(m.violations == 0, "monitor: running, faulted and halted snapshots are all consistent")
for bad, label in ((snap(state=2), "24 V while state is FAULT"), (snap(ossd_mv=0), "state RUN with 0 V"),
                   (snap(fault_reason=3), "24 V with a fault reason set"), (snap(latched=1), "24 V while latched"),
                   (snap(ossd_mv=12000), "output between 0 and 24 V")):
    m2 = verify.InvariantMonitor(); m2.observe(bad)
    check(m2.violations >= 1, "monitor flags: " + label)
m3 = verify.InvariantMonitor(); m3.observe(snap(heartbeat_age_ms=400)); m3.observe(snap())
check(m3.violations == 0, "monitor: one stale-heartbeat sample alone is not a violation (watchdog tick window)")
m3.observe(snap(heartbeat_age_ms=400)); m3.observe(snap(heartbeat_age_ms=450))
check(m3.violations == 1 and m3.summary()["last"]["code"] == "V5", "monitor: 24 V on a stale heartbeat for two samples is a violation")

# ---------------------------------------------------------------------------------------------------------------
# 4. Report text
# ---------------------------------------------------------------------------------------------------------------
st, mon = run_matrix(SimNode())
md = verify.report_markdown(st["report"])
check("| Vision worker crashes |" in md and "Result: **PASS**" in md and "violations" in md, "markdown report has the table, the verdict and the monitor line")
check("No run has completed" in verify.report_markdown(None), "markdown report before any run")

print("ALL VERIFY TESTS PASSED" if ok else "VERIFY TESTS FAILED")
sys.exit(0 if ok else 1)
