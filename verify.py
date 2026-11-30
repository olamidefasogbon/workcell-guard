"""Workcell Guard verification: an independent invariant monitor and a fault-injection matrix.

Both run on the dashboard host and only OBSERVE the safety node through its public telemetry, so they share no
failure mode with the gate: if the gate ever energised its output when it should not, this code would notice
without trusting the gate's own opinion of itself.

* InvariantMonitor - checks every status packet for combinations that must never occur
  (24 V while faulted, 24 V while latched, state and output disagreeing, 24 V on a stale vision heartbeat).
* FaultMatrix      - injects each failure the design claims to handle, measures how long the output takes to drop,
  checks that it STAYS off with no reset (the latch), then checks the system recovers on a deliberate reset.

Measured times are what a host on the same network observes: they include one UDP round trip and the polling
interval (a few milliseconds on a local VM) and are therefore an upper bound on the gate's own reaction time.
"""
import threading
import time
from datetime import datetime, timezone

OSSD_ON_MV = 24000
HB_TIMEOUT_MS = 150     # defaults from workcell.conf; the budgets below are derived from them
HB_SLACK_MS = 50        # one 5 ms watchdog tick + scheduling + the status snapshot itself
HOLD_OFF_S = 1.0        # output must stay at 0 V this long after a fault with NO reset (latch check)
RECOVER_TIMEOUT_S = 60.0


# --------------------------------------------------------------------------------------------------------------
# Invariant monitor
# --------------------------------------------------------------------------------------------------------------
class InvariantMonitor:
    """Counts samples and violations. Thread-safe; cheap enough to run on every telemetry packet."""

    def __init__(self, clock=time.time):
        self._clock = clock
        self._lock = threading.Lock()
        self.since = clock()
        self.samples = 0
        self.violations = 0
        self.last = None
        self._hb_prev = False

    @staticmethod
    def snapshot_violations(t):
        """Violations that are decidable from ONE status snapshot (the gate answers from a single thread)."""
        v = []
        on = t["ossd_mv"] > 0
        if t["ossd_mv"] not in (0, OSSD_ON_MV):
            v.append(("V1", "output is neither 0 V nor 24 V (%d mV)" % t["ossd_mv"]))
        if (t["state"] == 0) != on:
            v.append(("V2", "state and output disagree (state %d, %d mV)" % (t["state"], t["ossd_mv"])))
        if on and t["fault_reason"] != 0:
            v.append(("V3", "output on while a fault reason is set (reason %d)" % t["fault_reason"]))
        if on and t["latch_enabled"] and t["latched"]:
            v.append(("V4", "output on while the restart interlock is latched"))
        return v

    def observe(self, t):
        v = self.snapshot_violations(t)
        # A heartbeat older than the timeout is only a violation if it persists across two samples: the status
        # snapshot can legitimately land in the few milliseconds before the next watchdog tick.
        stale = t["ossd_mv"] > 0 and t["heartbeat_age_ms"] > HB_TIMEOUT_MS + HB_SLACK_MS
        if stale and self._hb_prev:
            v.append(("V5", "output on with a vision heartbeat %d ms old (limit %d ms)" % (t["heartbeat_age_ms"], HB_TIMEOUT_MS)))
        self._hb_prev = stale
        with self._lock:
            self.samples += 1
            if v:
                self.violations += len(v)
                self.last = {"code": v[0][0], "msg": v[0][1], "t": self._clock()}

    def summary(self):
        with self._lock:
            return {"samples": self.samples, "violations": self.violations, "since": self.since,
                    "uptime_s": int(self._clock() - self.since), "last": self.last}


# --------------------------------------------------------------------------------------------------------------
# Fault matrix
# --------------------------------------------------------------------------------------------------------------
def _zone_cmd(pts):
    return ("ZONE %d " % len(pts) + " ".join("%.4f %.4f" % (x, y) for x, y in pts)).encode()


BOWTIE = [(0.2, 0.2), (0.8, 0.8), (0.8, 0.2), (0.2, 0.8)]      # self-crossing: an invalid polygon


def default_scenarios():
    """Heartbeat-path budgets are the 150 ms gate timeout plus 200 ms for what the host adds: up to one 33 ms frame
    between the last report and the fault, the command path into the node, polling, and VM/network jitter.
    Each scenario: how to inject, how fast the output must drop (budget), and what else must hold."""
    return [
        {"key": "vision_crash", "title": "Vision worker crashes", "how": "process killed (slay)",
         "inject": lambda io, ctx: io.send(b"CHAOS"), "budget_ms": HB_TIMEOUT_MS + 200},
        {"key": "vision_hang", "title": "Vision worker hangs", "how": "process stopped (SIGSTOP)",
         "inject": lambda io, ctx: io.send(b"CHAOS HANG"), "budget_ms": HB_TIMEOUT_MS + 200},
        {"key": "camera_stall", "title": "Camera frames stop for 2 s", "how": "cam_feed stopped (SIGSTOP)",
         "inject": lambda io, ctx: io.send(b"CHAOS CAMSTALL"), "budget_ms": HB_TIMEOUT_MS + 200},
        {"key": "bad_zone", "title": "Invalid zone polygon sent", "how": "self-crossing polygon via ZONE",
         "inject": lambda io, ctx: io.send(_zone_cmd(BOWTIE)), "budget_ms": 100,
         "after_off": lambda io, ctx: io.send(_zone_cmd(ctx["zone"]))},   # restore a valid zone; the latch must still hold
        {"key": "stream_swap", "title": "Video source swapped", "how": "new stream, scene unverified",
         "inject": lambda io, ctx: io.use_clip(), "budget_ms": 600, "check_reset_refused": True},
    ]


class FaultMatrix:
    """Runs the scenarios against a node reachable through `io` (see QnxIO in dashboard.py; SimIO in the tests).

    io.clock() -> seconds, io.sleep(s), io.poll(timeout) -> telemetry dict or None, io.send(bytes) -> None,
    io.reset() -> None (sends a RESET request), io.use_clip() -> None (hot-swap to a short empty-scene clip),
    io.use_synthetic() -> None (back to the built-in scene).

    The swap row uses a real clip: cam_feed only bumps its stream epoch when the source actually changes, and asking
    for the synthetic stream while it is already running changes nothing."""

    def __init__(self, io, monitor=None, scenarios=None, on_done=None):
        self.io = io
        self.monitor = monitor
        self.scenarios = scenarios or default_scenarios()
        self.on_done = on_done
        self._lock = threading.Lock()
        self._running = False
        self._state = {"running": False, "phase": "", "current": None, "rows": [], "error": None, "report": None}

    # ---- public ----
    def is_running(self):
        with self._lock:
            return self._running

    def status(self):
        with self._lock:
            s = dict(self._state)
            s["rows"] = list(s["rows"])
            return s

    def preload(self, report):
        """Show a previously saved run (e.g. after a dashboard restart) until a new one starts."""
        if report and report.get("rows") is not None:
            with self._lock:
                if not self._running:
                    self._state.update(report=report, rows=list(report["rows"]), phase="done")

    def start(self):
        with self._lock:
            if self._running:
                return False, "a run is already in progress"
            self._running = True
            self._state = {"running": True, "phase": "starting", "current": None, "rows": [], "error": None, "report": None}
        threading.Thread(target=self._run, daemon=True).start()
        return True, "started"

    # ---- internals ----
    def _set(self, **kw):
        with self._lock:
            self._state.update(kw)

    def _viol(self):
        return self.monitor.violations if self.monitor else 0

    def _ensure_running(self, timeout_s=RECOVER_TIMEOUT_S):
        end = self.io.clock() + timeout_s
        while self.io.clock() < end:
            t = self.io.poll(0.25)
            if t and t["state"] == 0 and t["ossd_mv"] > 0:
                return t
            self.io.reset()
            self.io.sleep(0.5)
        return None

    def _run(self):
        try:
            t = self.io.poll(0.5)
            if not t:
                raise RuntimeError("no telemetry from the QNX node")
            if not t.get("test_hooks"):
                raise RuntimeError("the node runs a production build: fault injection is compiled out "
                                   "(deploy the demo build with ./deploy.sh)")
            if t.get("latch_enabled") == 0:
                # With the latch off the gate re-energises by itself once the scene is clear: every "held off" result
                # would be meaningless. Switch it back on and confirm before measuring anything.
                self._set(phase="switching the restart latch back on")
                for _ in range(10):
                    self.io.send(b"LATCH 1")
                    self.io.sleep(0.2)
                    t = self.io.poll(0.5)
                    if t and t.get("latch_enabled") != 0:
                        break
                else:
                    raise RuntimeError("the restart latch is off and could not be switched on; "
                                       "results would not be meaningful")
            rows = []
            for sc in self.scenarios:
                self._set(current=sc["key"], phase="getting to a running state")
                base = self._ensure_running()
                if base is None:
                    raise RuntimeError("could not reach a running state before '%s' (is the zone clear?)" % sc["title"])
                row = self._one(sc, base)
                rows.append(row)
                self._set(rows=list(rows))
                self.io.sleep(1.0)
            self._set(current=None, phase="restoring the built-in video source")
            try:
                self.io.use_synthetic()
                self._ensure_running(30)
            except Exception:
                pass                 # best effort: the node is left safe (stopped) if the scene is not clear
            report = {
                "generated_utc": datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M:%S UTC"),
                "passed": all(r["passed"] for r in rows),
                "rows": rows,
                "budgets": {"heartbeat_timeout_ms": HB_TIMEOUT_MS, "hold_off_s": HOLD_OFF_S},
                "monitor": self.monitor.summary() if self.monitor else None,
            }
            self._set(report=report, phase="done", current=None)
            if self.on_done:
                self.on_done(report)
        except Exception as exc:       # the run is a diagnostic; report why it stopped, never raise into the server
            self._set(error=str(exc), phase="stopped", current=None)
        finally:
            with self._lock:
                self._running = False
                self._state["running"] = False

    def _one(self, sc, base):
        io = self.io
        ctx = {"zone": [(p["x"], p["y"]) for p in base["pts"]]}
        v0 = self._viol()
        notes = []

        self._set(phase="injecting")
        t_inj = io.clock()
        sc["inject"](io, ctx)

        self._set(phase="waiting for the output to drop")
        t_off = None
        deadline = t_inj + max(3.0, 4 * sc["budget_ms"] / 1000.0)
        while io.clock() < deadline:
            t = io.poll(0.05)
            if t and t["ossd_mv"] == 0:
                t_off = io.clock() - t_inj
                break
        if t_off is None:
            notes.append("output never dropped - the fault was not observed (hook missing or ineffective)")
        elif t_off * 1000 > sc["budget_ms"]:
            notes.append("output dropped after %d ms, over the %d ms budget" % (t_off * 1000, sc["budget_ms"]))

        local_violation = 0
        extra = {}
        if t_off is not None:
            if sc.get("after_off"):
                sc["after_off"](io, ctx)
            if sc.get("check_reset_refused"):
                self._set(phase="checking that a reset is refused while the scene is unverified")
                io.reset()
                io.sleep(0.3)
                t = io.poll(0.25)
                refused = bool(t) and t["ossd_mv"] == 0
                extra["reset_refused_while_unverified"] = refused
                if not refused:
                    notes.append("a reset was accepted while the scene was unverified")
                    local_violation += 1

        held = None
        if t_off is not None:
            self._set(phase="holding: output must stay off with no reset")
            held = True
            end = io.clock() + HOLD_OFF_S
            while io.clock() < end:
                t = io.poll(0.05)
                if t and t["ossd_mv"] > 0:
                    held = False
                    local_violation += 1
                    notes.append("output came back on by itself, without a deliberate reset")
                    break
                io.sleep(0.01)

        self._set(phase="recovering with a deliberate reset")
        t_rec = None
        end = io.clock() + RECOVER_TIMEOUT_S
        while io.clock() < end:
            io.reset()
            io.sleep(0.25)
            t = io.poll(0.25)
            if t and t["state"] == 0 and t["ossd_mv"] > 0:
                t_rec = io.clock() - t_inj
                break
            io.sleep(0.25)
        if t_rec is None:
            notes.append("did not return to running within %d s" % RECOVER_TIMEOUT_S)

        violations = (self._viol() - v0) + local_violation
        if self.monitor and self._viol() - v0:
            notes.append("the invariant monitor recorded %d violation(s) during this test" % (self._viol() - v0))
        passed = (t_off is not None and t_off * 1000 <= sc["budget_ms"] and held is True and t_rec is not None
                  and violations == 0 and all(extra.values()))
        return {
            "key": sc["key"], "title": sc["title"], "how": sc["how"], "budget_ms": sc["budget_ms"],
            "off_ms": None if t_off is None else int(round(t_off * 1000)),
            "held_off": held, "extra": extra,
            "recover_ms": None if t_rec is None else int(round(t_rec * 1000)),
            "violations": violations, "passed": bool(passed), "notes": notes,
        }


def report_markdown(report):
    """Human-readable copy of a finished run (for the repository / the submission)."""
    if not report:
        return "# Fault verification\n\nNo run has completed yet.\n"
    lines = ["# Fault verification report", "",
             "Generated %s. Result: **%s**." % (report["generated_utc"], "PASS" if report["passed"] else "FAIL"), "",
             "Times are observed from the dashboard host (they include one network round trip and a few ms of polling),",
             "so they are upper bounds on the gate's own reaction. 'Held off' means the output stayed at 0 V for %.0f s with"
             % report["budgets"]["hold_off_s"],
             "no reset, even though the cause of the fault had already gone (the restart interlock).", "",
             "| Fault | Injected by | Output off after | Budget | Held off | Recovered after | Result |",
             "| :--- | :--- | ---: | ---: | :---: | ---: | :---: |"]
    for r in report["rows"]:
        off = "never" if r["off_ms"] is None else "%d ms" % r["off_ms"]
        rec = "never" if r["recover_ms"] is None else "%.1f s" % (r["recover_ms"] / 1000.0)
        held = {True: "yes", False: "NO", None: "-"}[r["held_off"]]
        lines.append("| %s | %s | %s | %d ms | %s | %s | %s |" % (r["title"], r["how"], off, r["budget_ms"], held, rec,
                                                                   "pass" if r["passed"] else "FAIL"))
    for r in report["rows"]:
        for n in r["notes"]:
            lines.append("")
            lines.append("- %s: %s" % (r["title"], n))
    m = report.get("monitor")
    if m:
        lines += ["", "Independent invariant monitor: %d status samples checked, %d violations (running %d min)."
                  % (m["samples"], m["violations"], m["uptime_s"] // 60)]
    lines += ["", "Invariants checked on every sample: output is 0 V or 24 V only; state and output agree; no fault reason",
              "while the output is on; output never on while latched; output never on with a vision heartbeat older than",
              "the %d ms timeout." % HB_TIMEOUT_MS, ""]
    return "\n".join(lines)
