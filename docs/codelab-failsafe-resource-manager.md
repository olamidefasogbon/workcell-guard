# Build a fail-safe device on QNX 8.0: a resource manager with a pulse-driven watchdog

*Written during the hackathon submission period for the QNX Global Hackathon. Project: Workcell Guard (MIT license, see `LICENSE`). All paths below are relative to the repository root.*

## Overview

QNX Neutrino exposes devices as resource managers: ordinary user-space processes that register a name in the path space (for example `/dev/safety_gate`) and answer `open`, `read`, `write` and `devctl` calls that arrive as messages. In this codelab you will read and rebuild the core of one such device, a **safety gate**, and learn the QNX pieces it relies on:

- `resmgr_attach` and the `iofunc` helpers to create `/dev/<name>` and handle `write()`, `read()` and `devctl()`;
- a periodic **timer that delivers a pulse** (`SIGEV_PULSE_INIT`) into the *same* dispatch loop that serves client requests, so a watchdog needs no extra thread and no locks;
- `SCHED_FIFO` priorities that keep the gate ahead of everything it supervises;
- a small **supervisor** that respawns a crashed or hung worker;
- a POSIX shared-memory **seqlock** that carries camera frames to a consumer without blocking the producer.

The example is a virtual light curtain: a camera process and a vision worker watch a danger zone, and the gate decides whether a simulated 24 V safety output may be energised. The design rule is the point of the exercise: **the output is on only while fresh, valid evidence says it is safe, and anything else turns it off.**

> **Scope and honesty.** The safety output in this project is *simulated* (a value reported over `devctl`, not a relay). Vision is a single channel with no diagnostic coverage. The project is not certified to any safety standard and makes no such claim. The codelab teaches the QNX mechanisms and the fail-safe structure; it is not a safety-certification guide.

## What you'll build

```
 cam_feed (prio 15) --shared memory seqlock--> vision_worker (prio 10)
                                                    |  write(vision_report_t)
                                                    v
                                         /dev/safety_gate (prio 25)  <-- 5 ms timer pulse (watchdog)
                                                    ^
 supervisor (prio 20) -- devctl(GET_STATUS) ---------+   respawns vision_worker
```

By the end you will have run the five processes on a QNX 8.0 target, read the gate's state with `cat` and with `devctl`, watched the watchdog cut the output when the vision worker dies, and run the gate's decision logic as a plain host program with no QNX installed.

## Prerequisites

- **QNX Software Development Platform (SDP) 8.0.** Free access: <https://qnx.software/en/developers/get-started/qnx-everywhere>.
- A **QNX 8.0 x86_64 target**: a virtual machine or a QEMU image you can `ssh` and `scp` to as a user that is allowed to set real-time priorities (the examples use `root`).
- A **host** with the SDP installed and `qcc` available. On the host, source the SDP environment script first (it sets `QNX_HOST` and `QNX_TARGET`).
- Basic C and POSIX. No prior QNX experience is assumed.
- Optional: a host C compiler (`cc`) and `make`, for the hardware-free tests.

Get the code (use the URL of this repository) and enter it:

```sh
git clone <this-repository-url> workcell-guard
cd workcell-guard
```

## Step 1: Split the decision logic from the QNX plumbing

**Goal:** keep every safety decision in portable C so it can be unit tested anywhere, and keep the QNX-specific file thin.

`safety_gate.c` says so at the top (lines 23-24):

```c
// All arbitration decisions live in safety_logic.h (unit tested on a host).
// This file only adapts them to the QNX resource-manager / timer-pulse APIs.
```

`safety_logic.h` has no QNX headers, no I/O and no allocation (its header comment, lines 1-12, lists the design rules). The state machine is a plain struct (`gate_t`, lines 121-138) and a handful of functions: `gate_init`, `gate_on_report`, `gate_on_tick`, `gate_request_reset`, `gate_set_zone`, `gate_set_latch`. The resource manager only translates: a `write()` becomes `gate_on_report`, a timer pulse becomes `gate_on_tick`, a `devctl` reset becomes `gate_request_reset`.

**Check:** the logic header must compile without QNX.

```sh
grep -n "sys/neutrino\|sys/dispatch\|sys/iofunc" safety_logic.h || echo "no QNX headers in safety_logic.h"
```

Expected: `no QNX headers in safety_logic.h`.

## Step 2: Define the contract between processes

**Goal:** fix the message formats and `devctl` commands in one shared header.

`safety_protocol.h` defines what vision sends to the gate (`vision_report_t`, lines 52-66), what a status query returns (`safety_status_t`, lines 69-94), and the `devctl` commands (lines 108-114, only compiled on QNX because the macros need `<devctl.h>`):

```c
#ifdef __QNX__
// Native QNX devctl commands for /dev/safety_gate
#define DCMD_SAFETY_GET_STATUS __DIOF(_DCMD_MISC, 1, safety_status_t)
#define DCMD_SAFETY_SET_ZONE   __DIOT(_DCMD_MISC, 2, safety_zone_t)
#define DCMD_SAFETY_RESET      __DION(_DCMD_MISC, 3)
#define DCMD_SAFETY_SET_LATCH  __DIOT(_DCMD_MISC, 4, int32_t)
#endif
```

The macro family tells the framework the data direction: `__DIOF` returns data *from* the resource manager, `__DIOT` sends data *to* it, and `__DION` carries no data.

**Check:**

```sh
grep -n "DCMD_SAFETY" safety_protocol.h
```

Expected: four `#define DCMD_SAFETY_...` lines.

## Step 3: Create the device with `resmgr_attach`

**Goal:** register `/dev/safety_gate` and connect your handlers to it.

In `safety_gate.c` `main()` (lines 248-271):

```c
    dispatch_t *dpp = dispatch_create();
    if (!dpp) { perror("dispatch_create"); return EXIT_FAILURE; }

    resmgr_attr_t resmgr_attr;
    memset(&resmgr_attr, 0, sizeof(resmgr_attr));
    resmgr_attr.nparts_max = 1;
    resmgr_attr.msg_max_size = 2048;

    resmgr_connect_funcs_t connect_funcs;
    resmgr_io_funcs_t io_funcs;
    iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &connect_funcs, _RESMGR_IO_NFUNCS, &io_funcs);
    io_funcs.write  = io_write;
    io_funcs.read   = io_read;
    io_funcs.devctl = io_devctl;

    // Owner-only: reports, resets and zone changes are privileged operations.
    iofunc_attr_t attr;
    iofunc_attr_init(&attr, S_IFNAM | 0600, NULL, NULL);

    if (resmgr_attach(dpp, &resmgr_attr, cfg.device_path, _FTYPE_ANY, 0,
                      &connect_funcs, &io_funcs, &attr) == -1) {
        perror("resmgr_attach");
        return EXIT_FAILURE;
    }
```

What each piece does:

- `dispatch_create` makes the dispatch structure that owns the channel messages arrive on.
- `iofunc_func_init` fills the connect and I/O function tables with QNX's default handlers. You then override only the three you care about: `write`, `read`, `devctl`. Everything else (`open`, `close`, `stat`, ...) keeps working with default behaviour.
- `iofunc_attr_init(..., S_IFNAM | 0600, ...)` sets the device's attributes. Mode `0600` means only the owner can open it, which is deliberate: reports, resets and zone changes are privileged operations.
- `resmgr_attach` publishes the name. The name comes from the config file (`device_path=/dev/safety_gate` in `workcell.conf`).

The two lines at the very top of `safety_gate.c` (lines 1-4) predeclare `struct _iofunc_attr` and `struct _iofunc_ocb` and define `RESMGR_HANDLE_T` and `RESMGR_OCB_T` so the handler signatures use the `iofunc` attribute and open-control-block types.

**Build and start the gate** (details of building are in Step 11; this is the short version):

```sh
qcc -V gcc_ntox86_64 -Wall -Wextra -O2 -o safety_gate safety_gate.c -lm
scp -O safety_gate workcell.conf root@<target-ip>:/tmp/
ssh root@<target-ip> 'cd /tmp && on -d ./safety_gate -c workcell.conf > /tmp/gate.log 2>&1; sleep 1; cat /tmp/gate.log; ls -l /dev/safety_gate'
```

**Check:** expected log (the first line is exactly what the code prints at lines 297-300; the second is the `BOOT` line):

```
[/dev/safety_gate] Online | Prio 25 | Tick 5ms | Heartbeat 150ms | MaxFrameAge 100ms | ResetClear 15 | Latch=1 | hooks=1
[BOOT] WATCHDOG_FAULT | reason=power-up interlock | OSSD 0V_CUTOFF | trips=0
```

`hooks=1` appears because the demo build defines `WORKCELL_TEST_HOOKS`; a production build prints `hooks=0`. `ls -l` should show `/dev/safety_gate` with owner-only permissions (`rw-------`).

Note the second line: **the gate comes up with the output off.** That is the first fail-safe rule (see "Make it fail-safe" below).

## Step 4: Handle `write()`: the vision report

**Goal:** accept a fixed-size report from the vision worker and treat anything malformed as a fault.

`io_write` (lines 88-112):

```c
static int io_write(resmgr_context_t *ctp, io_write_t *msg, RESMGR_OCB_T *ocb) {
    int status = iofunc_write_verify(ctp, msg, ocb, NULL);
    if (status != EOK) return status;
    if ((msg->i.xtype & _IO_XTYPE_MASK) != _IO_XTYPE_NONE) return ENOSYS;

    size_t nbytes = _IO_WRITE_GET_NBYTES(msg);
    if (nbytes != sizeof(vision_report_t)) {
        // A malformed report is a fault, not something to ignore.
        gate_enter_fault(&gate, STATE_WATCHDOG_FAULT, FAULT_BAD_REPORT, 0);
        log_state("BAD REPORT");
        return EINVAL;
    }

    vision_report_t report;
    if (resmgr_msgget(ctp, &report, sizeof(report), sizeof(msg->i)) == -1) return errno;

    if (gate_on_report(&gate, &report, now_ns())) {
        printf("Frame #%u | latency %llu us | dist %.1fpx\n", report.frame_id,
               (unsigned long long)gate.last_latency_us, report.min_zone_distance_px);
        log_state("STATE CHANGE");
    }

    _IO_SET_WRITE_NBYTES(ctp, nbytes);
    return _RESMGR_NPARTS(0);
}
```

Points to notice:

- `iofunc_write_verify` checks that the client opened the device for writing. Always call the matching `iofunc_*_verify` first.
- `resmgr_msgget` copies the payload out of the client's message after the `write` header (`sizeof(msg->i)` is the offset). The size check *before* the copy means a short or oversized write never reaches the logic.
- A malformed write is not ignored. It drives the gate to its fault state.
- The handler returns `_RESMGR_NPARTS(0)` after `_IO_SET_WRITE_NBYTES`: the reply carries the byte count and no data parts.

**Check:** a deliberately malformed write (3 bytes instead of `sizeof(vision_report_t)`):

```sh
ssh root@<target-ip> "printf 'hi!' > /dev/safety_gate; tail -n 2 /tmp/gate.log"
```

Expected: the shell reports a write error (the handler returned `EINVAL`), and the log gains a line like

```
[BAD REPORT] WATCHDOG_FAULT | reason=power-up interlock | OSSD 0V_CUTOFF | trips=0
```

The reason still says `power-up interlock` because a fault never downgrades or replaces an existing, equal-severity fault reason (`gate_enter_fault`, `safety_logic.h` lines 145-159). You will see a different reason once the gate is running.

## Step 5: Handle `read()`: a human-readable status line

**Goal:** make `cat /dev/safety_gate` print the state. This is for people; programs use `devctl` (next step).

`io_read` (lines 114-136) builds one line with `snprintf` into a static buffer, points an `iov` at it, and returns it. The part that matters:

```c
    if (ocb->offset > 0) return _RESMGR_NPARTS(0);
    ...
    SETIOV(ctp->iov, reply_buf, len);
    _IO_SET_READ_NBYTES(ctp, len);
    ocb->offset += len;
    return _RESMGR_NPARTS(1);
```

`ocb->offset` is per open file. After the first read it is non-zero, so the second read returns 0 bytes (end of file) and `cat` terminates.

**Check:**

```sh
ssh root@<target-ip> 'cat /dev/safety_gate'
```

Expected, on a freshly started gate with no vision process running (the format comes from the `snprintf` at lines 121-125):

```
state=WATCHDOG_FAULT|reason=power-up interlock|ossd_mv=0|latched=1|trips=0|frame=0|latency_us=0|dist_px=999.0
```

## Step 6: Handle `devctl()`: the programmatic interface

**Goal:** give other processes a typed request/reply channel to the gate.

`io_devctl` (lines 138-216) first calls `iofunc_devctl_default`, which handles the standard device controls; only if it returns `_RESMGR_DEFAULT` does the code look at the command:

```c
static int io_devctl(resmgr_context_t *ctp, io_devctl_t *msg, RESMGR_OCB_T *ocb) {
    int status = iofunc_devctl_default(ctp, msg, ocb);
    if (status != _RESMGR_DEFAULT) return status;

    switch (msg->i.dcmd) {
        case DCMD_SAFETY_GET_STATUS: {
            uint64_t now = now_ns();
            safety_status_t *st = (safety_status_t *)_DEVCTL_DATA(msg->o);
            memset(st, 0, sizeof(*st));
            st->state                = (int32_t)gate.state;
            ...
            st->heartbeat_age_ms     = heartbeat_age_ms(now);
            st->test_hooks           = WORKCELL_HOOKS_ENABLED;
            msg->o.ret_val = 0;
            return _RESMGR_PTR(ctp, &msg->o, sizeof(msg->o) + sizeof(safety_status_t));
        }
```

(`...` marks lines omitted here; the full list of fields is at lines 147-169.) A command that *returns* data fills `_DEVCTL_DATA(msg->o)` and replies with `_RESMGR_PTR(ctp, &msg->o, sizeof(msg->o) + <payload size>)`. A command that only changes state replies with `sizeof(msg->o)`. The reset command shows the pattern for a refusal (lines 189-197):

```c
        case DCMD_SAFETY_RESET: {
            int r = gate_request_reset(&gate, now_ns());
            printf("[DEVCTL] Reset %s\n", reset_str(r));
            fflush(stdout);
            if (r != RESET_OK) return EBUSY;
            log_state("RESET");
            msg->o.ret_val = 0;
            return _RESMGR_PTR(ctp, &msg->o, sizeof(msg->o));
        }
```

The gate decides. A refused reset returns `EBUSY` to the caller and changes nothing except a refusal counter.

### The client side

`supervisor.c` already contains a real client (lines 112-116):

```c
                if (gate_fd < 0) gate_fd = open(cfg.device_path, O_RDONLY);
                safety_status_t st;
                int dc = gate_fd >= 0 ? devctl(gate_fd, DCMD_SAFETY_GET_STATUS, &st, sizeof(st), NULL) : -1;
                if (gate_fd >= 0 && dc != 0) { close(gate_fd); gate_fd = -1; }   // gate restarted: reopen next pass
                if (dc == 0 && st.heartbeat_age_ms > (uint32_t)cfg.hang_kill_ms) {
```

Note the pattern: if the call fails, close the descriptor and reopen it next time, so a restarted gate is picked up again.

For experiments, here is a small client. **This is an illustrative skeleton**, not a file in the repository; it uses only calls that appear in the repo (`open`, `devctl`, the `DCMD_*` macros). Save it as `gatectl.c` next to the repo headers:

```c
// illustrative: gatectl.c - read the gate status, or request a reset
#include <devctl.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include "safety_protocol.h"

int main(int argc, char **argv) {
    int fd = open("/dev/safety_gate", O_RDWR);
    if (fd < 0) { perror("open /dev/safety_gate"); return 1; }

    if (argc > 1 && strcmp(argv[1], "reset") == 0) {
        int rc = devctl(fd, DCMD_SAFETY_RESET, NULL, 0, NULL);
        printf("reset: %s\n", rc == 0 ? "accepted" : "refused");
    }

    safety_status_t st;
    int rc = devctl(fd, DCMD_SAFETY_GET_STATUS, &st, sizeof(st), NULL);
    if (rc != 0) { fprintf(stderr, "GET_STATUS failed: %d\n", rc); return 1; }
    printf("state=%d ossd_mv=%u fault_reason=%d reset_ready=%d heartbeat_age_ms=%u\n",
           st.state, st.ossd_mv, st.fault_reason, st.reset_ready, st.heartbeat_age_ms);
    close(fd);
    return 0;
}
```

`state` is the `gate_state_t` value: `0` = `SAFE_RUN`, `1` = `INTRUSION_HALT`, `2` = `WATCHDOG_FAULT` (`safety_protocol.h`, lines 15-19).

**Check:**

```sh
qcc -V gcc_ntox86_64 -Wall -O2 -o gatectl gatectl.c
scp -O gatectl root@<target-ip>:/tmp/
ssh root@<target-ip> '/tmp/gatectl'
```

Expected on the freshly started gate: `state=2`, `ossd_mv=0`, `reset_ready=0`, and `heartbeat_age_ms=4294967295` (the value for "no valid report has ever arrived", `heartbeat_age_ms` in `safety_gate.c` lines 70-74).

## Step 7: Drive a watchdog from a timer pulse

**Goal:** check the heartbeat every few milliseconds *inside the same loop* that serves clients, with no second thread.

A **pulse** is a small, fixed-size, non-blocking message. A timer can be told to deliver a pulse instead of a signal. `main()` (lines 273-295) wires this up:

```c
    int pulse_code = pulse_attach(dpp, MSG_FLAG_ALLOC_PULSE, 0, watchdog_pulse_cb, NULL);
    if (pulse_code == -1) { perror("pulse_attach"); return EXIT_FAILURE; }
    int coid = message_connect(dpp, MSG_FLAG_SIDE_CHANNEL);
    if (coid == -1) { perror("message_connect"); return EXIT_FAILURE; }

    struct sigevent sev;
    SIGEV_PULSE_INIT(&sev, coid, cfg.prio_gate, pulse_code, 0);

    timer_t timer_id;
    if (timer_create(CLOCK_MONOTONIC, &sev, &timer_id) == -1) {
        perror("timer_create");
        return EXIT_FAILURE;
    }

    long tick_ns = (long)cfg.watchdog_tick_ms * 1000000L;
    struct itimerspec its = {
        .it_value    = { .tv_sec = tick_ns / 1000000000L, .tv_nsec = tick_ns % 1000000000L },
        .it_interval = { .tv_sec = tick_ns / 1000000000L, .tv_nsec = tick_ns % 1000000000L }
    };
    if (timer_settime(timer_id, 0, &its, NULL) == -1) {
        perror("timer_settime");
        return EXIT_FAILURE;
    }
```

Reading it top to bottom:

1. `pulse_attach` registers `watchdog_pulse_cb` for a pulse code. With `MSG_FLAG_ALLOC_PULSE` the library picks the code and returns it.
2. `message_connect(dpp, MSG_FLAG_SIDE_CHANNEL)` gives the process a connection ID (`coid`) to its *own* dispatch channel, so something can send it messages.
3. `SIGEV_PULSE_INIT` builds a `sigevent` that says "deliver a pulse with this code, at this priority, on this connection". The pulse priority is the gate's own priority.
4. `timer_create` + `timer_settime` start a periodic timer. The period is `watchdog_tick_ms` from the config (5 ms in `workcell.conf`).

When the timer fires, the pulse arrives on the dispatch channel and the callback runs (lines 82-86):

```c
static int watchdog_pulse_cb(message_context_t *ctp, int code, unsigned flags, void *handle) {
    (void)ctp; (void)code; (void)flags; (void)handle;
    if (gate_on_tick(&gate, now_ns())) log_state("WATCHDOG TRIP");
    return 0;
}
```

The loop that serves *everything* (lines 302-308):

```c
    dispatch_context_t *ctp = dispatch_context_alloc(dpp);
    if (!ctp) { perror("dispatch_context_alloc"); return EXIT_FAILURE; }
    while (1) {
        ctp = dispatch_block(ctp);
        if (!ctp) { perror("dispatch_block"); return EXIT_FAILURE; }
        dispatch_handler(ctp);
    }
```

### Why this removes locking

`safety_gate.c` creates no threads (there is no `pthread` or thread pool in the file). `dispatch_block` waits for the next message or pulse, and `dispatch_handler` runs exactly one handler for it, to completion, before the loop goes round again. So `io_write`, `io_devctl`, `io_read` and `watchdog_pulse_cb` never run at the same time, and the single global `gate_t` can be read and modified without a mutex. A tick cannot interleave with a half-finished report. This also makes the logic easy to test: the host tests call the same functions one after another.

The trade-off is that a handler must be short and must never block. Every handler here only touches memory and prints a line.

**Check:** the timer is armed if the process started (the `Online` line above is printed *after* `timer_settime` succeeds, line 297). To see the watchdog act, continue to Step 10.

## Make it fail-safe

Three rules produce the behaviour. Each is a few lines in `safety_logic.h`.

### Rule 1: boot de-energised

The output is on only in `STATE_SAFE_RUN` (lines 140-142):

```c
static inline uint32_t gate_ossd_mv(const gate_t *g) {
    return g->state == STATE_SAFE_RUN ? OSSD_ON_MV : 0U;
}
```

and `gate_init` starts in a fault (lines 162-179):

```c
    g->state             = STATE_WATCHDOG_FAULT;      // startup interlock: output OFF until reset
    g->reason            = FAULT_POWER_UP;
    g->latch_enabled     = 1;
    g->latched           = 1;
```

Nothing a vision process says can energise the output until a deliberate reset is accepted.

### Rule 2: the absence of evidence is a fault

`gate_on_tick` (lines 223-231) runs on every pulse:

```c
static inline int gate_on_tick(gate_t *g, uint64_t now_ns) {
    uint64_t timeout_ns = (uint64_t)g->p.heartbeat_timeout_ms * 1000000ULL;
    uint64_t age = gate_heartbeat_age_ns(g, now_ns);
    if (age > timeout_ns && g->state != STATE_WATCHDOG_FAULT) {
        gate_enter_fault(g, STATE_WATCHDOG_FAULT, FAULT_HEARTBEAT_LOST, age / 1000ULL);
        return 1;
    }
    return 0;
}
```

If no *valid* report has refreshed the heartbeat for `heartbeat_timeout_ms` (150 ms in `workcell.conf`), the gate faults. Equally important: bad evidence is not a heartbeat. In `gate_on_report` (lines 249-254) a stale frame is rejected *without* refreshing the heartbeat:

```c
    if (latency_us > (uint64_t)g->p.max_frame_age_ms * 1000ULL) {
        // A stale frame is not a heartbeat: do NOT refresh last_heartbeat_ns.
        g->last_latency_us = latency_us;
        gate_enter_fault(g, STATE_WATCHDOG_FAULT, FAULT_STALE_FRAME, latency_us);
        return g->state != before;
    }
```

Malformed reports (`gate_report_is_sane`, lines 185-192), reports with a capture time in the future, and an invalid polygon are faults for the same reason: invalid input is never guessed around.

### Rule 3: latch until a deliberate, verified reset

A fault stays until `gate_request_reset` accepts. It refuses unless a heartbeat is fresh, the polygon is valid, there is no hazard, the background is verified, vision is evaluating the polygon the gate holds, and enough *consecutive* clear frames have been seen (`gate_reset_check`, lines 195-205):

```c
static inline int gate_reset_check(const gate_t *g, uint64_t now_ns) {
    uint64_t timeout_ns = (uint64_t)g->p.heartbeat_timeout_ms * 1000000ULL;
    if (!g->seen_report || gate_heartbeat_age_ns(g, now_ns) > timeout_ns) return RESET_REFUSED_NO_HEARTBEAT;
    if (zone_validate(&g->zone) != ZONE_OK) return RESET_REFUSED_ZONE;
    if (g->last_report.intrusion_detected) return RESET_REFUSED_HAZARD;
    if (!g->last_report.baseline_valid) return RESET_REFUSED_SETTLING;
    // The newest report must have been evaluated against the polygon the gate holds now.
    if (!zone_equal(&g->last_report.active_zone, &g->zone)) return RESET_REFUSED_SETTLING;
    if (g->clear_streak < g->p.reset_clear_frames) return RESET_REFUSED_SETTLING;
    return RESET_OK;
}
```

Severity also never goes down by itself. `gate_enter_fault` (lines 145-159) only raises the state, and sets `latched` when latching is enabled. Because of this, a crashed and respawned worker cannot silently bring the output back; the host test `test_watchdog` (`tests/test_gate.c`, lines 141-144) asserts exactly that:

```c
    T = last + 500 * MS;           // worker respawns and reports clear frames
    feed(&g, 0, 50);
    CHECK(g.state == STATE_WATCHDOG_FAULT && gate_ossd_mv(&g) == 0, "respawned vision alone must not re-energise");
    CHECK(gate_request_reset(&g, T) == RESET_OK, "operator reset works once vision is healthy");
```

Latching can be switched off only in a test build (`gate_set_latch`, lines 308-313, returns `EPERM` otherwise; production builds also refuse `latch_faults=0` in the config).

## Step 8: Run under `SCHED_FIFO` priorities

**Goal:** make sure the gate and its supervisor are never starved by the processes they watch.

The gate refuses to run without a real-time priority (`safety_gate.c`, lines 227-235):

```c
    // Priority isolation is a safety requirement of this process: no RT priority, no service.
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = cfg.prio_gate;
    if (sched_setscheduler(0, SCHED_FIFO, &sp) != 0) {
        perror("sched_setscheduler(SCHED_FIFO) - refusing to run without real-time priority");
        return EXIT_FAILURE;
    }
    if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) perror("mlockall (continuing)");
```

`mlockall` pins the process's memory so a page fault cannot delay a handler. The priorities come from `workcell.conf`, and the config loader rejects any ordering that breaks the isolation (`config_loader.h`, lines 197-201):

```c
    int p[5] = { c->prio_gate, c->prio_supervisor, c->prio_camera, c->prio_vision, c->prio_telemetry };
    for (int i = 0; i < 5; i++) if (p[i] < 1 || p[i] > 255) CFG_FAIL("priorities must be in 1..255");
    for (int i = 0; i < 4; i++)
        if (p[i] <= p[i + 1])
            CFG_FAIL("priority isolation violated: need prio_gate > prio_supervisor > prio_camera > prio_vision > prio_telemetry");
```

The values in the shipped config: gate 25, supervisor 20, camera 15, vision 10, telemetry 5.

**Check** (after starting the full stack in Step 11):

```sh
ssh root@<target-ip> "pidin | grep -E 'safety_gate|cam_feed|vision_worker|supervisor|telemetry_bridge'"
```

Expected (process IDs differ; the priority column carries the `f` for FIFO):

```
18165784   1 ./safety_gate                 25f RECEIVE        1
18173977   1 ./cam_feed                    15f NANOSLEEP
18190362   1 ./supervisor                  20f NANOSLEEP
18198555   1 ./telemetry_bridge             5f REPLY          188432
18198557   1 a/home/qnxuser/vision_worker  10f NANOSLEEP
```

The gate shows `RECEIVE`: it is blocked in `dispatch_block`, waiting for its next message or pulse.

## Step 9: Supervise the worker

**Goal:** restart a crashed or hung `vision_worker`, without letting the supervisor touch safety state.

`supervisor.c` says its own rule in a comment (lines 20-22): the supervisor restarts the worker and never touches the safety state; while the worker is down the gate's watchdog holds the output off, and the latch means a recovered worker cannot re-energise it.

Three things make it dependable.

**It out-ranks what it supervises** (lines 54-61): it sets `SCHED_FIFO` at `prio_supervisor` and refuses to run without it.

**It spawns and waits** (lines 90-92, 105-108):

```c
    while (!stop_requested) {
        pid_t pid = 0;
        int rc = posix_spawn(&pid, worker_bin, NULL, NULL, child_argv, environ);
        ...
        while (!exited && !stop_requested) {
            pid_t w = waitpid(pid, &status, WNOHANG);
            if (w == pid) { exited = 1; break; }
```

**It detects a hang, not only a crash** (lines 110-124). A worker that is alive but silent is killed when the *gate* reports that no valid report has arrived for `hang_kill_ms`:

```c
                if (dc == 0 && st.heartbeat_age_ms > (uint32_t)cfg.hang_kill_ms) {
                    fprintf(stderr, "[supervisor] worker PID %d silent for %u ms - killing\n", (int)pid, st.heartbeat_age_ms);
                    kill(pid, SIGKILL);
                    waitpid(pid, &status, 0);
```

**It backs off in a crash loop** (lines 134-146): a worker that lived at least 5 s resets the delay to the base value; a worker that died sooner doubles the delay up to `respawn_backoff_max_ms`.

**Check:** kill the worker and read the supervisor log.

```sh
ssh root@<target-ip> 'slay vision_worker; sleep 1; tail -n 4 /tmp/sup.log'
```

Expected: a line of the form `[supervisor] Worker PID <n> exited after <ms> ms. Respawning in 250 ms...` followed by `[supervisor] Spawned worker PID <m> (restart #1)`.

## Step 10: Watch the watchdog cut the output

**Goal:** see rules 2 and 3 on a running system.

With the whole stack running (Step 11), the gate is stopped at boot. Wait until the vision worker has finished learning the background (about a second or more with the synthetic camera; the gate reports `FAULT_BASELINE` until then), then request a reset with the client from Step 6:

```sh
ssh root@<target-ip> '/tmp/gatectl reset'
```

Expected once vision is healthy: `reset: accepted` and a status line with `state=0 ossd_mv=24000`. If it prints `reset: refused`, run `/tmp/gatectl` and look at `reset_ready` and `heartbeat_age_ms`; the refusal reason is also printed in `/tmp/gate.log` as `[DEVCTL] Reset refused: ...`.

Now remove the evidence. Stop the supervisor first so the worker is not respawned, then kill the worker:

```sh
ssh root@<target-ip> 'slay supervisor; slay vision_worker; sleep 1; /tmp/gatectl; tail -n 3 /tmp/gate.log'
```

Expected: about 150 ms after the worker died, the gate logs

```
[WATCHDOG TRIP] WATCHDOG_FAULT | reason=heartbeat lost | OSSD 0V_CUTOFF | trips=1
```

(the trip counter reflects the number of trips since the gate started), and `gatectl` shows `state=2 ossd_mv=0 fault_reason=3`. Restart the supervisor and the worker comes back, but `ossd_mv` stays `0` until you run `gatectl reset` again and the gate accepts it.

## Step 11: Share camera frames with a seqlock

**Goal:** move 320x240 frames from a producer to a consumer at 30 fps without either one blocking the other.

The shared layout is in `safety_protocol.h` (lines 96-106):

```c
typedef struct {
    volatile uint32_t write_seq;      // odd = write in progress
    uint32_t width;
    uint32_t height;
    uint32_t frame_id;
    uint32_t stream_epoch;            // bumped by cam_feed on every stream swap
    uint32_t reserved;
    uint64_t capture_timestamp_ns;
    uint8_t  pixels[MAX_FRAME_PIXELS];
} shm_camera_t;
```

The producer (`cam_feed.c`) creates the object owner-only and maps it (lines 203-212):

```c
    shm_unlink(cfg.shm_name);
    int shm_fd = shm_open(cfg.shm_name, O_CREAT | O_RDWR | O_EXCL, 0600);
    if (shm_fd < 0) { perror("shm_open"); return EXIT_FAILURE; }
    if (ftruncate(shm_fd, sizeof(shm_camera_t)) == -1) { perror("ftruncate"); return EXIT_FAILURE; }

    shm_camera_t *cam = (shm_camera_t *)mmap(NULL, sizeof(shm_camera_t),
                                             PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0);
```

and brackets every frame with an odd and an even sequence number (lines 235-237 and 271-272):

```c
        seq++;
        __atomic_store_n(&cam->write_seq, seq, __ATOMIC_RELAXED);   // odd = write in progress
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        ...                                   // write width, height, frame_id, timestamp, pixels
        seq++;
        __atomic_store_n(&cam->write_seq, seq, __ATOMIC_RELEASE);   // even = consistent frame ready
```

The consumer (`vision_worker.c`) maps the same object **read-only** (lines 46-50) and reads optimistically (lines 78-79 and 91-106):

```c
        uint32_t seq1 = __atomic_load_n(&cam->write_seq, __ATOMIC_ACQUIRE);
        if ((seq1 & 1U) || seq1 == 0 || seq1 == last_seq) {
            ...                               // no new frame (see the stall rule below)
        }

        // Seqlock read: everything is copied inside the sequence window and re-validated afterwards.
        uint32_t w     = cam->width;
        ...
        memcpy(frame, (const void *)cam->pixels, (size_t)w * h);
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        uint32_t seq2 = __atomic_load_n(&cam->write_seq, __ATOMIC_ACQUIRE);
        if (seq1 != seq2) continue;     // torn read: discard, never process
```

The rule: read the sequence number; if it is odd, a write is in progress. Copy the data. Read the sequence number again; if it changed, the copy may be torn, so throw it away. The producer never waits for readers, and a reader never uses a torn frame. The dimensions are validated *before* the copy (lines 97-100), so a corrupt header cannot cause an overrun.

**A stalled camera must not look like a quiet scene.** If no new frame arrives for `frame_stall_exit_ms`, the worker exits (lines 80-86) so the supervisor restarts it with a fresh mapping. While it is down the gate's heartbeat lapses, and the output goes off.

**Check:**

```sh
ssh root@<target-ip> 'ls -l /dev/shmem/workcell_cam'
```

Expected: the object exists with owner-only permissions while `cam_feed` is running. (`/dev/shmem` is where QNX exposes POSIX shared-memory objects.)

## Step 12: Build and deploy

**Goal:** build all five processes with `qcc` and start them in the right order.

`deploy.sh` does the whole job. Its build lines (lines 15-25):

```sh
FLAGS="-V gcc_ntox86_64 -Wall -Wextra -O2"
[ "$MODE" = "production" ] || FLAGS="$FLAGS -DWORKCELL_TEST_HOOKS"
QCC="$QNX_HOST/usr/bin/qcc"
...
"$QCC" $FLAGS -o safety_gate      safety_gate.c      -lm
"$QCC" $FLAGS -o cam_feed         cam_feed.c         -lm -lsocket
"$QCC" $FLAGS -o vision_worker    vision_worker.c    -lm
"$QCC" $FLAGS -o supervisor       supervisor.c       -lm
"$QCC" $FLAGS -o telemetry_bridge telemetry_bridge.c -lm -lsocket
```

`-V gcc_ntox86_64` selects the QNX 8.0 x86_64 target (`gcc_ntoaarch64le` would select 64-bit ARM). `-lsocket` is needed by the two processes that use TCP and UDP. The same flags are in the `Makefile`; with `qcc` on the path, plain `make` builds the same binaries, and `make TEST_HOOKS=1` adds the fault-injection hooks used in the demo.

The deploy lines (lines 28-37):

```sh
scp -O safety_gate cam_feed vision_worker supervisor telemetry_bridge workcell.conf "$QNX_USER@$QNX_IP:/tmp/"
# Start order matters: gate first, then camera, then supervisor (vision), then the telemetry bridge.
ssh "$QNX_USER@$QNX_IP" "slay -f safety_gate cam_feed supervisor vision_worker telemetry_bridge 2>/dev/null; \
  cd /tmp && chmod +x safety_gate cam_feed vision_worker supervisor telemetry_bridge && \
  mv -f safety_gate cam_feed vision_worker supervisor telemetry_bridge workcell.conf $QNX_DIR/ && cd $QNX_DIR && \
  on -d ./safety_gate -c workcell.conf >/tmp/gate.log 2>&1 && \
  on -d ./cam_feed -c workcell.conf >/tmp/cam.log 2>&1 && sleep 1 && \
  on -d ./supervisor -c workcell.conf -b ./vision_worker >/tmp/sup.log 2>&1 && \
  on -d ./telemetry_bridge -c workcell.conf >/tmp/tb.log 2>&1; \
  sleep 1; pidin | grep -E 'safety_gate|cam_feed|vision_worker|supervisor|telemetry_bridge'"
```

Why this order: the gate must exist before anything opens `/dev/safety_gate`; `cam_feed` must create the shared-memory object before `vision_worker` maps it; the supervisor starts the worker; the telemetry bridge goes last. `on -d` starts a program detached from the terminal. `scp -O` uses the legacy copy protocol that the QNX target's SSH server expects.

Set the environment, then run it (defaults: target `192.168.184.3`, user `root`, directory `/data/home/qnxuser`; override with `QNX_IP`, `QNX_USER`, `QNX_DIR`). `deploy.sh` also sets `QNX_HOST` and `QNX_TARGET` to a default SDP location; point them at yours if the SDP is installed elsewhere:

```sh
export QNX_HOST=<path-to-your-sdp>/host/<your-host-os>/x86_64
export QNX_TARGET=<path-to-your-sdp>/target/qnx
QNX_IP=<target-ip> ./deploy.sh
```

**Check:** the script ends by printing the `pidin` lines from Step 8, with all five processes. The gate starts stopped (0 V), as designed.

## Test the logic without hardware

**Goal:** run the gate's decisions on any machine, in milliseconds.

Because `safety_logic.h` has no QNX dependency, `tests/test_gate.c` includes it directly and drives it with a simulated clock. The watchdog test (`tests/test_gate.c`, lines 126-139) steps time in 5 ms ticks and asserts the trip lands just after 150 ms:

```c
    uint64_t last = T;
    int tripped = 0;
    for (int ms = 5; ms <= 200; ms += 5) if (gate_on_tick(&g, last + (uint64_t)ms * MS)) { tripped = ms; break; }
    CHECK(tripped > 150 && tripped <= 160, "trips just after 150 ms (tripped at %d ms)", tripped);
    CHECK(g.state == STATE_WATCHDOG_FAULT && gate_ossd_mv(&g) == 0 && g.reason == FAULT_HEARTBEAT_LOST, "fault, 0 V");
    CHECK(g.latched, "latched");
```

Run everything:

```sh
make test
```

This builds and runs the C unit tests for the safety core (`test_gate`), the config loader (`test_config`), the vision core (`test_vision`) and an end-to-end scenario (`test_e2e`), then the Python dashboard test, and finishes with `ALL TESTS PASSED`. Each C test prints `test_<name>: <N> checks, 0 failed`. To run just the gate tests:

```sh
make build/test_gate && ./build/test_gate
```

`make check-syntax` additionally compile-checks the QNX source files against small stub headers (`tests/stubs/`). It catches typos in `safety_gate.c` on a host, but it is **not** a substitute for building with `qcc` on the SDK.

The fault-injection ideas worth adding as your own tests: a report with a capture time in the future, a polygon with crossing edges, a reset requested one frame after a zone change, a heartbeat that arrives exactly at the timeout. Each is a few lines against `gate_on_report`, `gate_set_zone` or `gate_request_reset`.

## Troubleshooting

- **`sched_setscheduler(SCHED_FIFO) - refusing to run without real-time priority`:** the process is not allowed to set real-time priorities. Run it as `root` (or grant the privilege to your user). The gate and the supervisor intentionally refuse to run without it; `cam_feed` and `vision_worker` only print a warning and continue.
- **`resmgr_attach: File exists` (or similar) on start:** an old `safety_gate` is still running. Run `slay -f safety_gate` and start again. `deploy.sh` does this for all five processes.
- **`config ...: unknown key` or `invalid value for ...` and the process exits:** the config loader is strict on purpose. A safety config is either correct or the process refuses to start. Fix the named line in `workcell.conf`.
- **`vision_worker` exits immediately (`open safety_gate`):** the gate was not started first. The supervisor keeps retrying with a growing delay (see Step 9), so start the gate and it recovers.
- **`shm_open camera` fails in `vision_worker`:** `cam_feed` has not created `/workcell_cam` yet. Start order matters (Step 12).
- **`reset: refused`:** read `gatectl` output. `reset_ready=0` with a large `heartbeat_age_ms` means vision is not reporting; `reset_ready=0` with a small age means the scene has not been clear for enough consecutive frames yet (`reset_clear_frames`, 15 in `workcell.conf`) or the background is still being learned. The reason is logged as `[DEVCTL] Reset refused: ...`.
- **The gate never trips when you kill the worker:** a gate that is already faulted (including right after boot) has nothing to trip; reset it first (Step 10).
- **`scp` or `ssh` to the target fails:** check the target's IP and that its SSH server is running; QNX targets need `scp -O`.

## What this is not

Be upfront about the limits when you reuse the pattern:

- The 24 V output is a value in a status structure. A real deployment drives hardware, ideally through a monitored, redundant output stage.
- Vision is one channel with one algorithm. Higher safety integrity levels need diverse redundancy and diagnostics.
- The control interface is not authenticated. The project restricts it by source address and file permissions (mode `0600` on the device and the shared memory); an isolated network or an authenticated channel is needed for anything real.
- Nothing here is certified. The structure follows well-known fail-safe principles (defined safe state, latched faults, a deliberate restart interlock), but that is not conformance to a standard.

## Where to go next

- Add a second, independent vision process and require both to agree before the gate energises the output.
- Replace the simulated output with a GPIO or relay driver behind its own resource manager, and read back a monitored state.
- Prove it on your own target: the dashboard's **Fault verification** panel (or `verify.py`) injects the faults from Step 10 automatically and writes a report.
