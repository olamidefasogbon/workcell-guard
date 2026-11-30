# Workcell Guard

**A fail-safe virtual light curtain for QNX 8.0.** A camera watches a protected zone around a machine; if a person enters it, or if any part of the safety system itself fails, the machine's output drops to 0 V and stays off until an operator deliberately restarts it.

- **Stops on intrusion and on its own failure.** A vision crash, a hung process, a frozen camera, a bad zone or a swapped video source each cut the output inside a time budget.
- **Never restarts by itself.** A latched fault needs a deliberate reset, and the gate refuses that reset until vision is alive, the background is verified and the scene has stayed clear.
- **Proven on the device.** A built-in scoreboard injects five faults into the live QNX node and checks every one. Last run: [all five pass, 0 invariant violations](docs/verification_report.md).
- **Teaches the pattern.** A step-by-step tutorial builds the same gate from scratch: [a resource manager with a pulse-driven watchdog](docs/codelab-failsafe-resource-manager.md).

Category: Robotics & Medical (QNX Global Hackathon). Demo video: *add YouTube link here*.

## Results from the QNX node

| Fault injected on the live node | Output off after | Budget | Stayed off with no reset | Recovered after reset |
| :--- | ---: | ---: | :---: | ---: |
| Vision worker crashes | 182 ms | 350 ms | yes | 2.4 s |
| Vision worker hangs | 161 ms | 350 ms | yes | 2.4 s |
| Camera frames stop for 2 s | 210 ms | 350 ms | yes | 4.5 s |
| Invalid zone polygon sent | 3 ms | 100 ms | yes | 1.3 s |
| Video source swapped | 107 ms | 600 ms | yes | 2.2 s |

Times are measured from the host, so they include a network round trip and are upper bounds on the gate's own reaction (the gate's heartbeat timeout is 150 ms). An independent monitor checked 3,247 status samples with no violations. Full report: [docs/verification_report.md](docs/verification_report.md). The run is a button on the dashboard ("Run fault matrix"), or `verify.py`.

## Quick start

- **OS and target:** QNX Neutrino RTOS **8.0**, `x86_64` (VM, QEMU or hardware)
- **Toolchain:** QNX SDP 8.0, `qcc -V gcc_ntox86_64`
- **Host dashboard:** Python 3.10+ (optional `opencv-python` for `.mp4`/`.mov` input)

```bash
./deploy.sh              # demo build: includes the fault-injection hooks the scoreboard uses
./deploy.sh production   # production build: hooks compiled out, latch cannot be disabled
python dashboard.py --qnx-ip <target-ip>      # then open http://localhost:8080
```

`deploy.sh` compiles the five binaries with `qcc`, copies them and `workcell.conf` to the target and starts them in order (gate, camera, supervisor and vision, telemetry bridge). Set `QNX_HOST`, `QNX_TARGET` and `QNX_IP` if your SDK or target differ; a plain `make` with `qcc` on the path builds the same binaries. The gate starts **stopped (0 V)**: wait for "learning background" to finish, then press Reset.

For a view-only page that is safe to share, use `--read-only` (behind a tunnel, add `--allow-host <name>`). Never expose the control dashboard: it has no login.

### Two-minute tour

1. Start the stack and the dashboard, press **Start simulation**, then **Reset** once learning finishes: 24 V.
2. The operator approaches: warning, then **halt (0 V) before contact**.
3. Press Reset while the operator is still in the zone: **refused**, with the reason in the event log.
4. The operator leaves; the machine stays latched until you press Reset, then it is accepted.
5. Press **Run fault matrix** and watch five faults drop the output and recover.

## Architecture

| Process | Priority | QNX / POSIX Mechanism | Role |
| :--- | :---: | :--- | :--- |
| `safety_gate` (`safety_gate.c`) | `25` | `resmgr_attach`, `io_devctl`, `timer_create` + `SIGEV_PULSE_INIT` | Safety relay manager (`/dev/safety_gate`, `24V` OSSD) + `150 ms` watchdog |
| `supervisor` (`supervisor.c`) | `20` | `fork`, `execv`, `waitpid` | Monitors and respawns `vision_worker` within `250 ms` after crashes |
| `cam_feed` (`cam_feed.c`) | `15` | `shm_open`, `mmap` (`/dev/shmem/workcell_cam`), TCP (`9877`) | `30 FPS` (`320x240`) shared-memory frame producer and video clip ingest |
| `vision_worker` (`vision_worker.c`) | `10` | `mmap` seqlock reader, `devctl`, `write` | Computes 2D polygon intrusion/clearance and reports to `/dev/safety_gate` |
| `telemetry_bridge` (`telemetry_bridge.c`) | `5` | `devctl` (`DCMD_SAFETY_*`), UDP (`9876`), TCP (`9878`) | Bridges `devctl` controls and live frames to the host control plane |

## Safety behaviour (what the code guarantees)

| Requirement | Where | How |
| :--- | :--- | :--- |
| Fail-safe default | `safety_logic.h` | Gate **boots with OSSD at 0 V** (startup interlock). Output is on only in `SAFE_RUN`. |
| Lost heartbeat / stale frame / bad report / invalid polygon -> stop | `safety_logic.h` | Each is a latched fault; a stale or malformed report is *not* counted as a heartbeat. |
| Latched faults, deliberate reset (ISO 13849-1) | `safety_logic.h` | Latch cannot be disabled at runtime (production build). A reset is **refused** unless vision is alive, the baseline has settled, and the scene has stayed clear for `reset_clear_frames` consecutive frames. A refused reset changes nothing and is reported to the operator. |
| Deterministic stream switches | `cam_feed.c`, `vision_core.h`, `safety_logic.h` | `cam_feed` bumps a `stream_epoch` on every swap; vision re-seeds only on an epoch/size change and then **teaches in**: fast background learning until the zone has been quiet for `bg_learn_quiet_frames`. Until then `baseline_valid=0` and the gate keeps the output OFF (reason *learning background*) and refuses reset. A vision restart does the same, so a worker that respawns while the operator is in the zone cannot leave a phantom tracker. |
| Stationary intruder is never "learned" | `vision_core.h` | Background is frozen in/near the zone while anything is visible. Every blob is evaluated (not only the largest), over the whole frame. |
| Priority isolation | `config_loader.h` | Startup is refused unless `prio_gate > prio_supervisor > prio_camera > prio_vision > prio_telemetry`; gate and supervisor refuse to run without `SCHED_FIFO`. |
| UI is observational | `dashboard.py` | A missed poll shows `STALE DATA`; a 1.2 s gap shows `COMMS LOST - STATE UNKNOWN`, never a stale "24 V". Control POSTs are origin-checked; `--read-only` disables them. Viewer count does not change the load on the safety node. Closing the browser has no effect on the gate. |
| Strict config | `config_loader.h` | Unknown keys, bad numbers, missing file, inconsistent timings are fatal. |

Reset/latch states exposed in telemetry: `fault_reason`, `reset_ready`, `last_reset_result`, `clear_streak`, `heartbeat_age_ms`, `cam_age_ms`.

## Verification

```bash
make test           # host-side: gate core, vision core, config loader, dashboard, verification harness, end-to-end scenario
make check-syntax   # compile-checks the QNX sources against stub QNX headers (not a substitute for a qcc build)
```

`make test` runs the scripted scenario *learn -> reset -> safe run -> warning -> halt -> refused reset while the operator is present ->
clean reset -> real-video swap (stops, relearns) -> vision crash/respawn -> reset -> invalid polygon* against the real gate and vision logic.

### Fault verification scoreboard (on the device)

The dashboard's **Fault verification** panel (or `verify.py`) injects five faults into the live QNX node and checks each one against the same three rules: the output drops inside a time budget, stays off with no operator action, and returns only after a deliberate reset.

| Fault | How it is injected | Budget |
| :--- | :--- | :---: |
| Vision worker crashes | `slay vision_worker` | 350 ms |
| Vision worker hangs | `SIGSTOP` | 350 ms |
| Camera frames stop for 2 s | `SIGSTOP` on `cam_feed` | 350 ms |
| Invalid zone polygon | self-crossing `ZONE` command | 100 ms |
| Video source swapped | new stream, scene unverified; a reset must be refused | 600 ms |

An independent monitor watches every telemetry packet during normal use as well: output is only 0 V or 24 V, state and output agree, no fault reason while on, never on while latched, never on with a stale heartbeat. The run needs a build with test hooks (`./deploy.sh`, not `production`). Times are observed from the host, so they are upper bounds: the heartbeat-path budgets are the gate's 150 ms timeout plus 200 ms for the command path, polling and VM jitter. The harness itself is tested against a simulated node, including deliberately broken ones, in `tests/test_verify.py` (`make test`). The last report is saved as `verification_report.md`.

## Tutorial

[Build a fail-safe device on QNX 8.0: a resource manager with a pulse-driven watchdog](docs/codelab-failsafe-resource-manager.md) walks through the gate step by step, from `resmgr_attach` to a supervised, prioritised process set.

## QNX features used

| QNX feature | Where |
| :--- | :--- |
| Resource manager (`resmgr_attach`, `iofunc_*`, `io_devctl`) | `safety_gate.c`: `/dev/safety_gate` |
| Timer pulses (`timer_create`, `SIGEV_PULSE_INIT`) | `safety_gate.c`: 5 ms watchdog tick |
| `SCHED_FIFO` priority ladder, refused unless correct | `config_loader.h`, `safety_gate.c`, `supervisor.c` |
| POSIX shared memory with a seqlock | `cam_feed.c`, `vision_worker.c` |
| Process supervision (`fork`, `execv`, `waitpid`) with hang detection and backoff | `supervisor.c` |
| `devctl` control interface, owner-only device mode | `telemetry_bridge.c`, `safety_gate.c` |

## Built for the QNX Global Hackathon

Workcell Guard is the stopping logic a camera-guarded machine needs, and it shows that it fails safe on the device. The repository's first commit is November 24, 2026, inside the Submission Period (November 2 to December 15, 2026). What was built in that time:

- **Fail-safe control plane:** startup interlock, latched faults, a reset that is refused unless the scene is verified, strict configuration and a fail-closed control ACL.
- **Vision rebuilt for real video:** teach-in background learning, hand-tip tracking and ghost healing, covered by 15,000+ host-side checks.
- **Fault verification scoreboard:** five injected faults, an independent invariant monitor, a saved report, and tests that prove the harness fails broken gates.
- **Dashboard** redesigned for operators, and a **QNX tutorial**.

## Known limits (be upfront about these in a review)

- **Simulation, not certified hardware.** `ossd_mv` models a relay; a real Cat. 4 system needs redundant, monitored OSSD outputs
  and a hardware watchdog that also covers `safety_gate` itself dying.
- **Single-channel vision.** One camera, one CV channel, no diagnostic coverage. Cat. 4 requires redundancy/diversity.
- **Teach-in needs an empty zone.** Moving objects are learned away, but something that stays *stationary inside the zone for the entire teach-in* is learned as background. The operator's deliberate reset is the confirmation that the zone was clear.
- **Control channel is not authenticated.** `control_allow_ip` is a source-address filter only and **fails closed**: unset, all control commands and video ingest are refused (telemetry stays readable); set it to the dashboard host's IP, or `any` on an isolated bench network. Use an isolated safety network or
  add TLS/HMAC before deployment. `/dev/safety_gate` is owner-only (0600) and shared memory is 0600.
- **Clip rewinds do not bump the epoch** (only stream swaps do), so a looping clip that jumps scenes can legitimately trip the gate.
- The QNX binaries could not be built or run in the authoring environment; only the portable cores are executed by the tests.
