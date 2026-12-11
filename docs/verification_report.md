# Fault verification report

Generated 2026-11-30 16:57:10 UTC. Result: **PASS**.

Times are observed from the dashboard host (they include one network round trip and a few ms of polling),
so they are upper bounds on the gate's own reaction. 'Held off' means the output stayed at 0 V for 1 s with
no reset, even though the cause of the fault had already gone (the restart interlock).

| Fault | Injected by | Output off after | Budget | Held off | Recovered after | Result |
| :--- | :--- | ---: | ---: | :---: | ---: | :---: |
| Vision worker crashes | process killed (slay) | 182 ms | 350 ms | yes | 2.4 s | pass |
| Vision worker hangs | process stopped (SIGSTOP) | 161 ms | 350 ms | yes | 2.4 s | pass |
| Camera frames stop for 2 s | cam_feed stopped (SIGSTOP) | 210 ms | 350 ms | yes | 4.5 s | pass |
| Invalid zone polygon sent | self-crossing polygon via ZONE | 3 ms | 100 ms | yes | 1.3 s | pass |
| Video source swapped | new stream, scene unverified | 107 ms | 600 ms | yes | 2.2 s | pass |

Independent invariant monitor: 3247 status samples checked, 0 violations (running 3 min).

Invariants checked on every sample: output is 0 V or 24 V only; state and output agree; no fault reason
while the output is on; output never on while latched; output never on with a vision heartbeat older than
the 150 ms timeout.
