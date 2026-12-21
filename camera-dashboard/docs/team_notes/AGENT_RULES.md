# Agent Rules

- Reply to the user in MAX 5 lines: L1 DONE/PARTIAL/BLOCKED + commit hash; L2-4 acceptance command(s) + real output tail; L5 deviations/open issues. Verbose output goes to logs/.
- Narrow scope; do not touch files outside the task.
- Read installed docs/--help/package source for any API or parameter; never guess; mention what you read in the commit message.
- Every task ends by running the stated acceptance command for real. No "should work".
- Never loosen thresholds, skip tests or hardcode to pass. If blocked after 2 attempts: stop, report BLOCKED with evidence.
- Layering: Gazebo-specific code ONLY in sim_gz/. Stack packages (nav, safety, mission, metrics) read only contract topics. Sensor degradation = ROS nodes, not Gazebo plugins. use_sim_time everywhere. All numbers live in config/*.yaml, none in code.
- No sudo: if an apt package is missing, put the exact `sudo apt install ...` line in your reply.
- Keep PROJECT_STATE.md current (done / how to run / known issues / next). Append to DECISIONS.md for any deviation. One git commit per step, message "P<x.y>: ...".
- Two-way verification: when a result is visual or physical, the final reply must include the exact command for the user to open or run it and what to look for.

## Hardware Addendum

- Coding models cannot touch hardware. Write files/config only; never assume hardware state without user-provided evidence.
- Every hardware prompt yields code/config AND a bench procedure the user runs (exact commands, expected output, and what to paste back).
- The first power-up of any motor code MUST be with tracks off the ground and a physical power cut within immediate reach.
- Wiring is the electronics team's job and is never final; treat pinouts and harness details as subject to change until verified on the bench.
- Hardware numbers (pins, volts, amps, part specs) are UNVERIFIED until datasheet-checked or directly measured.
- Hardware reply format: MAX 6 lines, MAX 180 chars per line (L1 DONE/PARTIAL/BLOCKED + commit hash; L2-4 evidence; L5 deviations/open issues; L6 VIEW command + what to look for).
- Stop and report BLOCKED with evidence after 2 failed attempts.
