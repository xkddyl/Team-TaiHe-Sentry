# Next Action

Start with `P0-01`, then `P0-02`, then `P0-03`.

## P0-01 - Timeout-stop repair

1. Reproduce `timeout_stop=false` with
   `python3 tools/run_v014_1_swerve_dynamic_test.py`.
2. Trace the 0.25 s command timeout through
   `tools/v014_motion_runtime.py`; verify applied Twist, wheel targets, actual
   wheel rates, and PhysX root twist at the timeout boundary.
3. Fix the state transition without changing the frozen maximum planar
   command of 0.5 m/s.
4. Run the full directional, stop, timeout-stop, and emergency-stop matrix at
   least three times.
5. Save machine receipts and a Chinese report; update this queue and checkpoint.

Do not begin V015.4 navigation work.
