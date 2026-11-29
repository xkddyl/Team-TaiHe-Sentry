# V016 Module Migration Matrix

| Module | Keep | Adapt | Replace later | Cost/risk |
| --- | --- | --- | --- | --- |
| Robot/field assets | Yes | Manifest/path checks | No | High rights sensitivity |
| Isaac launch/manager | Yes | Process lifecycle and dependency layers | No | High coupling to Isaac APIs |
| Motion runtime | Yes | Interfaces and safety evidence | Incrementally | Hardware-specific |
| Preprocessing | Yes | Frame/time contracts | Maybe | Coordinate blocker |
| `sentry_slam` frontend | Yes as baseline | Extract math/map persistence | Only after ICP evidence | Very high |
| Pose graph | Yes as SE(2) baseline | Isolate evaluation and performance | Candidate later | High |
| Occupancy map | Yes | Correct map frame and evidence contract | Candidate later | High |
| `sentry_fusion` | Yes | Image/frame contracts | Incrementally | High GPU/timing coupling |
| TF bridge | Yes | Stamp/epoch policy tests | Maybe | Safety-critical |
| Map persistence | Yes | Atomic promotion and migration | No | High data-loss risk |
| Safety state machine | Yes | Add nonfinite/time-gap faults | No | Human review required |
| Test/CI | Yes | Expand ROS and clean-clone coverage | No | Low |
| Project memory | Yes | Keep checkpoint updates mandatory | No | Low |

## Migration gates

1. Coordinate contract approval.
2. Asset and dependency locks pass in a clean checkout.
3. Pure logic, ROS message and clean build tests pass.
4. Map and calibration migration tested on copies.
5. Human safety sign-off.
6. Only then may a bounded controlled simulation be attempted.
