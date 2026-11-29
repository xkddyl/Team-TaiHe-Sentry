# V016 Risk Register

| Risk | Severity | Current state | Mitigation |
| --- | --- | --- | --- |
| Base axis vs SLAM frame mismatch | P0 | BLOCKED | Human coordinate review before mapping |
| Historical keyframe origin missing | P0 | BLOCKED | Keep legacy map evidence read-only |
| Repeated-structure ICP ambiguity | P0 | OPEN | Add independent scenes and pose-truth checks |
| Physical stop unverified | P0 | NOT_TESTED | Human-approved controlled simulation |
| Asset rights ambiguity | P0 | MITIGATED | Manifest + private/public source classes |
| Clean rebuild untested on second machine | P1 | NOT_TESTED | Recovery test on independent computer |
| ffmpeg absent | P1 | BLOCKED for video | Install during approved environment setup |
| ROS Jazzy vs reference Humble | P1 | DOCUMENTED | Adapter design; no downgrade |
| GPL WMJ code | P1 | NO CODE IMPORT | Documentation-only reference |
| Large monolith nodes | P2 | OPEN | Incremental extraction with regression |

No risk is closed by documentation alone. Each closure requires a linked
machine-readable test or human approval receipt.
