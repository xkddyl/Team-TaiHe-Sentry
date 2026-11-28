# Engineering Report Policy

## Evidence hierarchy

1. Machine-readable raw run receipts and manifests.
2. Recorded sensor data, images, maps, trajectories, bags, and logs.
3. Human-readable reports that cite the receipts without changing their
   status or thresholds.
4. Summary status and handoff documents generated only after the underlying
   evidence exists.

## Required status vocabulary

Use `PASS`, `FAIL`, `BLOCKED`, `NOT_TESTED`, or an explicitly scoped
`PASS_WITH_LIMITS`. A software implementation alone is not a PASS unless the
relevant runtime behavior was executed.

## Timing and rates

- Report simulation timestamps separately from wall-clock timestamps.
- Report source sensor rates separately from algorithm output rates.
- Report MP4 container duration and FPS separately from the count of real
  sensor frames captured during wall time.
- Do not insert repeated or synthesized sensor frames into an acceptance
  video.

## Traceability

- Every final report states scene, configuration, calibration, algorithm, and
  sensor-contract versions.
- Every formal artifact is listed in `ARTIFACT_MANIFEST.json` with its path,
  size, SHA-256, and whether it is native, inherited, or external baseline
  evidence.
- `SHA256SUMS` is regenerated and verified before freezing a version.
- Failed runs are retained under a labeled failure path until the final
  resource audit records a safe disposal decision.

## Resource governance

- Keep only official evidence, source inputs required for reproduction, and
  experiments with independent diagnostic value.
- Do not delete or rewrite protected baseline projects or original assets.
- Large historical videos and bags may be referenced from their frozen
  baseline paths instead of being duplicated.
- Record every removal, archive, or deduplication action and its rationale.
