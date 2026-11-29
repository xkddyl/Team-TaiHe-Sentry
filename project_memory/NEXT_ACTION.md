# Next Action

The highest-priority open item is `R4-01/R4-07`: human mechanical and safety
review of the physical `base_link` axes and the proposed base-to-SLAM rotation.

1. Read `docs/audit/R4_COORDINATE_CONTRACT.md` and independently derive the axis
   transform from the mechanical asset.
2. Review `docs/audit/R4_TIME_SEMANTICS.md`; do not claim acquisition-time
   synchronization or point-wise deskew.
3. Independently audit the R4 stop-evidence, human-gate, map-transaction and
   asset-staging counterexamples.
4. Repair the authorized recovered asset layout so `assets/external` never
   resolves through an external host path; rerun the asset policy gate on a
   clean restore.
5. Student defense, responsible-owner signature and on-site safety approval
   remain `PENDING_HUMAN_REVIEW`.
6. Do not merge `fix/v016-r4-foundation-contract` to `main`.

Current evidence:

- `reports/V016_R4_REMEDIATION_REPORT.md`
- `reports/V016_R4_MENTOR_REVIEW.md`
- `runs/v016_r4/20261130T003726_CST/R4_TRACEABILITY_MATRIX.json`
