# Restricted Assets

## Not uploaded by this project

- `SENTRY_ASSETS_BACKUP.tar.zst`: contains robot, official field and vendor
  material as one combined local archive with unresolved mixed rights.
- Livox manuals and vendor PDFs.
- Full RMUL2027 arena archive copies.
- Any private team mechanical drawing beyond the already approved private
  `sentry-simulation-assets` subset.

## Approved remote substitutions

- Reviewed robot subset:
  `https://github.com/xkddyl/sentry-simulation-assets` (private).
- Official field simulator:
  `https://github.com/hxyulin/rm-map-tools/releases/tag/rm2027-assets-20261015`.
- OpenCalib base:
  `PJLab-ADG/SensorsCalibration` at
  `7fe8d46caac040cbcd89cc65e79e5519df01bcd4`, Apache-2.0.

## Recovery consequence

No runtime source uses the combined local asset archive after bootstrap.
Unauthorized vendor files remain an operator-provided optional archive and
are not needed for algorithmic execution.
