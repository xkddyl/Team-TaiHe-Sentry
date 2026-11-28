# External Assets

V015.3 does not store the complete combined local asset archive in Git.

`BOOTSTRAP.sh --download-assets` restores:

- reviewed robot runtime layers from the project Release;
- the official RMUL2027 3v3 simulator from the public RoboMaster community
  release;
- OpenCalib compatibility data from the project Release;
- accepted maps and calibration evidence from the project Release.

Use a new asset root on each computer:

```bash
export SENTRY_ASSET_ROOT="$HOME/RoboMaster-data/SENTRY_V015_3_ASSETS"
```

Do not place unique assets only in this project directory.
