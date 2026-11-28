# V015 Map Save and Relocalization

## Result

Status: `V015_MAP_LOAD_RELOCALIZATION_PASS`.

The map is saved as PCD, PLY and NumPy together with PGM/YAML occupancy,
keyframes and metadata. The cold-load path reads the NumPy map and rebuilds
the KD-tree independently of the running Isaac GUI.

The localization test after Stop/Play loaded `8089` map points and
matched the current LiDAR scan to the saved map. It did not use the simulator
pose as an estimator input. Exact-initial-pose and global-search success rates
across multiple spawn poses were not measured, so this is not a claim of
unconditional global relocalization.
