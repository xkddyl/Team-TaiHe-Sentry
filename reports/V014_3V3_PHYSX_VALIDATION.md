# V014-3V3 PhysX validation

- Physics engine: PhysX
- Physics scene: single `/PhysicsScene`
- Physics step rate in integrated robot scene: 480 Hz
- Gravity: 9.81 m/s² toward Z-
- Field collision meshes: 8
- Test ground and test grid: inactive in the integration layer
- Articulation: 11 rigid bodies, 10 active DOFs

The static test visited 1,800 native physics steps. Four wheel contact sensors
reported contact in every sample. The robot stayed within 1.993 mm planar
drift and 0.323 degrees tilt. The chassis height range was
0.219010–0.219015 m.

The field drive exercised native PhysX motion through translation, lateral
motion, rotation, combined motion, central-boundary approach, timeout stopping,
emergency stopping, and recovery. No direct pose write or world teleport was
used during Play.

Evidence:

- `runs/v014_3v3_static/RESULT.json`
- `runs/v014_3v3_drive/RESULT.json`
- `reports/FIELD_PHYSICS_VALIDATION.md`
