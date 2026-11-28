# V014-3V3 field physics validation

## Field composition

The official RMUL 2027 3V3 field scene is referenced from
`/home/xkddyl/RmNature/project/RMUL2027_IsaacSim_PreRL_Starter/RMUL2027_IsaacSim_PreRL/scenes/rmul2027_arena.usda`.
Its `model.usdc` SHA-256 is
`ce416171ebc74b3331f369675aab0d6fd4650607cf4868767adc9e3599842368`.

The field has 8 visual meshes and 8 mesh collision meshes. The CAD envelope is
12.6 x 8.6 x 0.52 m; the bounded floor surface spans the 12 x 8 m competition
area. The source exposes combined primitives without independent semantic names
for every tunnel, highland, and passage region.

The integrated scene has one PhysicsScene, Z-up, 1 m per unit, gravity
`(0, 0, -9.81 m/s²)`, and no added ground. V014's `/World/TestGround` and
`/World/TestField` are inactive in the integration layer only.

## Static contact

The runtime sampled 1800 native PhysX steps. All four wheel contact sensors
reported contact in all 79 samples.

- Base height: 0.219010 to 0.219015 m
- Maximum planar drift: 1.993 mm
- Maximum chassis tilt from the verified body-up axis: 0.323 degrees
- Single articulation: 11 rigid bodies, 10 active DOFs

The static verdict is `V014_3V3_STATIC_CONTACT_PASS`.
