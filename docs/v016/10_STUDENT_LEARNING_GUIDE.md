# V016 Student Learning Guide

This guide defines what a student must be able to explain independently.

## Coordinate systems

- Derive row-vector and column-vector USD/ROS transform conventions.
- Prove which local axis is chassis-up.
- Explain why a robot-frame point and a map-frame pose cannot be multiplied
  until their frame conventions are aligned.

## Time

- Distinguish sensor acquisition, publish, receive and processing timestamps.
- Explain interpolation, extrapolation, duplicate stamps and Play epoch resets.
- Explain why receipt-time stamp filling is not acquisition-time synchronization.

## Maps

- Explain log-odds occupancy and unknown preservation.
- Explain when a point ray contributes FREE versus OCCUPIED evidence.
- Compare online scans with retained keyframes and identify information loss.

## Safety

- Explain why process exit is not measured stopping.
- Explain why target velocity, wheel speed and PhysX velocity are separate data.
- Design a watchdog that acts when the next sensor message never arrives.

## Recovery

- Explain SHA-256 manifests and why a filename alone is not provenance.
- Explain why robot assets, field assets and public references use different
  license/source rules.
- Reproduce a clean checkout without original-host paths.

## Research integrity

- Explain the difference between internal cost, independent trajectory error,
  throughput and system stability.
- Explain why a synthetic optimization result cannot be used as evidence of
  full-field map quality.
