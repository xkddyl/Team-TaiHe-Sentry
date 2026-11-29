# V015.4 Blockers

- V015.4-R2: physical `base_link` is approximately local `-Y` up, but SLAM consumes
  base-frame points with a Z-up X-Y planar pose. `base_link -> SLAM` frame
  review is blocking C01/C04.
- V015.4-R2: the 152 formal keyframes have no rosbag2, acquisition-time TF, or
  mechanical-state records for historical ray-origin reconstruction.
- V015.4-R2: controlled Isaac safety/stop injection remains pending human
  safety review.
- V015.4-R2: repeated-structure and false-loop ICP validation remains pending.
- V015.4-R1: historical occupancy origins are absent from all 152 formal keyframes.
- V015.4-R1: the historical 3.07x experiment has no effective configuration or source-commit snapshot.
- V015.4-R1: coordinate math, SLAM timing, TF/Ground Truth semantics, ICP degeneracy, occupancy model, control safety and research design remain PENDING_HUMAN_REVIEW.
- V015.4-R1: live in-simulation stop confirmation, communication-loss injection and process-abort injection were NOT_TESTED because new long motion requires human safety review.
- P0 occupancy full-field coverage remains 22.17%, below 90%.
- P0 multi-region mapping safety gate failed at y=0.503269 m and stopped.
- P0 camera true new-frame rate is 1.367 Hz, below 5 Hz.
- P1 independent occlusion generalization failed in scene 2.
- P1 independent dynamic projection pixel truth remains BLOCKED.
- Cross-device recovery remains NOT_TESTED.
- Real hardware calibration remains BLOCKED.
- Native SolidWorks SLDASM/SLDPRT source files remain NOT_PRESENT.
- This branch has not passed a fresh 600-second full-system motion soak.
