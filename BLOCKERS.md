# V015.4 Blockers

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
