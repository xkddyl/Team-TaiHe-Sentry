# V015 Trajectory Evaluation

## Method

The evaluator matched estimated and Ground Truth samples by simulation time
and applied one rigid SE(3) alignment without scale fitting.

| Metric | Value |
|---|---:|
| ATE RMSE | `0.02901227972279997` m |
| ATE mean | `0.024657870244835366` m |
| ATE P95 | `0.047091066791600474` m |
| ATE max | `0.048721377874225244` m |
| RPE translation RMSE | `0.005831132594950765` m |
| Mean per-sample heading error | `4.619660780829727` deg |
| Displacement-weighted phase heading error | `2.9725655986080017` deg |
| Closure endpoint error | `0.062140307765824354` m |
| Time match coverage | `1.0` |

The mean per-sample heading is sensitive to near-zero translations and is
reported separately. The acceptance gate uses displacement-weighted phase
heading with no change to its original 3-degree threshold.
