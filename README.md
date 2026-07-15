# Riemannian Circle Optimization

Marker-based spatial circle optimization and registration for stereo vision systems.

## Overview

Given ellipse detections of circular markers in calibrated stereo images, this project estimates the 3D circle parameters (center, normal, radius) by minimizing the algebraic distance from edge points to the projected ellipse. The normal is optimized on the tangent space via Householder reflection, enabling robust Gauss-Newton updates without gimbal-lock.

## Pipeline

1. **Ellipse fitting** — fit ellipses to detected circle contours; optionally undistort points.
2. **Initialization** — recover circle center, normal, and radius from a single ellipse via eigendecomposition of the dual conic.
3. **Stereo refinement** — optimize circle parameters jointly across left/right views using the ellipse back-projection energy.
4. **Registration** — match circle markers across frames using pairwise segment geometry; align via absolute orientation (quaternion).
5. **Bundle adjustment** — jointly optimize all camera poses and circle parameters with Schur-complement marginalization.

## Core Functions

| Function | Description |
|---|---|
| `circle2ellipse(c, n, r)` | Project a 3D circle to its 2D ellipse conic and compute the Jacobian w.r.t. center, normal, and radius. |
| `householder_basis_from_normal(n)` | Build an orthonormal tangent basis for the unit normal using Householder reflection. |
| `ellipse2circle(ellipse, K)` | Recover circle parameters from a single ellipse via dual conic decomposition. |
| `optimize_pair_match_circle_point(...)` | Refine circle parameters under stereo constraints using Gauss-Newton on the tangent space. |

## Notebooks

- [1.Simulation Experiments.ipynb](1.Simulation%20Experiments.ipynb) — end-to-end simulation: generate 3D circles, project to multi-view ellipses, add noise, and recover parameters.
- [2.Calibration Board Accuracy.ipynb](2.Calibration%20Board%20Accuracy.ipynb) — validation against a calibration board with known geometry; compares triangulation baseline vs. Riemannian optimization.
- [2.Marker-Based Registration.ipynb](2.Marker-Based%20Registration.ipynb) — full odometry + registration pipeline on real marker data; performs loop closure and global bundle adjustment.

## Data

Circular marker observations are stored as text files under `data/` with the format:

```
<number of circles>
<id> <u> <v> <a> <b> <theta>   # ellipse parameters
...
<contour_count>
<xc_i> <yc_i>                    # contour points of the fitted ellipse
...
```

## Dependencies

- numpy, scipy
- opencv-python (contour fitting, undistortion, triangulation)
- matplotlib
- networkx (duplicate point merging)

## Reference

The optimization formulates the 3D circle as a point on the Riemannian manifold S² × ℝ³ × ℝ⁺, using exponential/logarithmic maps for the normal direction to stay on the unit sphere throughout Gauss-Newton iterations.
