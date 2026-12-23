# SLAM

**Simultaneous Localization and Mapping**: estimate the trajectory of a moving
sensor and a map of its surroundings at the same time, using only the sensor's
own measurements.

The two unknowns are coupled. Localizing the sensor requires a map, and building
a map requires knowing where the sensor was. They must be estimated jointly.

## The inverse problem

| Symbol | Meaning |
|---|---|
| $x_i = (R_i, p_i, v_i, b_i)$ | state at time $i$: rotation (body to world), position, velocity, IMU biases |
| $X_j$ | position of map point $j$ in the world |
| $z_k$ | measurement $k$ |
| $h_k$ | forward model predicting $z_k$ |
| $\Sigma_k$ | covariance of the noise on $z_k$ |

Each measurement is modelled as $z_k = h_k(x, X) + \varepsilon_k$, with
$\varepsilon_k \sim \mathcal{N}(0, \Sigma_k)$. The maximum a posteriori estimate
is a nonlinear least-squares problem:

$$
\min_{x, X} \; \sum_k \left\| h_k(x, X) - z_k \right\|^2_{\Sigma_k^{-1}}
$$

Prior knowledge enters as additional terms. Fusing several sensors means adding
their terms to the same cost. In practice, a robust loss replaces the pure
quadratic to limit the effect of outliers.

## Forward models

For readability, the sensor frame is assumed to coincide with the body frame.

**Camera.** A world point is moved into the camera frame, then projected:

$$
X_c = R^\top (X - p), \qquad
u = f_x \frac{X_c^x}{X_c^z} + c_x, \qquad
v = f_y \frac{X_c^y}{X_c^z} + c_y
$$

Dividing by depth means that one image gives the direction of a point, but not
its distance.

**LiDAR.** Each return gives a 3D point $x$ in the sensor frame, in metres. It is
matched to a local plane of the map, with point $q$ and unit normal $n$:

$$
r = n^\top (R x + p - q)
$$

**IMU.** Angular velocity $\omega$ and acceleration $a$, corrected for bias (noise
omitted), drive the motion between two states, with $g$ the gravity vector:

$$
\dot R = R\,[\omega]_\times, \qquad
\dot v = R a + g, \qquad
\dot p = v
$$

## Why it is hard

1. **Unknown data association.** Which map element produced each measurement is
   itself unknown. This discrete problem sits inside the continuous one, and
   wrong matches can ruin the estimate.
2. **Unobservable directions.** The cost does not change under some
   transformations of the solution:
   - single camera: global pose and scale (7 degrees of freedom);
   - camera and IMU, with sufficiently varied motion: global position and
     rotation about gravity (4 degrees of freedom).
3. **Degenerate geometry.** Pure rotation gives a camera no depth information. A
   long corridor does not constrain a LiDAR along its axis.
4. **Non-convexity.** Rotations are not a vector space and the forward models are
   nonlinear, so convergence depends on a good initial guess.
5. **Drift.** Small errors accumulate along the trajectory. Recognizing a place
   already visited (*loop closure*) adds a constraint that corrects them.
6. **Real time.** The problem grows with every measurement, while the time
   available to process each one does not.

## Solution

Rotations are updated through a small vector, $R \leftarrow R\,\mathrm{Exp}(\delta\theta)$.
Each Gauss-Newton iteration solves:

$$
(J^\top W J)\,\delta = -J^\top W r
$$

where $J$ is the Jacobian of the stacked residuals $r$ and $W$ collects the
inverse covariances. The system is sparse, because each measurement involves only
a few variables. When the map consists of points, their 3x3 blocks can be
eliminated cheaply with the Schur complement, leaving a much smaller system in
the states alone.

## Where the GPU helps

Residuals and Jacobians are independent across measurements, and so are most
image operations and nearest-neighbour queries. They map well to CUDA. The
normal equations are then assembled with parallel reductions.

## Evaluation

Results are compared with a ground-truth trajectory:

- **ATE** (absolute trajectory error): global consistency, after alignment;
- **RPE** (relative pose error): local drift over a fixed interval;
- **runtime** per frame, on stated hardware.

The systems to compare with are described in [baselines](baselines/README.md).

## Build and test

Requires CMake 3.22, a C++17 compiler and CUDA. From the repository root:

```
cmake -S . -B build
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
```

## Loading a dataset

`load_dataset` reads a sequence from a local folder, detects its format and
prints a summary:

```
load_dataset <folder>
```

The executable is in `build/SLAM/Release` with Visual Studio, and in
`build/SLAM` with single-configuration generators.

| Format | Folder to pass | Contents read |
|---|---|---|
| EuRoC (ASL format) | the sequence folder, containing `mav0` | cameras, IMU, ground truth |
| KITTI odometry | `<root>/sequences/NN` | cameras, LiDAR, ground truth from `<root>/poses/NN.txt` |

Datasets are large: keep them outside the repository, or in `data/`, which Git
ignores. Images and scans are read from disk one at a time, when requested.

## Status

The dataset loader is implemented. No SLAM algorithm is implemented yet.
