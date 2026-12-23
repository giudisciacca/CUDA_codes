# Reference systems

The systems this project will be compared with, described as algorithms only. For
the underlying inverse problem and notation, see the [main README](../README.md).

| System | Sensors | Data association | Estimator | Loop closure |
|---|---|---|---|---|
| [ORB-SLAM3](#orb-slam3) | camera, optional IMU | descriptor matching | bundle adjustment on keyframes | yes, with map merging |
| [VINS-Mono](#vins-mono) | one camera, IMU | optical flow | sliding-window optimization | yes |
| [OpenVINS](#openvins) | cameras, IMU | optical flow or descriptors | Kalman filter (MSCKF) | not in the core estimator |
| [cuVSLAM](#cuvslam) | 1 to 32 cameras, optional IMU or depth | optical flow | bundle adjustment on keyframes | yes |
| [FAST-LIO2](#fast-lio2) | LiDAR, IMU | nearest neighbours, point to plane | iterated Kalman filter | no |
| [KISS-ICP](#kiss-icp) | LiDAR | nearest neighbours, point to point | ICP | no |

A system without loop closure is strictly *odometry*: its drift is never corrected.

## Shared ideas

**IMU preintegration.** The IMU samples between two keyframes $i$ and $j$ are
summarized once as a relative motion $(\Delta R, \Delta v, \Delta p)$ that does not
depend on the global state. A change in the bias estimate is applied through a
first-order correction, without integrating again. The residuals are:

$$
r_R = \mathrm{Log}\!\left(\Delta R^\top R_i^\top R_j\right), \quad
r_v = R_i^\top (v_j - v_i - g\,\Delta t) - \Delta v, \quad
r_p = R_i^\top \left(p_j - p_i - v_i \Delta t - \tfrac{1}{2} g\,\Delta t^2\right) - \Delta p
$$

**Bounding the problem.** The full problem grows without limit, so each system
restricts it. Old variables can be:

- *fixed*: held constant, while their measurements still act on the others;
- *marginalized*: eliminated with the Schur complement, leaving a Gaussian prior
  on the remaining variables. Its linearization point can no longer change.

**Loop closure.** Recognize a visited place, estimate the relative pose to it, then
distribute the accumulated error with a *pose graph*: an optimization over poses
only, linked by relative-pose constraints.

---

## Mathematical formulation

All six systems approximate the same posterior $p(x_{0:t}, M \mid z)$ over the
trajectory and the map $M$. They differ in three choices:

1. **what kind of object $M$ is**;
2. **which past poses remain variables**;
3. **how everything else is removed** from the problem.

### Vocabulary

Notation: $T = (R, p) \in SE(3)$ is a pose (body to world), $b \in \mathbb{R}^6$ the
two IMU biases, $\pi$ the camera projection. $\boxminus$ is the difference between
two states, computed in the tangent space for rotations.

**Frame.** The measurement taken at one instant, with its unknown pose $T_t$.

**Keyframe.** A frame selected to *stay in the problem*. It is not a different kind of
measurement: choosing keyframes means choosing a subset $\mathcal{K}$ of time indices
whose poses remain variables. In inverse-problem terms, it is a sparse
discretization of the trajectory. The other frames are used to estimate their own
pose and are then dropped.

**Landmark.** A parameter describing one element of the scene, such as a point
$X_j \in \mathbb{R}^3$ or an inverse depth $\lambda_j \in \mathbb{R}$.

**Map.** One of two very different objects:
- a set of *unknowns*, estimated together with the poses;
- a set of *data*, built from past estimates and then treated as exact.

**Removing a variable.** Split the variables into $a$, to keep, and $c$, to remove:

| Operation | Meaning | Effect |
|---|---|---|
| Fix | condition: $p(a \mid c = \hat c)$ | sparse and cheap, but ignores the uncertainty of $c$ |
| Marginalize | integrate: $\int p(a, c) dc$ | keeps the uncertainty (to first order), but couples the variables in $a$ |
| Drop | delete $c$ and its measurements | loses information |

### Comparison

| System | Map $M$ | Is the map a variable? | Past poses kept | Estimate |
|---|---|---|---|---|
| ORB-SLAM3 | points in $\mathbb{R}^3$ with descriptors, plus a graph | yes | keyframes | point (MAP) |
| VINS-Mono | inverse depths in the window; pose graph outside it | only inside the window | window, then graph vertices | point (MAP), with a Gaussian prior |
| OpenVINS | no persistent map, except a few points | only those points | clones, not keyframes | Gaussian: mean and covariance |
| cuVSLAM | points in $\mathbb{R}^3$ with image patches, plus a graph | yes | keyframes | point (MAP) |
| FAST-LIO2 | point cloud | no, it is data | none | Gaussian: mean and covariance |
| KISS-ICP | point cloud in voxels | no, it is data | none | point, without prior |

### Objects in ORB-SLAM3

- **Keyframe:** $k_i = (T_i, v_i, b_i, Z_i)$. The set $Z_i$ contains pairs $(u, d)$: a pixel
  $u \in \mathbb{R}^2$ and a binary descriptor $d$ of 256 bits. Velocity and biases
  exist only with an IMU.
- **Map:** $M = (\mathcal{K}, \mathcal{P}, \mathcal{G})$. The landmarks $\mathcal{P}$ are points
  $X_j \in \mathbb{R}^3$, each with a descriptor. $\mathcal{G}$ is the *covisibility
  graph*: keyframes are vertices, and the weight of an edge is the number of points
  seen by both.
- **Atlas:** a collection of such maps, each with its own reference frame.

Local problem, over the window $\mathcal{L}$ and the points it sees. The poses of the
other keyframes that see those points are fixed:

$$
\min_{\mathcal{L}, \; X} \; \sum_{i,j} \rho\left( \left\lVert u_{ij} - \pi(T_i^{-1} X_j) \right\rVert^2_{\Sigma^{-1}} \right) + \sum_{i} \left\lVert r^{\mathrm{IMU}}_{i,i+1} \right\rVert^2_{\Sigma^{-1}}
$$

The removal operation is therefore *fixing*. The graph decides which variables enter
the problem.

After a loop, the unknowns change: points disappear, and the poses become elements
$S_i$ of $\mathrm{Sim}(3)$ if scale is not reliable, or of $SE(3)$ otherwise. With
$S_{ij}$ the measured relative transform:

$$
\min_{S} \; \sum_{(i,j)} \left\lVert \mathrm{Log}\left( S_{ij}^{-1} S_i^{-1} S_j \right) \right\rVert^2
$$

### Objects in VINS-Mono

- **Landmark:** a scalar $\lambda_j$. The point lies on the ray $f_{ij}$ (a unit vector)
  along which frame $i$ first saw it. In that camera's coordinates it is
  $f_{ij} / \lambda_j$. A landmark has no position independent of a pose: if $T_i$
  moves, the point moves with it.
- **Keyframe:** two different objects over time. In the window it is a full state
  $x_k = (p_k, v_k, R_k, b_k)$. After leaving it, it becomes a vertex
  $(p_k, \psi_k)$ of the pose graph, with $\psi$ the yaw angle, plus its descriptors.
- **Map:** in the window, the vector of inverse depths. In the long term, the pose
  graph: a map of *places*, whose 3D points are no longer refined.

Window problem, with $\chi$ all the variables in the window:

$$
\min_{\chi} \; \left\lVert r_0 - H_0 \chi \right\rVert^2 + \sum_{k} \left\lVert r^{\mathrm{IMU}}_{k,k+1} \right\rVert^2_{\Sigma^{-1}} + \sum_{j,k} \rho\left( \left\lVert B^\top \left( f_{kj} - \hat f_{kj}(\chi) \right) \right\rVert^2_{\Sigma^{-1}} \right)
$$

The first term is the Gaussian prior left by *marginalization*. In the last one, $f$
and $\hat f$ are the measured and predicted directions, and the columns of $B$ span the
plane tangent to the unit sphere at the measured direction.

The pose graph has four unknowns per vertex. With $\hat p_{ij}$ and $\hat\psi_{ij}$ the
measured relative position and yaw, the residual of an edge is:

$$
r_{ij} = \left( R_i^\top (p_j - p_i) - \hat p_{ij}, \quad \psi_j - \psi_i - \hat\psi_{ij} \right)
$$

Only the yaw of $R_i$ is a variable; roll and pitch are fixed at the odometry values.

### Objects in OpenVINS

- **State:** not a point but a Gaussian, with mean $\hat x$ and covariance $P$, over the
  current IMU state and the clones (and calibration, if estimated).
- **Clone:** a copy of a past pose, $T_k \in SE(3)$, *correlated* with the rest of the
  state through $P$. It differs from a keyframe in two ways: it is created at each
  image update, not selected for its content, and it lives only until it leaves the
  window.
- **Map:** for most features, none. A feature is a temporary variable: once used, it
  is eliminated and only its effect on $\hat x$ and $P$ remains. Long-lived features
  are the exception: they are part of the state, with their own covariance.

With $\delta = x \boxminus \hat x$, each update solves one linearized problem:

$$
\min_{\delta} \; \left\lVert \delta \right\rVert^2_{P^{-1}} + \left\lVert N^\top r - N^\top H_x \delta \right\rVert^2_{\Sigma^{-1}}
$$

This is a single Gauss-Newton step. All information from the past is contained in
$(\hat x, P)$ and cannot be linearized again.

### Objects in cuVSLAM

- **Keyframe:** a pose $T_i \in SE(3)$, the observations of its landmarks, and small
  image patches around them at each pyramid level. The patches play the role of
  ORB-SLAM3's descriptors: they are compared by tracking, not by a distance between
  binary codes.
- **Map:** two objects. The *local* map contains the last keyframe poses and the points
  $X_j \in \mathbb{R}^3$ they see. The *global* map is a graph with keyframes as
  vertices and relative poses $D_{ij} \in SE(3)$ as edges.

The local problem has the same form as in ORB-SLAM3: reprojection errors over poses
and points. The global problem is over poses only:

$$
\min_{T} \; \sum_{(i,j)} \left\lVert \mathrm{Log}\left( D_{ij}^{-1} T_i^{-1} T_j \right) \right\rVert^2_{\Sigma^{-1}}
$$

The main mathematical difference is how loop candidates are defined: by *distance
between estimated positions*, not between appearances. The search therefore relies on
drift being smaller than the search radius.

### Objects in FAST-LIO2

- **State:** a Gaussian on a 24-dimensional manifold,
  $SO(3) \times \mathbb{R}^{15} \times SO(3) \times \mathbb{R}^3$, for the current instant only.
- **Keyframe:** does not exist. Every scan updates the state, enters the map, and its
  pose is then forgotten.
- **Map:** a finite set of points $M \subset \mathbb{R}^3$, a sampling of the visible
  surfaces. It has no covariance and is *not* a variable. The planes are not stored
  either: each is computed when needed from the five nearest points, so $n$ and $q$ are
  functions of the current estimate and of $M$.

For each scan, with $\hat x$ and $P$ predicted by the IMU and $x_j$ the scan points:

$$
\min_{x} \; \left\lVert x \boxminus \hat x \right\rVert^2_{P^{-1}} + \sum_{j} \frac{1}{\sigma^2} \left( n_j^\top (R x_j + p - q_j) \right)^2
$$

Then $M$ becomes the downsampled union of $M$ and the transformed scan. Here the map is
*fixed*: conditioning on it makes the problem tiny, but a pose error is written into
the map permanently.

### Objects in KISS-ICP

- **State:** one pose $T_t \in SE(3)$, without velocity, biases or covariance.
- **Keyframe:** does not exist.
- **Map:** a function that assigns to each voxel, an element of $\mathbb{Z}^3$, a finite
  set of at most $N_{\max}$ points of $\mathbb{R}^3$. It is data, as in FAST-LIO2.

For each scan:

$$
\min_{T} \; \sum_{j} \rho\left( \left\lVert T s_j - q_j \right\rVert \right), \qquad
q_j = \mathrm{NN}_M(T s_j)
$$

where $\mathrm{NN}_M$ is the nearest point of $M$. There is no prior term: the motion
prediction provides only the starting point and the scale of $\rho$. If the geometry
does not constrain a direction, nothing else does, whereas in FAST-LIO2 the IMU term
still acts.

### Consequences

- **Correcting the past.** If the map is a variable or is attached to poses, a loop
  closure can move it. If it is a plain point cloud, the poses that generated it are
  lost, and it cannot be corrected consistently.
- **Relinearization.** ORB-SLAM3 and cuVSLAM can relinearize all measurements in their
  window. Marginalization (VINS-Mono) and filtering (OpenVINS, FAST-LIO2) freeze the
  linearization of the information they have absorbed.
- **Data association.** The choice of $j$ or $q_j$ is discrete, so all these costs are
  only piecewise smooth. Descriptors and tracking fix the association before the
  optimization, up to outlier rejection. ICP changes it during the optimization.
- **Problem size.** It ranges from 6 unknowns (KISS-ICP) and 24 (FAST-LIO2) to a few
  hundred or more for the windowed methods, before counting the landmarks.

---

## ORB-SLAM3

Keyframe-based SLAM on sparse features, for monocular, stereo and RGB-D cameras,
with or without an IMU. Its distinctive idea is to reuse old observations at every
stage, instead of discarding them.

**Structure.** Three threads run in parallel: tracking, local mapping, and loop
closing with map merging. The *Atlas* holds one active map and any number of
inactive ones, which share a single place-recognition database.

**Variables.** Keyframe poses and 3D points in world coordinates. With an IMU, also
velocities and biases.

**Tracking, for each frame**
1. Extract ORB features: corners with a binary descriptor.
2. Match them to points of the active map.
3. Estimate the pose by minimizing the reprojection error, with map points fixed.
   With an IMU, the states of the last two frames are optimized.
4. Decide whether the frame becomes a keyframe.
5. If tracking is lost, try to relocalize in all maps. If this fails for some
   time, store the active map and start a new one.

**Local mapping, for each keyframe**
1. Create new points; remove unreliable points and redundant keyframes.
2. Run bundle adjustment on a local window. Keyframes outside the window that see
   the same points take part with *fixed* poses: nothing is marginalized.

The cost combines Huber-weighted reprojection errors with IMU residuals. The latter
need no robust kernel, because they have no association errors.

**IMU initialization**, as a sequence of MAP estimates
1. *Vision only*: a short monocular reconstruction, up to scale.
2. *Inertial only*: with the trajectory shape fixed, estimate scale, gravity
   direction, velocities and biases.
3. *Joint*: visual-inertial bundle adjustment, repeated later as data accumulate.

**Loop closing and map merging**
1. Retrieve candidate keyframes with a bag of visual words (DBoW2).
2. Estimate the alignment with RANSAC on three 3D-3D matches: a similarity (7
   degrees of freedom) when scale is not reliable yet, a rigid transform otherwise.
3. Refine it, then verify it on three covisible keyframes. With an IMU, also check
   that the correction does not tilt gravity.
4. Fuse duplicate points and optimize the area around the match (*welding window*).
5. Propagate the correction with a pose graph. For a loop, a global bundle
   adjustment follows; with an IMU, only if the map is small enough.

---

## VINS-Mono

Visual-inertial SLAM with the minimal sensor set: one camera and one IMU.

**Structure.** Odometry, relocalization and pose graph run concurrently.

**Variables.** For each frame in a sliding window: pose, velocity and biases. Also
the camera-IMU transform, and one *inverse depth* per feature, measured from the
first frame that saw it.

**Front end**
1. Track existing corners with KLT optical flow and detect new ones, enforcing a
   minimum distance between them.
2. Reject outliers with RANSAC on the fundamental matrix.
3. Select a keyframe when the parallax, compensated for rotation, is large enough
   or when too few features are still tracked.

**Initialization**
1. Reconstruct a window from vision only: relative pose with the five-point
   algorithm, triangulation, PnP for the other frames, bundle adjustment.
2. Align it with the preintegrated IMU: gyroscope bias, then velocities, gravity
   and scale, by linear least squares.
3. Refine gravity with its known magnitude imposed, leaving two degrees of freedom.

The accelerometer bias is ignored at this stage, because it is hard to separate
from gravity.

**Sliding-window optimization.** Minimizes the sum of three terms:
- the prior left by marginalization;
- the IMU residuals between consecutive frames;
- the visual residuals, with a Huber norm. They compare directions on the unit
  sphere rather than pixels, which also suits wide-angle cameras.

**Marginalization.** If the second newest frame is a keyframe, the oldest frame is
marginalized. Otherwise the second newest frame loses its visual measurements, while
its IMU measurements are kept to preserve continuity.

**Loop closure**
1. Retrieve candidates with DBoW2, using BRIEF descriptors on additional corners.
2. Reject outliers with two RANSAC tests: fundamental matrix (2D-2D), then PnP
   (3D-2D).
3. Relocalize: add the matches to the sliding window, with the old pose constant.
4. Optimize a pose graph over position and yaw only. Roll and pitch are observable
   through gravity, so they do not drift.

---

## OpenVINS

A filter instead of an optimizer. It is based on the MSCKF (Multi-State Constraint
Kalman Filter), and propagates a mean and a covariance.

**Variables.** The current IMU state (orientation, position, velocity, biases), a
sliding window of past IMU poses called *clones*, optional calibration parameters,
and a limited number of long-lived features.

**For each image**
1. *Propagate* the state and covariance with the IMU samples.
2. *Clone* the current pose into the window.
3. *Track* features, with KLT or descriptors.
4. *Triangulate* the features to be used, from the clones that saw them.
5. *Update* the state, after a chi-squared test on each feature.
6. *Marginalize* the oldest clone. In a filter, this means deleting its rows and
   columns from the covariance.

**MSCKF update.** Most features are never added to the state. The linearized residual
of one feature depends on the state error $\tilde x$ and on the feature error
$\tilde f$:

$$
r = H_x \tilde x + H_f \tilde f + n
$$

Projecting it on the left null space $N$ of $H_f$, so that $N^\top H_f = 0$, removes
the feature:

$$
N^\top r = N^\top H_x \tilde x + N^\top n
$$

This is the filtering counterpart of the Schur complement. The cost is therefore
linear in the number of features.

**Compression.** If the stacked Jacobian has more rows than columns, a thin QR
factorization reduces the system to the size of the state without losing
information.

**Long-lived features.** A few features can be kept in the state. They are added
together with their covariance, once enough measurements constrain them.

**First-estimate Jacobians.** Evaluating Jacobians at estimates that keep changing
makes yaw appear observable, and the filter becomes overconfident. Evaluating them at
the *first* estimate of each variable preserves the four unobservable directions.

---

## cuVSLAM

NVIDIA's visual SLAM library, and the closest reference for the CUDA side of this
project.

**Structure.** A front end estimates the pose of each frame with low latency. An
asynchronous back end refines the map and closes loops, so its corrections do not
cause jumps in the front-end trajectory.

**Front end**
1. Divide the image into a grid and select the best Shi-Tomasi corners in each cell.
2. Track them with pyramidal Lucas-Kanade, using normalized cross-correlation to
   reject unreliable tracks.
3. Estimate the pose from tracked features and local 3D landmarks (PnP), minimizing
   the reprojection error over all cameras.
4. Create a keyframe when too few landmarks are still tracked, and triangulate new
   ones.

**Sensor modes**
- *Monocular*: started from a fundamental matrix, with unknown scale.
- *Stereo and multi-stereo*: overlapping camera pairs are found from calibration.
- *Monocular with depth*: adds dense photometric and depth residuals.
- *Visual-inertial*: gravity, velocities and biases are first estimated with visual
  poses fixed. IMU residuals then enter pose estimation and bundle adjustment.

**Back end**
1. Refine recent keyframes and landmarks with sparse bundle adjustment, solving for
   the poses first through the Schur complement.
2. Search for loops among keyframes *close to the estimated position*, instead of by
   appearance. Stored image patches are then tracked into the current image.
3. Estimate the relative pose and optimize a pose graph.

**On the GPU.** The paper describes the pipeline as CUDA-accelerated from feature
detection to bundle adjustment. It explicitly places on the GPU the bundle adjustment
and the solver of the depth mode. The sections consulted do not give a complete
CPU/GPU breakdown.

---

## FAST-LIO2

LiDAR-inertial odometry that registers raw points directly to the map, without
extracting features.

**Variables.** Orientation, position, velocity, gyroscope and accelerometer biases,
gravity, and the LiDAR-IMU transform: 24 dimensions. There is only the current state,
with no window of past poses.

**For each scan**
1. *Propagate* the state and covariance with the IMU.
2. *Undistort*: use the IMU motion to express every point at the end of the scan.
3. *Associate*: find the five nearest map points of each point and fit a plane.
4. *Update* with the iterated Kalman filter, rebuilding the residuals around the new
   estimate until convergence.
5. *Insert* the points into the map.

**Residual.** Distance from point to plane, $r = n^\top (R x + p - q)$, with $x$ here
already expressed in the IMU frame.

**Iterated update.** Iterating the update is equivalent to Gauss-Newton on the MAP
cost of a single scan, with the IMU prediction as prior. With $P$ the predicted
covariance, $H$ the Jacobian and $\Sigma$ the measurement noise, the gain is written as:

$$
K = \left(H^\top \Sigma^{-1} H + P^{-1}\right)^{-1} H^\top \Sigma^{-1}
$$

The matrix to invert has the size of the *state* (24), not of the measurements, which
can be thousands. $H^\top \Sigma^{-1} H$ is a sum over points: a parallel reduction.

**Map: the ikd-Tree.** An incremental k-d tree that supports:
- insertion with downsampling;
- deletion of whole boxes, to keep only the region around the sensor;
- partial rebalancing, with large rebuilds done in a parallel thread.

---

## KISS-ICP

LiDAR odometry reduced to its essentials: point-to-point ICP, without IMU, normals or
features. It is the natural first baseline for a LiDAR front end.

**For each scan**
1. *Predict* the motion, assuming the same velocity as between the last two poses.
2. *Undistort* the points with that velocity.
3. *Downsample* with a voxel grid, twice: a finer cloud to update the map and a
   coarser one for registration. Original points are kept, not voxel centres.
4. *Register* the coarser cloud to the local map with ICP.
5. *Update* the map with the finer cloud and drop voxels out of range.

**Map.** A hash table of voxels, each holding a limited number of points.

**ICP.** Each iteration matches every point $s$ to its nearest map point $q$, discards
pairs farther than $\tau$, and minimizes:

$$
\sum_{(s,q)} \rho\!\left(\lVert T s - q \rVert\right), \qquad
\rho(e) = \frac{e^2 / 2}{\kappa + e^2}
$$

Here $T$ is the pose correction and $\rho$ is the Geman-McClure robust kernel. It stops
when the correction becomes negligible.

**Adaptive threshold.** The error of the motion prediction indicates how far wrong the
initial guess can be. Its spread $\sigma$ over past scans sets both parameters:
$\tau = 3\sigma$ and $\kappa = \sigma / 3$.

---

## Sources

- ORB-SLAM3: Campos et al., [arXiv:2007.11898](https://arxiv.org/abs/2007.11898)
- VINS-Mono: Qin et al., [arXiv:1708.03852](https://arxiv.org/abs/1708.03852)
- OpenVINS: Geneva et al., [documentation](https://docs.openvins.com/)
- cuVSLAM: NVIDIA, [arXiv:2506.04359](https://arxiv.org/abs/2506.04359)
- FAST-LIO2: Xu et al., [arXiv:2107.06829](https://arxiv.org/abs/2107.06829);
  gain formula from FAST-LIO, [arXiv:2010.08196](https://arxiv.org/abs/2010.08196)
- KISS-ICP: Vizzo et al., [arXiv:2209.15397](https://arxiv.org/abs/2209.15397)
