# Gaussian splatting

Represent an image, or a 3D scene, as a set of semi-transparent Gaussians, and
find their parameters by gradient descent so that the rendering matches the data.

The project has three stages:

1. **2D**: fit a single image with 2D Gaussians.
2. **3D renderer**: display an already trained scene.
3. **3D training**: recover a scene from photos with known camera poses.

This document derives stage 1 in full, then what changes in 3D.

## The inverse problem

| Symbol | Meaning |
|---|---|
| $p$ | pixel centre, in pixels |
| $I(p)$ | observed colour (RGB) |
| $C(p)$ | rendered colour (RGB) |
| $N$ | number of Gaussians |
| $\mu_i$ | centre of Gaussian $i$ |
| $\theta_i$ | rotation angle |
| $\ell_i = (\ell_{i1}, \ell_{i2})$ | log of the standard deviations along the two axes |
| $\omega_i$ | opacity before the sigmoid |
| $c_i$ | colour (RGB) |
| $b$ | background colour, fixed |

In 2D each Gaussian has 2 + 1 + 2 + 1 + 3 = 9 unknowns. We minimise

$$
E = \frac{1}{2} \sum_p \left\| r(p) \right\|^2, \qquad r(p) = C(p) - I(p)
$$

## Forward model

**Shape.** The covariance is built from a rotation and two scales, so it is
positive definite for any value of the unknowns:

$$
\Sigma = R S^2 R^\top, \qquad
R = \begin{pmatrix} \cos\theta & -\sin\theta \\ \sin\theta & \cos\theta \end{pmatrix}, \qquad
S = \mathrm{diag}(s_1, s_2), \quad s_k = e^{\ell_k}
$$

**Opacity at a pixel.** With $d = p - \mu$, move to the axes of the Gaussian and
normalise:

$$
y = R^\top d, \qquad u_k = y_k / s_k, \qquad
\alpha(p) = o \, e^{-\frac{1}{2}(u_1^2 + u_2^2)}, \qquad
o = \frac{1}{1 + e^{-\omega}}
$$

The Gaussian is not normalised to unit integral: its peak value is the opacity
$o$, between 0 and 1.

**Compositing.** The Gaussians are ordered from front ($i = 1$) to back ($i = N$).
$T_i$ is the fraction of light that passes through all those in front of $i$:

$$
T_i = \prod_{j < i} (1 - \alpha_j), \qquad
C = \sum_{i=1}^{N} T_i \, \alpha_i \, c_i + T_{N+1} \, b
$$

In 2D there is no depth, so the order is arbitrary and kept fixed.

## Gradient

The gradient is obtained by applying the adjoint of the linearised forward model
to the residual $r$. It splits into two parts: from the pixel colour to each
$\alpha_i$, then from $\alpha_i$ to the unknowns.

**Through the compositing.** Let $B_i$ be the colour seen looking from just behind
Gaussian $i$. It follows a recursion from back to front:

$$
B_N = b, \qquad B_{i-1} = \alpha_i c_i + (1 - \alpha_i) B_i, \qquad B_0 = C
$$

Changing $\alpha_i$ replaces some of what is behind with $c_i$, so

$$
\frac{\partial C}{\partial \alpha_i} = T_i \, (c_i - B_i), \qquad
\frac{\partial C}{\partial c_i} = T_i \, \alpha_i \, \mathrm{Id}
$$

One front-to-back pass gives $T_i$, one back-to-front pass gives $B_i$. The cost is
linear in the number of Gaussians covering the pixel. No division by
$1 - \alpha_i$ is needed, so opaque Gaussians cause no numerical trouble.

**Through the shape.** For one Gaussian (index omitted):

$$
\frac{\partial \alpha}{\partial \omega} = \alpha \, (1 - o), \qquad
\frac{\partial \alpha}{\partial \mu} = \alpha \, \Sigma^{-1} d, \qquad
\frac{\partial \alpha}{\partial \ell_k} = \alpha \, u_k^2, \qquad
\frac{\partial \alpha}{\partial \theta} = \alpha \, y_1 y_2 \left( \frac{1}{s_2^2} - \frac{1}{s_1^2} \right)
$$

where $\Sigma^{-1} d = R \, (y_1 / s_1^2, \; y_2 / s_2^2)^\top$.

**Assembly.** Define the scalar sensitivity $e_i(p) = T_i \, r^\top (c_i - B_i)$.
For any shape or opacity unknown $\phi_i$ of Gaussian $i$:

$$
\frac{\partial E}{\partial \phi_i} = \sum_p e_i(p) \, \frac{\partial \alpha_i(p)}{\partial \phi_i}, \qquad
\frac{\partial E}{\partial c_i} = \sum_p T_i \, \alpha_i \, r(p)
$$

## Why it is hard

1. **Non-convexity.** A Gaussian that does not overlap the structure it should
   explain receives almost no gradient. Initialisation matters.
2. **Non-uniqueness.** Different sets of Gaussians can give the same image.
   Within one Gaussian, $\theta$ and $\theta + \pi$ are equivalent, and $\theta$ has
   no effect when $s_1 = s_2$.
3. **Unknown model size.** The right $N$ is not known. The original method adds
   Gaussians where the position gradient is large (*densification*) and removes
   the almost transparent ones. These are discrete steps outside the descent.
4. **Different scales.** Pixels, angles, logarithms and colours need different
   step sizes. Adam, with one learning rate per type of unknown, is the usual
   choice.

## What changes in 3D

**Shape.** $\mu$ has 3 components, $S$ has 3 scales, and $R$ comes from a unit
quaternion.

**Projection.** With camera rotation $W$ and translation $t$ (world to camera), the
centre becomes $(x, y, z)^\top = W \mu + t$ and is projected as

$$
\mu' = \left( f_x \frac{x}{z} + c_x, \; f_y \frac{y}{z} + c_y \right)
$$

Perspective does not map a Gaussian to a Gaussian, so the projection is linearised
at the centre:

$$
\Sigma' = J W \Sigma W^\top J^\top, \qquad
J = \begin{pmatrix} f_x / z & 0 & -f_x x / z^2 \\ 0 & f_y / z & -f_y y / z^2 \end{pmatrix}
$$

From here the 2D model applies, with $\mu'$ and $\Sigma'$. The approximation is worst
for Gaussians that are large compared with their distance from the camera.

**Order.** Gaussians are sorted by depth $z$ for every view. The rendering jumps
when two overlapping Gaussians swap order; the gradient ignores this.

**Colour.** It depends on the viewing direction through spherical harmonics. With
degree 3 this takes 16 coefficients per channel, for a total of
3 + 4 + 3 + 1 + 48 = 59 unknowns per Gaussian.

**Ill-posedness.** Each photo constrains only what is visible along its rays. With
few views, wrong geometry can reproduce all the photos.

**Loss.** The original method uses $0.8 \, L_1 + 0.2 \, (1 - \mathrm{SSIM})$ instead of
least squares. Only the expression that starts the backward pass changes.

## Where the GPU helps

| Step | Pattern in CUDA |
|---|---|
| Shape and projection | one thread per Gaussian |
| Assigning Gaussians to 16x16 pixel tiles | count, prefix sum, write |
| Ordering within each tile | radix sort on tile and depth |
| Compositing and its adjoint | one block per tile, one thread per pixel |
| Summing the gradient over pixels | reduction per tile, then atomic additions |
| Adam update | one thread per unknown |

Tiles need a finite support, so each Gaussian is cut off, for example at 3 standard
deviations, where it has fallen to about 1% of its peak. The forward and backward
passes must use the same cut-off.

## Checks

- **Finite differences**: compare each derivative with
  $(E(\phi + h) - E(\phi - h)) / 2h$, in double precision and without cut-off.
- **Adjoint test**: for random $v$ and $w$, $\langle J v, w \rangle = \langle v, J^\top w \rangle$,
  where $J$ is here the Jacobian of the whole rendering.
- **CPU against GPU**: same image and same gradient, up to rounding.

## Reference

B. Kerbl, G. Kopanas, T. Leimkühler, G. Drettakis, *3D Gaussian Splatting for
Real-Time Radiance Field Rendering*, ACM Transactions on Graphics 42(4), 2023.

## Status

Only this derivation exists. No code is implemented yet.
