# Mandelbrot: C++ vs CUDA

Escape-time Mandelbrot set, computed on the CPU (single thread) and on the GPU
(one thread per pixel, 16x16 blocks). Both versions use the same `mandelbrot()`
function, in double precision with at most 255 iterations, and save a PGM image.

- `mandelbrot.h`: shared functions
- `mandelbrot.cpp`: CPU version
- `mandlebrot.cu`: GPU version

## Build and run

```
.\build.bat mandelbrot_cpu
.\build.bat mandelbrot_gpu
```

## Results

RTX 4060 Laptop, Release build, best time over repeated runs:

| Image | CPU | GPU kernel | Speedup |
|---|---|---|---|
| 700x500 | 117 ms | 2.8 ms | ~40x |
| 2800x2000 | 2050 ms | 22.7 ms | ~90x |
| 5600x4000 | 7480 ms | 88.7 ms | ~85x |

GPU times exclude the copy to RAM (0.3 to 15 ms) and CUDA startup (about
200-700 ms, once per run). The two images differ in 3 pixels out of 350000 at
700x500.
