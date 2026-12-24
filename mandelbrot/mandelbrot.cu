#include <iostream>
#include <cuda_runtime.h>

__host__ __device__ double abs2(double x, double y);
__host__ __device__ int mandelbrot(double x, double y);
#include "mandelbrot.h"

#include <chrono>


__global__ void mandelbrot_kernel(int *out, int W, int H, double x0, double x1, double y0, double y1) {
    int i = blockIdx.y * blockDim.y + threadIdx.y;
    int j = blockIdx.x * blockDim.x + threadIdx.x;

    if (i < H && j < W) {
        double x = (double)j / (double)W * (x1 - x0) + x0;
        double y = (double)i / (double)H * (y1 - y0) + y0;
        out[i * W + j] = mandelbrot(x, y);
    }
}




int main(){
    
    int H = 500;
    int W = 700; 
    double x0 = -2.5, x1 = 1.0;
    double y0 = 1.25, y1 = -1.25;
    
    std::vector<int> out(W * H);

    dim3 block(16, 16);
    dim3 grid((W + block.x-1) / block.x, (H + block.y-1) / block.y);

    
    int* d_out = nullptr;
    
    cudaMalloc(&d_out, W * H * sizeof(int));   // dimensione in byte
auto t0 = std::chrono::steady_clock::now();

    mandelbrot_kernel<<<grid, block>>>(d_out, W, H, x0, x1, y0, y1);
    cudaDeviceSynchronize();
    auto t1 = std::chrono::steady_clock::now();
    
    cudaMemcpy(out.data(), d_out, W * H * sizeof(int), cudaMemcpyDeviceToHost);
    cudaFree(d_out);
    
    
    double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    std::cout << "GPU: " << ms << " ms\n";
    
    cudaError_t err = cudaGetLastError();
    if (err != cudaSuccess) std::cerr << cudaGetErrorString(err) << "\n";


    save_pgm("mandelbrot_gpu.pgm", out.data(), W, H, MANDELBROT_MAX_ITER);

};