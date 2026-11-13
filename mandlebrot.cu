#include <iostream>
#include <cuda_runtime.h>

__global__ void helloGPU() {
    printf("Hello from GPU thread %d!\n", threadIdx.x);
}


int cpumandelbrot(int argc, char **argv) {
    std::cout << "Hello from CPU!" << std::endl;
    return 0;
}

int gpumandelbrot(int argc, char **argv) {
    helloGPU<<<1, 10>>>();
    cudaDeviceSynchronize();
    return 0;
}

int main() {
    helloGPU<<<1, 10>>>();
    cudaDeviceSynchronize();

    std::cout << "Hello from CPU!" << std::endl;
    return 0;
}