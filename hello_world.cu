#include <iostream>
#include <cuda_runtime.h>

__global__ void helloGPU() {
    printf("Hello from GPU thread %d!\n", threadIdx.x);
}

int main() {
    helloGPU<<<1, 10>>>();
    cudaDeviceSynchronize();

    std::cout << "Hello from CPU!" << std::endl;
    return 0;
}