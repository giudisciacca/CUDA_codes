#include <vector>
#include <chrono>
#include <iostream>

#include "mandelbrot.h"


int main(){
    auto t0 = std::chrono::steady_clock::now();

    int H = 500;
    int W = 700; 
    double x0 = -2.5, x1 = 1.0;
    double y0 = 1.25, y1 = -1.25;
    
    std::vector<int> out(W * H);

    for (int i = 0; i < H; i++){
        for (int j = 0; j < W; j++){
            double x = (double)j/(double)W * (x1 - x0) + x0;
            double y = (double)i/(double)H * (y1 - y0) + y0;
            out[i*W+j] = mandelbrot(x,y);
        };
    };
    auto t1 = std::chrono::steady_clock::now();
    
    double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    std::cout << "CPU: " << ms << " ms\n";

    save_pgm("mandelbrot.pgm", out.data(), W, H, MANDELBROT_MAX_ITER);

};