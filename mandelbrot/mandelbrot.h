#pragma once

#include <fstream>
#include <vector>

# define MANDELBROT_MAX_ITER 255

void save_pgm(const char* filename, const int* data, int W, int H, int maxIter){
    std::vector<unsigned char> pixels(W * H);
    for (int k = 0; k < W * H; k++){
        // interno all'insieme -> nero, altrimenti scala 0-255
        pixels[k] = (data[k] == maxIter) ? 0 : (unsigned char)(255 * data[k] / maxIter);
    }

    std::ofstream file(filename, std::ios::binary);
    file << "P5\n" << W << " " << H << "\n255\n";
    file.write((const char*)pixels.data(), pixels.size());
}


double abs2(double x, double y){
    return (x*x + y*y);
}


int mandelbrot(double x, double y){
    int value = 0;
    double x0 = x;
    double y0 = y;
    double xtemp = x;
    double zabs2 = abs2(x,y);
    while(value <  MANDELBROT_MAX_ITER){
        
        if( zabs2 > 4.0 ){
            return value;
        };

        xtemp = x;
        x = x*x - y*y + x0;
        y = 2*xtemp*y + y0;
        zabs2 = abs2(x,y);

        value++;
    };
    return value;
};
