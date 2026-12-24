#include <fstream>
#include <vector>
#include <chrono>
#include <iostream>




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