// Mark each traversed cell once per scan, matching simulate.Grid.indices.
#include <cmath>
#include <cstdint>
#include <algorithm>
extern "C" void trace(double x, double y, const double* rays, const double* ranges,
                      int count, double size, bool hex, const double* inv,
                      int left, int bottom, int width, int height, uint8_t* mask) {
    const double step = std::min(.01, size / 15);
    for (int i=0; i<count; ++i) {
        for (int j=0; j*step<ranges[i]; ++j) {
            double u = x + rays[2*i]*(j*step) + 5;
            double v = y + rays[2*i+1]*(j*step) + 5;
            if (u<=1e-8 || v<=1e-8 || u>=10-1e-8 || v>=10-1e-8) break;
            int q, r;
            if (hex) {
                u -= size/2;
                v -= size/2;
                double a = u*inv[0]+v*inv[2];
                double b = u*inv[1]+v*inv[3];
                double c = -a-b;
                q = std::nearbyint(a);
                r = std::nearbyint(b);
                int s = std::nearbyint(c);
                double da = std::abs(a-q), db = std::abs(b-r), dc = std::abs(c-s);
                if (da>=db && da>=dc) q = -r-s;
                else if (db>=dc) r = -q-s;
            } else {
                q = std::floor(u/size+1e-10);
                r = std::floor(v/size+1e-10);
            }
            q -= left;
            r -= bottom;
            if (q>=0 && r>=0 && q<width && r<height) mask[r*width+q]=1;
        }
    }
}
