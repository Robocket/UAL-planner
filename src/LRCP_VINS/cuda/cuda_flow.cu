// OpenCV contrib 4.13 pyrlk and pyrDown, specialized for VINS mono8.
// Use CUDA allocations directly because the distribution's GpuMat has no CUDA.
#include "cuda_flow.hpp"
#include "lk.inc"
#include "down.inc"
#include <algorithm>
#include <array>
#include <cstdio>

namespace {
using Points = std::vector<cv::Point2f>;
using Mask = std::vector<uchar>;
using Image = cv::cuda::PtrStepSzb;
static_assert(sizeof(cv::Point2f) == sizeof(float2));

template<class T> struct Buffer {
    T* data = nullptr;
    size_t capacity = 0;
    Buffer() = default;
    Buffer(const Buffer&) = delete;
    Buffer& operator=(const Buffer&) = delete;
    ~Buffer() { if (data) cudaFree(data); }
    void reserve(size_t n) {
        if (n <= capacity) return;
        if (data) cudaSafeCall(cudaFree(data));
        data = nullptr;
        capacity = 0;
        cudaSafeCall(cudaMalloc(&data, n * sizeof(T)));
        capacity = n;
    }
};

struct Pyramid {
    std::array<Image,4> layers;
    std::array<Buffer<uchar>,4> storage;
    void build(const cv::Mat& m, int depth) {
        int w = m.cols, h = m.rows;
        // Texture pitch must meet the device's alignment requirement.
        static const size_t alignment = [] {
            int device;
            cudaSafeCall(cudaGetDevice(&device));
            cudaDeviceProp prop{};
            cudaSafeCall(cudaGetDeviceProperties(&prop, device));
            return prop.texturePitchAlignment;
        }();
        for (int i = 0; i <= depth; ++i) {
            const size_t pitch = ((w + alignment - 1) / alignment) * alignment;
            storage[i].reserve(pitch * h);
            layers[i] = Image(h, w, storage[i].data, pitch);
            if (i == 0)
                cudaSafeCall(cudaMemcpy2D(storage[i].data, pitch, m.data, m.step, w, h, cudaMemcpyHostToDevice));
            else
                cv::cuda::device::imgproc::pyrDown_gpu<uchar>(layers[i-1], layers[i], 0);
            w = (w+1)/2;
            h = (h+1)/2;
        }
    }
};

struct Flow {
    Pyramid a, b;
    Buffer<float2> from, to;
    Buffer<uchar> valid;
    void solve(Pyramid& first, Pyramid& second, const Points& pts, Points& out,
               Mask& flags, int depth, const Points& seed) {
        const size_t n = pts.size();
        CV_Assert(n == seed.size());
        from.reserve(n);
        to.reserve(n);
        valid.reserve(n);
        out.resize(n);
        flags.resize(n);
        // OpenCV sparseKernel doubles the initial guess on each level.
        const float scale = 0.5f / (1 << depth);
        for (size_t i=0; i<n; ++i) out[i] = seed[i] * scale;
        const size_t bytes = n * sizeof(float2);
        cudaSafeCall(cudaMemcpy(from.data, pts.data(), bytes, cudaMemcpyHostToDevice));
        cudaSafeCall(cudaMemcpy(to.data, out.data(), bytes, cudaMemcpyHostToDevice));
        cudaSafeCall(cudaMemset(valid.data, 1, n));
        for (int level=depth; level>=0; --level) {
            const Image& img = first.layers[level];
            pyrlk::sparse_caller<1,2,2,uchar>::call(img, second.layers[level], img.rows, img.cols,
                from.data, to.data, valid.data, nullptr, n, level, dim3(16,16), 0);
        }
        cudaSafeCall(cudaMemcpy(out.data(), to.data, bytes, cudaMemcpyDeviceToHost));
        cudaSafeCall(cudaMemcpy(flags.data(), valid.data, n, cudaMemcpyDeviceToHost));
    }
};
}

void ualCudaTrack(const cv::Mat& prev, const cv::Mat& cur, const Points& points,
                  Points& next, Mask& status, const Points* prediction, bool checkBack) {
    CV_Assert(prev.type()==CV_8UC1 && cur.type()==CV_8UC1 && prev.size()==cur.size());
    CV_Assert(!points.empty());
    static thread_local Flow f;
    pyrlk::loadConstants(make_int2(21,21), 30, 0);
    int depth = prediction ? 1 : 3;
    f.a.build(prev,depth);
    f.b.build(cur,depth);
    f.solve(f.a,f.b,points,next,status,depth,prediction ? *prediction : points);
    if (prediction && std::count(status.begin(),status.end(),uchar(1)) < 10) {
        f.a.build(prev,3);
        f.b.build(cur,3);
        f.solve(f.a,f.b,points,next,status,3,points);
    }
    if (checkBack) {
        Points reverse;
        Mask back;
        f.solve(f.b,f.a,next,reverse,back,1,points);
        for (size_t i=0; i<points.size(); ++i)
            status[i] = status[i] && back[i] && cv::norm(points[i]-reverse[i]) <= 0.5;
    }
    static thread_local bool announced = false;
    if (!announced) {
        std::fprintf(stderr,"UAL CUDA PyrLK completed, points=%zu\n", points.size());
        announced = true;
    }
}

// Create the primary context before subscribing. Never emit a track marker here.
void ualCudaInit() {
    cudaSafeCall(cudaFree(nullptr));
    pyrlk::loadConstants(make_int2(21,21), 30, 0);
    cudaSafeCall(cudaDeviceSynchronize());
}
