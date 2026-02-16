#include <cuda_runtime.h>

__global__ void depth_to_pointcloud_kernel(
    const float *depth,
    int width,
    int height,
    float fx, float fy,
    float cx, float cy,
    float3 *points)
{
    int u = blockIdx.x * blockDim.x + threadIdx.x;
    int v = blockIdx.y * blockDim.y + threadIdx.y;

    if (u >= width || v >= height)
        return;

    int idx = v * width + u;

    float z = depth[idx];

    if (z <= 0.0f)
    {
        points[idx] = make_float3(0.f, 0.f, 0.f);
        return;
    }

    float x = (u - cx) * z / fx;
    float y = (v - cy) * z / fy;

    points[idx] = make_float3(x, y, z);
}

extern "C" void launch_depth_to_pointcloud(
    const float *d_depth,
    int width,
    int height,
    float fx, float fy,
    float cx, float cy,
    float3 *d_points)
{
    dim3 block(16, 16);
    dim3 grid(
        (width + block.x - 1) / block.x,
        (height + block.y - 1) / block.y);

    depth_to_pointcloud_kernel<<<grid, block>>>(
        d_depth,
        width,
        height,
        fx, fy,
        cx, cy,
        d_points);

    cudaDeviceSynchronize();
}
