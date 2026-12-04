// SPDX-License-Identifier: MIT
//
// GpuTDF: GPU trilinear query of the float truncated distance field.

#include <tdfloc/odometry/gpu_tdf.hpp>
#include <tdfloc/odometry/tdf_prior_map.hpp>

#include <cstdlib>
#include <cuda_runtime.h>
#include <spdlog/spdlog.h>

namespace tdfloc {

namespace {

// Abort on CUDA errors: a failed upload / query would otherwise feed garbage into the smoother.
void check_cuda(cudaError_t err, const char* what) {
  if (err != cudaSuccess) {
    spdlog::critical("[TDF-Loc][TDF] GpuTDF: {} failed: {}", what, cudaGetErrorString(err));
    std::abort();
  }
}

struct DevGrid {
  const float* grid;
  int dx, dy, dz;
  float ox, oy, oz, inv_res, mu;
};

__device__ __forceinline__ float cell(const DevGrid& g, int i, int j, int k) {
  return g.grid[(static_cast<long>(k) * g.dy + j) * g.dx + i];
}

// Transform each point by (R, t), then trilinear-query the TDF -> phi [m] + grad.
__global__ void query_kernel(
  DevGrid g,
  const float3* pts,
  int n,
  float r00,
  float r01,
  float r02,
  float r10,
  float r11,
  float r12,
  float r20,
  float r21,
  float r22,
  float tx,
  float ty,
  float tz,
  float* phi_out,
  float3* grad_out) {
  const int p = blockIdx.x * blockDim.x + threadIdx.x;
  if (p >= n) return;
  const float px = pts[p].x, py = pts[p].y, pz = pts[p].z;
  const float wx = r00 * px + r01 * py + r02 * pz + tx;
  const float wy = r10 * px + r11 * py + r12 * pz + ty;
  const float wz = r20 * px + r21 * py + r22 * pz + tz;
  const float gx = (wx - g.ox) * g.inv_res, gy = (wy - g.oy) * g.inv_res, gz = (wz - g.oz) * g.inv_res;
  const int i = __float2int_rd(gx), j = __float2int_rd(gy), k = __float2int_rd(gz);
  if (i < 0 || j < 0 || k < 0 || i >= g.dx - 1 || j >= g.dy - 1 || k >= g.dz - 1) {
    phi_out[p] = g.mu;
    grad_out[p] = make_float3(0, 0, 0);
    return;
  }
  const float xd = gx - i, yd = gy - j, zd = gz - k;
  const float c000 = cell(g, i, j, k), c100 = cell(g, i + 1, j, k);
  const float c010 = cell(g, i, j + 1, k), c110 = cell(g, i + 1, j + 1, k);
  const float c001 = cell(g, i, j, k + 1), c101 = cell(g, i + 1, j, k + 1);
  const float c011 = cell(g, i, j + 1, k + 1), c111 = cell(g, i + 1, j + 1, k + 1);
  const float a = c000 * (1 - xd) + c100 * xd, b = c001 * (1 - xd) + c101 * xd;
  const float c = c010 * (1 - xd) + c110 * xd, e = c011 * (1 - xd) + c111 * xd;
  const float u = a * (1 - yd) + c * yd, v = b * (1 - yd) + e * yd;
  phi_out[p] = u * (1 - zd) + v * zd;
  const float ddx = (1 - yd) * (1 - zd) * (c100 - c000) + yd * (1 - zd) * (c110 - c010) + (1 - yd) * zd * (c101 - c001) + yd * zd * (c111 - c011);
  const float ddy = (1 - xd) * (1 - zd) * (c010 - c000) + xd * (1 - zd) * (c110 - c100) + (1 - xd) * zd * (c011 - c001) + xd * zd * (c111 - c101);
  const float ddz = (1 - xd) * (1 - yd) * (c001 - c000) + xd * (1 - yd) * (c101 - c100) + (1 - xd) * yd * (c011 - c010) + xd * yd * (c111 - c110);
  grad_out[p] = make_float3(ddx * g.inv_res, ddy * g.inv_res, ddz * g.inv_res);
}

}  // namespace

GpuTDF::GpuTDF(const Eigen::Vector3i& dims, const Eigen::Vector3d& origin, double resolution, double truncation, const std::vector<float>& host_tdf)
: dx_(dims.x()),
  dy_(dims.y()),
  dz_(dims.z()),
  ox_(origin.x()),
  oy_(origin.y()),
  oz_(origin.z()),
  res_(resolution),
  inv_res_(1.0 / resolution),
  mu_t_(truncation) {
  const size_t bytes = host_tdf.size() * sizeof(float);
  float* d = nullptr;
  check_cuda(cudaMalloc(&d, bytes), "cudaMalloc(grid)");
  check_cuda(cudaMemcpy(d, host_tdf.data(), bytes, cudaMemcpyHostToDevice), "cudaMemcpy(grid)");
  d_grid_ = d;
  spdlog::info("[TDF-Loc][TDF] uploaded grid TDF {}x{}x{} ({:.1f} MB) to the GPU", dx_, dy_, dz_, bytes / 1e6);
}

GpuTDF::~GpuTDF() {
  if (d_grid_) cudaFree(d_grid_);
  if (d_pts_) cudaFree(d_pts_);
  if (d_phi_) cudaFree(d_phi_);
  if (d_grad_) cudaFree(d_grad_);
}

GpuTDF::Ptr GpuTDF::from_cpu(const TDFPriorMap& cpu) {
  return std::make_shared<GpuTDF>(cpu.grid_dims(), cpu.grid_origin(), cpu.resolution(), cpu.truncation(), cpu.grid());
}

void GpuTDF::query(
  const std::vector<Eigen::Vector3d>& pts,
  const Eigen::Matrix3d& R,
  const Eigen::Vector3d& t,
  std::vector<float>& phi,
  std::vector<Eigen::Vector3f>& grad) const {
  const int n = static_cast<int>(pts.size());
  phi.resize(n);
  grad.resize(n);
  if (n == 0) return;

  if (static_cast<size_t>(n) > capacity_) {  // (re)allocate scratch
    if (d_pts_) cudaFree(d_pts_);
    if (d_phi_) cudaFree(d_phi_);
    if (d_grad_) cudaFree(d_grad_);
    float3* dp = nullptr;
    float* dphi = nullptr;
    float3* dg = nullptr;
    check_cuda(cudaMalloc(&dp, n * sizeof(float3)), "cudaMalloc(points)");
    check_cuda(cudaMalloc(&dphi, n * sizeof(float)), "cudaMalloc(phi)");
    check_cuda(cudaMalloc(&dg, n * sizeof(float3)), "cudaMalloc(grad)");
    d_pts_ = dp;
    d_phi_ = dphi;
    d_grad_ = dg;
    capacity_ = n;
  }

  std::vector<float3> hp(n);
  for (int i = 0; i < n; i++) {
    hp[i] = make_float3(static_cast<float>(pts[i].x()), static_cast<float>(pts[i].y()), static_cast<float>(pts[i].z()));
  }
  check_cuda(cudaMemcpy(d_pts_, hp.data(), n * sizeof(float3), cudaMemcpyHostToDevice), "cudaMemcpy(points)");

  const DevGrid g{
    static_cast<const float*>(d_grid_),
    dx_,
    dy_,
    dz_,
    static_cast<float>(ox_),
    static_cast<float>(oy_),
    static_cast<float>(oz_),
    static_cast<float>(inv_res_),
    static_cast<float>(mu_t_)};
  const Eigen::Matrix3f Rf = R.cast<float>();
  query_kernel<<<(n + 255) / 256, 256>>>(
    g,
    static_cast<const float3*>(d_pts_),
    n,
    Rf(0, 0),
    Rf(0, 1),
    Rf(0, 2),
    Rf(1, 0),
    Rf(1, 1),
    Rf(1, 2),
    Rf(2, 0),
    Rf(2, 1),
    Rf(2, 2),
    static_cast<float>(t.x()),
    static_cast<float>(t.y()),
    static_cast<float>(t.z()),
    static_cast<float*>(d_phi_),
    static_cast<float3*>(d_grad_));
  check_cuda(cudaGetLastError(), "query_kernel launch");
  check_cuda(cudaDeviceSynchronize(), "query_kernel");

  check_cuda(cudaMemcpy(phi.data(), d_phi_, n * sizeof(float), cudaMemcpyDeviceToHost), "cudaMemcpy(phi)");
  std::vector<float3> hg(n);
  check_cuda(cudaMemcpy(hg.data(), d_grad_, n * sizeof(float3), cudaMemcpyDeviceToHost), "cudaMemcpy(grad)");
  for (int i = 0; i < n; i++) {
    grad[i] = Eigen::Vector3f(hg[i].x, hg[i].y, hg[i].z);
  }
}

}  // namespace tdfloc
