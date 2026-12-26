// Sensor models of the simulation: message layouts, noise and missing values. No ROS in here.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <random>
#include <utility>
#include <vector>

namespace sim_adapter
{

constexpr float kNan = std::numeric_limits<float>::quiet_NaN();
constexpr float kInf = std::numeric_limits<float>::infinity();

// Normal noise from a table with a random start per block. Drawing 9 million values per second for
// the depth images one by one would cost a noticeable part of a CPU core.
class Noise
{
public:
  explicit Noise(uint32_t seed)
  : rng_(seed), table_(kSize)
  {
    std::normal_distribution<float> normal;
    for (auto & v : table_) {v = normal(rng_);}
  }
  float normal() {return table_[next_++ & (kSize - 1)];}
  void shuffle() {next_ = rng_();}
  float uniform() {return std::uniform_real_distribution<float>(0.f, 1.f)(rng_);}

private:
  static constexpr size_t kSize = 1u << 20;
  std::mt19937 rng_;
  std::vector<float> table_;
  size_t next_ = 0;
};

// std[i] is valid up to limits[i], the last one beyond
inline float step_std(float range, const std::vector<double> & limits, const std::vector<double> & std)
{
  for (size_t i = 0; i < limits.size(); ++i) {
    if (range < limits[i]) {return static_cast<float>(std[i]);}
  }
  return static_cast<float>(std.back());
}

struct ScanParams
{
  size_t rays = 720;
  double angle_min = -3.12414;
  double angle_increment = 0.0087145;
  double near = 0.05;
  double far = 12.0;
  double dropout = 0.0;
  std::vector<double> noise_limits{0.5, 1.0, 2.0};
  std::vector<double> noise_std{0.0008, 0.0011, 0.0034, 0.015};
};

// Resamples a full turn with any start angle and direction to the layout of the real driver
inline std::vector<float> convert_scan(
  const std::vector<float> & in, double in_min, double in_increment, const ScanParams & p, Noise & noise)
{
  std::vector<float> out(p.rays, kInf);
  const long n = static_cast<long>(in.size());
  if (n == 0 || in_increment == 0.0) {return out;}
  const double turn = 2 * M_PI / std::abs(in_increment);   // samples per turn, not always whole
  for (size_t i = 0; i < p.rays; ++i) {
    const double angle = p.angle_min + static_cast<double>(i) * p.angle_increment;
    double k = std::fmod((angle - in_min) / in_increment, turn);
    if (k < 0) {k += turn;}
    long j = std::lround(k);
    if (j >= n) {
      // Between the last sample and the first one of the next turn
      if (turn - k <= 0.5 + 1e-6) {j = 0;} else if (k - (n - 1) <= 0.75) {j = n - 1;} else {continue;}
    }
    const float r = in[j];
    if (!std::isfinite(r) || r < p.near || r > p.far) {continue;}
    if (p.dropout > 0 && noise.uniform() < p.dropout) {continue;}
    out[i] = r + noise.normal() * step_std(r, p.noise_limits, p.noise_std);
  }
  return out;
}

struct TofParams
{
  size_t zones = 8;
  size_t rays_per_zone = 5;
  double fov = M_PI / 4;
  double near = 0.02;
  double far = 4.0;
  double min_hit_fraction = 0.2;
  bool strongest = false;
  double strongest_bin = 0.05;
  std::vector<double> noise_limits{0.2, 0.4};
  std::vector<double> noise_std{0.002, 0.005, 0.006};
  double dropout_per_m = 0.05;
  double dropout_max = 0.5;
  size_t blank_rows = 0;
};

// One zone reports one distance. weight = expected signal of each hit (cos(incidence) / d^2)
inline float zone_distance(
  std::vector<std::pair<float, float>> & hits, size_t rays, const TofParams & p)
{
  if (hits.empty() || static_cast<double>(hits.size()) < p.min_hit_fraction * static_cast<double>(rays)) {
    return kNan;
  }
  std::sort(hits.begin(), hits.end());
  if (!p.strongest) {
    const size_t m = hits.size() / 2;
    return hits.size() % 2 ? hits[m].first : (hits[m - 1].first + hits[m].first) / 2;
  }
  float best = -1.f, result = kNan;
  for (size_t i = 0; i < hits.size(); ++i) {
    float weight = 0.f, sum = 0.f;
    for (size_t j = i; j < hits.size() && hits[j].first - hits[i].first <= p.strongest_bin; ++j) {
      weight += hits[j].second;
      sum += hits[j].second * hits[j].first;
    }
    if (weight > best) {best = weight; result = sum / weight;}
  }
  return result;
}

// depth: (zones * rays_per_zone)^2 z distances, row = angle a. Returns x y z per zone, row by row.
inline std::vector<float> convert_tof(const float * depth, const TofParams & p, Noise & noise)
{
  const size_t n = p.zones * p.rays_per_zone;
  std::vector<float> out(p.zones * p.zones * 3, kNan);
  std::vector<std::pair<float, float>> hits;
  for (size_t row = 0; row < p.zones; ++row) {
    const double a = ((row + 0.5) / p.zones - 0.5) * p.fov;
    if (row >= p.zones - std::min(p.blank_rows, p.zones)) {continue;}   // a grows upwards
    for (size_t col = 0; col < p.zones; ++col) {
      const double b = ((col + 0.5) / p.zones - 0.5) * p.fov;
      hits.clear();
      for (size_t i = row * p.rays_per_zone; i < (row + 1) * p.rays_per_zone; ++i) {
        for (size_t j = col * p.rays_per_zone; j < (col + 1) * p.rays_per_zone; ++j) {
          const float d = depth[i * n + j];
          if (std::isfinite(d) && d >= p.near && d <= p.far) {hits.emplace_back(d, 1.f / (d * d));}
        }
      }
      float d = zone_distance(hits, p.rays_per_zone * p.rays_per_zone, p);
      if (std::isnan(d)) {continue;}
      if (noise.uniform() < std::min(p.dropout_max, p.dropout_per_m * d)) {continue;}
      d += noise.normal() * step_std(d, p.noise_limits, p.noise_std);
      float * point = &out[(row * p.zones + col) * 3];
      point[0] = static_cast<float>(-d * std::sin(a));
      point[1] = static_cast<float>(d * std::sin(b));
      point[2] = d;
    }
  }
  return out;
}

struct DepthParams
{
  bool stereo = true;
  double min = 0.15;
  double max = 10.0;
  double focal = 384.909;
  double baseline = 0.0502;
  double noise_px = 0.08;
  double step_px = 0.03125;
};

// Meters to 16 bit millimeters, 0 = invalid. The stereo model adds disparity noise and steps, and
// removes what the right camera cannot see (the shadow at the left edge of near things).
inline void convert_depth(
  const float * in, size_t width, size_t height, const DepthParams & p, Noise & noise, uint16_t * out)
{
  const float fb = static_cast<float>(p.focal * p.baseline);
  const float step = static_cast<float>(p.step_px), sigma = static_cast<float>(p.noise_px);
  const float zmin = static_cast<float>(p.min), zmax = static_cast<float>(std::min(p.max, 65.0));
  noise.shuffle();
  for (size_t v = 0; v < height; ++v) {
    float seen = std::numeric_limits<float>::max();     // smallest column of the right image so far
    for (size_t u = width; u-- > 0; ) {
      float z = in[v * width + u];
      uint16_t & o = out[v * width + u];
      o = 0;
      if (!(z > 0.f) || !std::isfinite(z)) {continue;}
      if (p.stereo) {
        float disparity = fb / z;
        const float right = static_cast<float>(u) - disparity;
        const bool hidden = right > seen + 0.5f;
        seen = std::min(seen, right);
        if (hidden || right < 0.f) {continue;}
        disparity += sigma * noise.normal();
        if (step > 0.f) {disparity = std::round(disparity / step) * step;}
        if (disparity <= 0.f) {continue;}
        z = fb / disparity;
      }
      if (z < zmin || z > zmax) {continue;}
      o = static_cast<uint16_t>(std::lround(z * 1000.f));
    }
  }
}

struct ImuParams
{
  double accel_std = 0.013;
  double gyro_density = 0.000244;
  double gyro_walk = 0.0000194;
  std::vector<double> gyro_bias{0.0, 0.0, 0.0};
};

class GyroNoise
{
public:
  GyroNoise(const ImuParams & p, double rate)
  : std_(p.gyro_density * std::sqrt(rate)), walk_(p.gyro_walk / std::sqrt(rate)), bias_(p.gyro_bias) {}
  double apply(double value, size_t axis, Noise & noise)
  {
    bias_[axis] += walk_ * noise.normal();
    return value + bias_[axis] + std_ * noise.normal();
  }

private:
  double std_, walk_;
  std::vector<double> bias_;
};

}  // namespace sim_adapter
