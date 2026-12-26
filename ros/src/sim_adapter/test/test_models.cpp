#include <gtest/gtest.h>

#include "sim_adapter/models.hpp"

using namespace sim_adapter;  // NOLINT

namespace
{
ScanParams quiet_scan()
{
  ScanParams p;
  p.noise_std = {0, 0, 0, 0};
  return p;
}
double std_of(const std::vector<double> & v)
{
  double mean = 0, sum = 0;
  for (double x : v) {mean += x / v.size();}
  for (double x : v) {sum += (x - mean) * (x - mean);}
  return std::sqrt(sum / v.size());
}
}  // namespace

// Range = 5 + angle: every output ray must have the value of its own angle
class ScanLayout : public testing::TestWithParam<std::tuple<double, int, int>> {};
TEST_P(ScanLayout, KeepsAngles)
{
  const auto [start, count, direction] = GetParam();
  const double inc = direction * 2 * M_PI / count;
  std::vector<float> in(count);
  for (int i = 0; i < count; ++i) {
    in[i] = static_cast<float>(5 + std::remainder(start + i * inc, 2 * M_PI));
  }
  Noise noise(1);
  const auto p = quiet_scan();
  const auto out = convert_scan(in, start, inc, p, noise);
  ASSERT_EQ(out.size(), 720u);
  for (size_t i = 2; i + 2 < out.size(); ++i) {
    EXPECT_NEAR(out[i] - 5, p.angle_min + i * p.angle_increment, 0.51 * std::abs(inc) + 1e-4) << i;
  }
}
INSTANTIATE_TEST_SUITE_P(
  Layouts, ScanLayout, testing::Values(
    std::make_tuple(-M_PI, 720, 1), std::make_tuple(0.0, 720, 1), std::make_tuple(M_PI, 720, -1),
    std::make_tuple(1.234, 1000, -1), std::make_tuple(-M_PI, 3600, 1)));

TEST(Scan, NoReturnIsInf)
{
  Noise noise(1);
  std::vector<float> in(720, 0.03f);      // nearer than the near limit
  in[100] = -1.f;
  in[200] = kNan;
  in[300] = 13.f;
  for (float r : convert_scan(in, -M_PI, 2 * M_PI / 720, quiet_scan(), noise)) {EXPECT_EQ(r, kInf);}
  EXPECT_EQ(convert_scan({}, 0, 0.1, quiet_scan(), noise).size(), 720u);
}

TEST(Scan, NoiseGrowsWithRange)
{
  Noise noise(1);
  for (const auto & [range, expected] : {std::pair{0.3f, 0.0008}, {1.5f, 0.0034}, {3.f, 0.015}}) {
    std::vector<double> values;
    for (int k = 0; k < 20; ++k) {
      for (float r : convert_scan(std::vector<float>(720, range), -M_PI, 2 * M_PI / 720, ScanParams(), noise)) {
        values.push_back(r);
      }
    }
    EXPECT_NEAR(std_of(values) / expected, 1.0, 0.05);
  }
}

TEST(Tof, LayoutOfTheDriver)
{
  TofParams p;
  p.noise_std = {0, 0, 0};
  p.dropout_per_m = 0;
  Noise noise(1);
  const std::vector<float> depth(1600, 0.5f);
  const auto out = convert_tof(depth.data(), p, noise);
  ASSERT_EQ(out.size(), 192u);
  const double a = 3.5 * 5.625 * M_PI / 180;
  EXPECT_NEAR(out[0], 0.5 * std::sin(a), 1e-6);          // first zone: x down, y right
  EXPECT_NEAR(out[1], -0.5 * std::sin(a), 1e-6);
  EXPECT_FLOAT_EQ(out[2], 0.5f);
  EXPECT_NEAR(out[7 * 3 + 1], 0.5 * std::sin(a), 1e-6);  // end of the first row: y left
}

TEST(Tof, MissingAndBlankZones)
{
  TofParams p;
  p.dropout_per_m = 0;
  p.blank_rows = 2;
  Noise noise(1);
  std::vector<float> depth(1600, kInf);
  for (int i = 0; i < 4; ++i) {depth[i] = 0.3f;}         // 4 of 25 rays: below 20 %
  for (int i = 5; i < 10; ++i) {depth[i] = 0.3f;}        // 5 of 25
  for (int i = 1560; i < 1600; ++i) {depth[i] = 0.3f;}   // upper rows are blank
  const auto out = convert_tof(depth.data(), p, noise);
  EXPECT_TRUE(std::isnan(out[2]));
  EXPECT_NEAR(out[5], 0.3, 0.03);
  for (size_t i = 6 * 8 * 3; i < out.size(); ++i) {EXPECT_TRUE(std::isnan(out[i]));}
}

TEST(Tof, StrongestPrefersTheNearGroup)
{
  TofParams p;
  std::vector<std::pair<float, float>> hits;
  for (int i = 0; i < 10; ++i) {hits.emplace_back(0.3f, 1 / 0.09f);}
  for (int i = 0; i < 15; ++i) {hits.emplace_back(1.0f, 1.f);}
  EXPECT_FLOAT_EQ(zone_distance(hits, 25, p), 1.0f);
  p.strongest = true;
  EXPECT_NEAR(zone_distance(hits, 25, p), 0.3f, 1e-5);
}

TEST(Tof, DropoutRate)
{
  TofParams p;
  p.dropout_per_m = 0.1;
  Noise noise(1);
  const std::vector<float> depth(1600, 2.f);
  int nan = 0;
  for (int k = 0; k < 200; ++k) {
    const auto out = convert_tof(depth.data(), p, noise);
    for (size_t i = 2; i < out.size(); i += 3) {nan += std::isnan(out[i]);}
  }
  EXPECT_NEAR(nan / (200.0 * 64), 0.2, 0.02);
}

TEST(Depth, IdealIsMillimeters)
{
  DepthParams p;
  p.stereo = false;
  Noise noise(1);
  const std::vector<float> in{1.2345f, 0.1f, kInf, kNan, 0.f, 12.f};
  std::vector<uint16_t> out(6);
  convert_depth(in.data(), 6, 1, p, noise, out.data());
  EXPECT_EQ(out, (std::vector<uint16_t>{1235, 0, 0, 0, 0, 0}));
}

TEST(Depth, StereoShadowIsLeftOfNearThings)
{
  DepthParams p;
  p.noise_px = 0;
  Noise noise(1);
  std::vector<float> in(640, 3.f);
  for (int u = 300; u < 400; ++u) {in[u] = 0.5f;}
  std::vector<uint16_t> out(640);
  convert_depth(in.data(), 640, 1, p, noise, out.data());
  const int shadow = static_cast<int>(384.909 * 0.0502 * (1 / 0.5 - 1 / 3.0));   // 32 px
  EXPECT_NE(out[300 - shadow - 3], 0);
  for (int u = 300 - shadow + 2; u < 299; ++u) {EXPECT_EQ(out[u], 0) << u;}
  EXPECT_NEAR(out[350], 500, 2);
  EXPECT_NE(out[401], 0);
}

TEST(Depth, NoiseGrowsQuadratically)
{
  DepthParams p;
  Noise noise(1);
  for (double z : {1.0, 2.0}) {
    std::vector<float> in(640 * 100, static_cast<float>(z));
    std::vector<uint16_t> out(in.size());
    convert_depth(in.data(), 640, 100, p, noise, out.data());
    std::vector<double> values;
    for (auto v : out) {if (v) {values.push_back(v / 1000.0);}}
    EXPECT_NEAR(std_of(values), 0.08 * z * z / (384.909 * 0.0502), 0.15 * 0.0041 * z * z);
  }
}

TEST(Imu, GyroBiasAndNoise)
{
  ImuParams p;
  p.gyro_bias = {0.01, 0, 0};
  Noise noise(1);
  GyroNoise gyro(p, 180);
  std::vector<double> values;
  double sum = 0;
  for (int i = 0; i < 1800; ++i) {values.push_back(gyro.apply(0.5, 0, noise)); sum += values.back();}
  EXPECT_NEAR(sum / 1800, 0.51, 0.002);
  EXPECT_NEAR(std_of(values), 0.000244 * std::sqrt(180), 0.0005);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
