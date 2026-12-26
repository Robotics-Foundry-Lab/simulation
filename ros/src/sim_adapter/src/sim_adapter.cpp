// Turns the raw topics of the simulator into the topics of the robot's sensor drivers (section 2.1 of
// ISAAC_SIM_PLAN.md): same names, frames, encodings, rates and QoS, with noise and missing values.
//
//   /sim/scan                    -> /scan_raw
//   /sim/tof_hits (32FC1, z)     -> /pointcloud
//   /sim/imu (optical frame)     -> /camera0/gyro/sample, /camera0/accel/sample
//   /sim/camera0/infra_1,2       -> /camera0/realsense_splitter_node/output/infra_1,2 + camera_info
//   /sim/camera0/depth (32FC1)   -> /camera0/realsense_splitter_node/output/depth + camera_info
//   /sim/camera0/color           -> /camera0/color/image_raw (+ compressed) + camera_info
// and the transforms below camera0_link, which the RealSense driver sends on the robot.
//
// Parameters: launch/sim_adapter.launch.py fills them from config/sensors.yaml.

#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <image_transport/image_transport.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/static_transform_broadcaster.h>

#include "sim_adapter/models.hpp"

using geometry_msgs::msg::TransformStamped;
using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;
using sensor_msgs::msg::Imu;
using sensor_msgs::msg::LaserScan;
using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

namespace sim_adapter
{

class SimAdapter : public rclcpp::Node
{
public:
  SimAdapter()
  : Node("sim_adapter"),
    noise_(static_cast<uint32_t>(declare_parameter("noise_seed", 1))),
    gyro_noise_(imu_params(), declare_parameter("gyro_rate", 180.0))
  {
    // The simulator publishes reliably with a short queue; here nothing may be lost on top of that
    const auto in = rclcpp::QoS(rclcpp::KeepLast(5));
    const auto sensor = rclcpp::SensorDataQoS();
    const auto reliable = rclcpp::QoS(rclcpp::KeepLast(10));
    camera_ = declare_parameter("camera", "camera0");
    setup_scan(in, reliable);
    setup_tof(in, sensor);
    setup_imu(in, sensor);
    setup_cameras(in, sensor, reliable);
    send_transforms();
    RCLCPP_INFO(get_logger(), "Simulated sensors: waiting for /sim/... topics");
  }

private:
  using Doubles = std::vector<double>;

  void setup_scan(const rclcpp::QoS & in, const rclcpp::QoS & out)
  {
    scan_.rays = declare_parameter("lidar.rays", 720);
    scan_.angle_min = declare_parameter("lidar.angle_min", scan_.angle_min);
    scan_.angle_increment = declare_parameter("lidar.angle_increment", scan_.angle_increment);
    scan_.near = declare_parameter("lidar.near", scan_.near);
    scan_.far = declare_parameter("lidar.far", scan_.far);
    scan_.dropout = declare_parameter("lidar.dropout", scan_.dropout);
    scan_.noise_limits = declare_parameter("lidar.noise_limits", scan_.noise_limits);
    scan_.noise_std = declare_parameter("lidar.noise_std", scan_.noise_std);
    const auto frame = declare_parameter("lidar.frame", "laser");
    const double angle_max = declare_parameter("lidar.angle_max", 3.14159);
    const double range_min = declare_parameter("lidar.range_min", 0.15);
    const double range_max = declare_parameter("lidar.range_max", 16.0);
    const double scan_time = declare_parameter("lidar.scan_time", 0.1);
    scan_pub_ = create_publisher<LaserScan>("/scan_raw", out);
    scan_sub_ = create_subscription<LaserScan>(
      "/sim/scan", in, [=](LaserScan::ConstSharedPtr msg) {
        LaserScan m;
        m.header.stamp = msg->header.stamp;
        m.header.frame_id = frame;
        m.angle_min = static_cast<float>(scan_.angle_min);
        m.angle_max = static_cast<float>(angle_max);
        m.angle_increment = static_cast<float>(scan_.angle_increment);
        m.scan_time = static_cast<float>(scan_time);
        m.time_increment = static_cast<float>(scan_time / static_cast<double>(scan_.rays - 1));
        m.range_min = static_cast<float>(range_min);
        m.range_max = static_cast<float>(range_max);
        m.ranges = convert_scan(msg->ranges, msg->angle_min, msg->angle_increment, scan_, noise_);
        m.intensities.resize(m.ranges.size());
        for (size_t i = 0; i < m.ranges.size(); ++i) {
          m.intensities[i] = std::isfinite(m.ranges[i]) ? 47.f : 0.f;
        }
        scan_pub_->publish(m);
      });
  }

  void setup_tof(const rclcpp::QoS & in, const rclcpp::QoS & out)
  {
    tof_.zones = declare_parameter("tof.zones", 8);
    tof_.rays_per_zone = declare_parameter("tof.rays_per_zone", 5);
    tof_.fov = declare_parameter("tof.fov_deg", 45.0) * M_PI / 180.0;
    tof_.near = declare_parameter("tof.near", tof_.near);
    tof_.far = declare_parameter("tof.far", tof_.far);
    tof_.min_hit_fraction = declare_parameter("tof.min_hit_fraction", tof_.min_hit_fraction);
    tof_.strongest = declare_parameter("tof.method", "median") == "strongest";
    tof_.strongest_bin = declare_parameter("tof.strongest_bin", tof_.strongest_bin);
    tof_.noise_limits = declare_parameter("tof.noise_limits", tof_.noise_limits);
    tof_.noise_std = declare_parameter("tof.noise_std", tof_.noise_std);
    tof_.dropout_per_m = declare_parameter("tof.dropout_per_m", tof_.dropout_per_m);
    tof_.dropout_max = declare_parameter("tof.dropout_max", tof_.dropout_max);
    tof_.blank_rows = declare_parameter("tof.outdoor_blank_rows", 0);
    const auto frame = declare_parameter("tof.frame", "tof_frame");
    tof_pub_ = create_publisher<PointCloud2>("/pointcloud", out);
    tof_sub_ = create_subscription<Image>(
      "/sim/tof_hits", in, [=](Image::ConstSharedPtr msg) {
        const size_t n = tof_.zones * tof_.rays_per_zone;
        if (!check(*msg, "32FC1", n, n)) {return;}
        const auto points =
        convert_tof(reinterpret_cast<const float *>(msg->data.data()), tof_, noise_);
        PointCloud2 m;
        m.header.stamp = msg->header.stamp;
        m.header.frame_id = frame;
        m.height = m.width = static_cast<uint32_t>(tof_.zones);
        for (uint32_t i = 0; i < 3; ++i) {
          PointField f;
          f.name = std::string(1, "xyz"[i]);
          f.offset = 4 * i;
          f.datatype = PointField::FLOAT32;
          f.count = 1;
          m.fields.push_back(f);
        }
        m.point_step = 12;
        m.row_step = m.point_step * m.width;
        m.is_dense = false;
        const auto * bytes = reinterpret_cast<const uint8_t *>(points.data());
        m.data.assign(bytes, bytes + points.size() * sizeof(float));
        tof_pub_->publish(m);
      });
  }

  ImuParams imu_params()
  {
    ImuParams p;
    accel_std_ = declare_parameter("imu.accel_std", p.accel_std);
    p.gyro_density = declare_parameter("imu.gyro_noise_density", p.gyro_density);
    p.gyro_walk = declare_parameter("imu.gyro_random_walk", p.gyro_walk);
    p.gyro_bias = declare_parameter("imu.gyro_bias", p.gyro_bias);
    return p;
  }

  void setup_imu(const rclcpp::QoS & in, const rclcpp::QoS & out)
  {
    const auto every = static_cast<uint64_t>(declare_parameter("accel_every", 3));
    gyro_pub_ = create_publisher<Imu>("/" + camera_ + "/gyro/sample", out);
    accel_pub_ = create_publisher<Imu>("/" + camera_ + "/accel/sample", out);
    auto in_deep = in;
    imu_sub_ = create_subscription<Imu>(
      "/sim/imu", in_deep.keep_last(50), [=](Imu::ConstSharedPtr msg) {
        Imu m;
        m.header.stamp = msg->header.stamp;
        m.orientation_covariance[0] = -1.0;                  // no orientation, like the real driver
        if (imu_count_++ % every == 0) {
          m.header.frame_id = camera_ + "_accel_optical_frame";
          m.linear_acceleration.x = msg->linear_acceleration.x + accel_std_ * noise_.normal();
          m.linear_acceleration.y = msg->linear_acceleration.y + accel_std_ * noise_.normal();
          m.linear_acceleration.z = msg->linear_acceleration.z + accel_std_ * noise_.normal();
          for (int i : {0, 4, 8}) {m.linear_acceleration_covariance[i] = 0.01;}
          accel_pub_->publish(m);
          m.linear_acceleration = Imu().linear_acceleration;
          m.linear_acceleration_covariance = Imu().linear_acceleration_covariance;
        }
        m.header.frame_id = camera_ + "_gyro_optical_frame";
        m.angular_velocity.x = gyro_noise_.apply(msg->angular_velocity.x, 0, noise_);
        m.angular_velocity.y = gyro_noise_.apply(msg->angular_velocity.y, 1, noise_);
        m.angular_velocity.z = gyro_noise_.apply(msg->angular_velocity.z, 2, noise_);
        for (int i : {0, 4, 8}) {m.angular_velocity_covariance[i] = 0.01;}
        gyro_pub_->publish(m);
      });
  }

  // k: width, height, fx, fy, cx, cy
  CameraInfo camera_info(const std::string & name, const std::string & frame, double baseline = 0.0)
  {
    const auto k = declare_parameter(name, Doubles{640, 480, 384.909, 384.909, 320, 240});
    CameraInfo c;
    c.header.frame_id = camera_ + "_" + frame + "_optical_frame";
    c.width = static_cast<uint32_t>(k.at(0));
    c.height = static_cast<uint32_t>(k.at(1));
    c.distortion_model = "plumb_bob";
    c.d.assign(5, 0.0);
    c.k = {k.at(2), 0, k.at(4), 0, k.at(3), k.at(5), 0, 0, 1};
    c.r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    c.p = {k.at(2), 0, k.at(4), -k.at(2) * baseline, 0, k.at(3), k.at(5), 0, 0, 0, 1, 0};
    return c;
  }

  void setup_cameras(const rclcpp::QoS & in, const rclcpp::QoS & sensor, const rclcpp::QoS & reliable)
  {
    baseline_ = declare_parameter("baseline", 0.0502);
    const std::string sim = "/sim/" + camera_ + "/", out = "/" + camera_ + "/";
    const std::string splitter = out + "realsense_splitter_node/output/";
    infra_info_[0] = camera_info("infra1_info", "infra1");
    infra_info_[1] = camera_info("infra2_info", "infra2", baseline_);
    depth_info_ = camera_info("depth_info", "depth");
    for (const auto & p : declare_parameter("color_profiles", std::vector<std::string>{"640x480"})) {
      color_infos_.push_back(camera_info("color_info." + p, "color"));
    }
    for (int i : {0, 1}) {
      const std::string n = std::to_string(i + 1);
      infra_pub_[i] = create_publisher<Image>(splitter + "infra_" + n, sensor);
      infra_info_pub_[i] = create_publisher<CameraInfo>(out + "infra" + n + "/camera_info", sensor);
      infra_sub_[i] = create_subscription<Image>(
        sim + "infra_" + n, in, [this, i](Image::UniquePtr msg) {
          auto & info = infra_info_[i];
          if (!check(*msg, "mono8", info.width, info.height)) {return;}
          info.header.stamp = msg->header.stamp;
          msg->header.frame_id = info.header.frame_id;
          infra_info_pub_[i]->publish(info);
          infra_pub_[i]->publish(std::move(msg));
        });
    }
    depth_.stereo = declare_parameter("depth.model", "stereo") == "stereo";
    depth_.min = declare_parameter("depth.min", depth_.min);
    depth_.max = declare_parameter("depth.max", depth_.max);
    depth_.noise_px = declare_parameter("depth.disparity_noise_px", depth_.noise_px);
    depth_.step_px = declare_parameter("depth.disparity_step_px", depth_.step_px);
    depth_.focal = depth_info_.k[0];
    depth_.baseline = baseline_;
    depth_pub_ = create_publisher<Image>(splitter + "depth", sensor);
    depth_info_pub_ = create_publisher<CameraInfo>(out + "depth/camera_info", sensor);
    depth_sub_ = create_subscription<Image>(
      sim + "depth", in, [this](Image::ConstSharedPtr msg) {
        if (!check(*msg, "32FC1", depth_info_.width, depth_info_.height)) {return;}
        depth_info_.header.stamp = msg->header.stamp;
        auto m = std::make_unique<Image>();
        m->header = depth_info_.header;
        m->width = msg->width;
        m->height = msg->height;
        m->encoding = "16UC1";
        m->step = m->width * 2;
        m->data.resize(m->step * m->height);
        convert_depth(
          reinterpret_cast<const float *>(msg->data.data()), m->width, m->height, depth_, noise_,
          reinterpret_cast<uint16_t *>(m->data.data()));
        depth_info_pub_->publish(depth_info_);
        depth_pub_->publish(std::move(m));
      });
    color_pub_ = image_transport::create_publisher(this, out + "color/image_raw",
        reliable.get_rmw_qos_profile());
    color_info_pub_ = create_publisher<CameraInfo>(out + "color/camera_info", reliable);
    color_sub_ = create_subscription<Image>(
      sim + "color", in, [this](Image::UniquePtr msg) {
        // The size of the image tells which profile the simulator renders now
        auto * info = &color_infos_.front();
        for (auto & c : color_infos_) {
          if (c.width == msg->width && c.height == msg->height) {info = &c;}
        }
        if (!check(*msg, "rgb8", info->width, info->height)) {return;}
        info->header.stamp = msg->header.stamp;
        msg->header.frame_id = info->header.frame_id;
        color_info_pub_->publish(*info);
        color_pub_.publish(*msg);
      });
  }

  bool check(const Image & m, const std::string & encoding, size_t width, size_t height)
  {
    const size_t bytes = encoding == "mono8" ? 1 : encoding == "rgb8" ? 3 : 4;
    if (m.encoding == encoding && m.width == width && m.height == height && !m.is_bigendian &&
      m.data.size() == width * height * bytes)
    {
      return true;
    }
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 5000, "Expected %s %zux%zu, got %s %ux%u: is the simulator running "
      "with the same config?", encoding.c_str(), width, height, m.encoding.c_str(), m.width, m.height);
    return false;
  }

  void send_transforms()
  {
    const auto color = declare_parameter("color_transform", Doubles{0, 0, 0, 0, 0, 0, 1});
    const auto imu = declare_parameter("imu_translation", Doubles{0, 0, 0});
    std::vector<TransformStamped> all;
    const auto add = [&](const std::string & parent, const std::string & child, const Doubles & t) {
        TransformStamped m;
        m.header.stamp = rclcpp::Time(0);
        m.header.frame_id = camera_ + "_" + parent;
        m.child_frame_id = camera_ + "_" + child;
        m.transform.translation.x = t.at(0);
        m.transform.translation.y = t.at(1);
        m.transform.translation.z = t.at(2);
        m.transform.rotation.x = t.at(3);
        m.transform.rotation.y = t.at(4);
        m.transform.rotation.z = t.at(5);
        m.transform.rotation.w = t.at(6);
        all.push_back(m);
      };
    const auto sensor = [&](const std::string & name, const Doubles & t) {
        add("link", name + "_frame", t);
        add(name + "_frame", name + "_optical_frame", {0, 0, 0, -0.5, 0.5, -0.5, 0.5});
      };
    sensor("depth", {0, 0, 0, 0, 0, 0, 1});
    sensor("infra1", {0, 0, 0, 0, 0, 0, 1});
    sensor("infra2", {0, -baseline_, 0, 0, 0, 0, 1});
    sensor("color", color);
    sensor("gyro", {imu.at(0), imu.at(1), imu.at(2), 0, 0, 0, 1});
    sensor("accel", {imu.at(0), imu.at(1), imu.at(2), 0, 0, 0, 1});
    tf_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
    tf_->sendTransform(all);
  }

  std::string camera_;
  double accel_std_ = 0.0, baseline_ = 0.0502;
  uint64_t imu_count_ = 0;
  Noise noise_;
  GyroNoise gyro_noise_;
  ScanParams scan_;
  TofParams tof_;
  DepthParams depth_;
  CameraInfo infra_info_[2], depth_info_;
  std::vector<CameraInfo> color_infos_;

  rclcpp::Subscription<LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<Image>::SharedPtr tof_sub_, infra_sub_[2], depth_sub_, color_sub_;
  rclcpp::Subscription<Imu>::SharedPtr imu_sub_;
  rclcpp::Publisher<LaserScan>::SharedPtr scan_pub_;
  rclcpp::Publisher<PointCloud2>::SharedPtr tof_pub_;
  rclcpp::Publisher<Imu>::SharedPtr gyro_pub_, accel_pub_;
  rclcpp::Publisher<Image>::SharedPtr infra_pub_[2], depth_pub_;
  rclcpp::Publisher<CameraInfo>::SharedPtr infra_info_pub_[2], depth_info_pub_, color_info_pub_;
  image_transport::Publisher color_pub_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> tf_;
};

}  // namespace sim_adapter

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<sim_adapter::SimAdapter>());
  rclcpp::shutdown();
  return 0;
}
