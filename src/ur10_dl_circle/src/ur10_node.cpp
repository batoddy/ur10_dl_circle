// Çember üzerindeki noktaları hesaplar, her nokta için eklem açılarını bulur (ileride: derin öğrenme
// ağı) ve hepsini tek bir JointTrajectory mesajı olarak controller'a gönderir. MoveIt kullanmaz.
//
//   okur:   /joint_states                                          (sensor_msgs/msg/JointState)
//   yazar:  /scaled_joint_trajectory_controller/joint_trajectory  (trajectory_msgs/msg/JointTrajectory)
//           /sphere_trajectory/markers                            (RViz'de hedef çember, mevcut display)

#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "ur10_dl_circle/ik_weights.hpp"

using namespace std::chrono_literals;
using Joints = std::array<double, 6>;

// Controller'ın beklediği eklem sırası. /joint_states'teki sıra bundan farklı (alfabetik).
const std::array<std::string, 6> kJointNames = {
  "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
  "wrist_1_joint",      "wrist_2_joint",       "wrist_3_joint"};
// Eklem hız limitleri (rad/s), URDF'ten
const Joints kMaxVelocity = {2.0944, 2.0944, 3.1416, 3.1416, 3.1416, 3.1416};

struct TipPose
{
  Eigen::Vector3d position;
  Eigen::Quaterniond orientation;
};

// sphere_trajectory.cpp'deki Circle ile aynı: çember, küre merkezinden geçen ve world X ekseni
// etrafında tilt kadar eğilmiş düzlemde yatıyor.
struct Circle
{
  Eigen::Vector3d center, u, v, n;
  double radius;

  Circle(const Eigen::Vector3d& c, double r, double tilt_rad) : center(c), radius(r)
  {
    u = Eigen::Vector3d::UnitX();
    v = Eigen::Vector3d(0.0, std::cos(tilt_rad), std::sin(tilt_rad));
    n = u.cross(v);
  }

  // phi açısındaki hedef. l_tip eksenleri: y = merkezden dışarı, z = -n, x = teğet
  TipPose at(double phi) const
  {
    const Eigen::Vector3d radial = std::cos(phi) * u + std::sin(phi) * v;
    Eigen::Matrix3d rot;
    rot.col(1) = radial;
    rot.col(2) = -n;
    rot.col(0) = rot.col(1).cross(rot.col(2));
    return {center + radius * radial, Eigen::Quaterniond(rot)};
  }
};

// Bir katman: out = W * in + b   (W satır satır yazılı: rows × in.size())
std::vector<float> layer(const float* W, const float* b, const std::vector<float>& in, int rows)
{
  std::vector<float> out(rows);
  for (int i = 0; i < rows; ++i)
  {
    float sum = b[i];
    for (size_t j = 0; j < in.size(); ++j)
      sum += W[i * in.size() + j] * in[j];
    out[i] = sum;
  }
  return out;
}

float silu(float v) { return v / (1.0f + std::exp(-v)); }

// Derin öğrenme ağı (dl_ik/model.py ile aynı hesap, ağırlıklar ik_weights.hpp'de)
// Girdi : l_tip'in hedef pozu (world frame) + bir önceki eklem açıları
// Çıktı : kJointNames sırasıyla 6 eklem açısı (radyan)
Joints networkIK(const TipPose& target, const Joints& q_prev)
{
  // 1) Pozu 9 sayıya çevir: konum + döndürme matrisinin 1. ve 2. sütunu (fk.py'deki pose_features)
  const Eigen::Matrix3d R = target.orientation.toRotationMatrix();
  const Eigen::Vector3d& p = target.position;
  std::vector<float> x = {(float)p.x(),   (float)p.y(),   (float)p.z(),
                          (float)R(0, 0), (float)R(1, 0), (float)R(2, 0),
                          (float)R(0, 1), (float)R(1, 1), (float)R(2, 1)};

  // 2) Normalize et
  for (int i = 0; i < 9; ++i)
    x[i] = (x[i] - X_MEAN[i]) / X_STD[i];

  // 3) 4 gizli katman (SiLU) + çıkış katmanı → 12 sayı: 6 sin, 6 cos
  x = layer(LAYER1_W, LAYER1_B, x, 512);
  for (float& v : x) v = silu(v);
  x = layer(LAYER2_W, LAYER2_B, x, 512);
  for (float& v : x) v = silu(v);
  x = layer(LAYER3_W, LAYER3_B, x, 512);
  for (float& v : x) v = silu(v);
  x = layer(LAYER4_W, LAYER4_B, x, 512);
  for (float& v : x) v = silu(v);
  x = layer(OUTPUT_W, OUTPUT_B, x, 12);

  // 4) sin/cos → açı, sonra önceki açıya en yakın 2π katına kaydır (robot boşuna tam tur dönmesin)
  Joints q;
  for (int j = 0; j < 6; ++j)
  {
    double a = std::atan2(x[j], x[6 + j]);
    while (a - q_prev[j] > M_PI) a -= 2 * M_PI;
    while (a - q_prev[j] < -M_PI) a += 2 * M_PI;
    q[j] = a;
  }
  return q;
}

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("dl_circle");
  const auto log = node->get_logger();

  // 1) Çember parametreleri: Gazebo'daki halkayla AYNI değerler verilmeli
  const Eigen::Vector3d center(node->declare_parameter("center_x", 0.6),
                               node->declare_parameter("center_y", 0.0),
                               node->declare_parameter("center_z", 0.5));
  const double radius = node->declare_parameter("radius", 0.25);
  const double tilt_deg = node->declare_parameter("tilt_deg", 45.0);
  const int num_points = node->declare_parameter("num_points", 72);
  const double approach_time = node->declare_parameter("approach_time", 4.0);  // çemberin başına gidiş (s)
  const double dt = node->declare_parameter("dt", 0.1);                         // noktalar arası süre (s)

  // 2) /joint_states'ten mevcut açıları oku (isimle eşleyerek)
  Joints q_now{};
  bool have_state = false;
  auto sub = node->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10, [&](const sensor_msgs::msg::JointState& msg) {
        Joints q{};
        int found = 0;
        for (size_t i = 0; i < msg.name.size() && i < msg.position.size(); ++i)
          for (size_t j = 0; j < kJointNames.size(); ++j)
            if (msg.name[i] == kJointNames[j])
            {
              q[j] = msg.position[i];
              ++found;
            }
        if (found == 6)
        {
          q_now = q;
          have_state = true;
        }
      });

  auto traj_pub = node->create_publisher<trajectory_msgs::msg::JointTrajectory>(
      "/scaled_joint_trajectory_controller/joint_trajectory", 10);
  auto marker_pub = node->create_publisher<visualization_msgs::msg::MarkerArray>(
      "/sphere_trajectory/markers", rclcpp::QoS(1).transient_local());

  RCLCPP_INFO(log, "/joint_states bekleniyor...");
  while (rclcpp::ok() && !have_state)
  {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(10ms);
  }
  RCLCPP_INFO(log, "Controller'ın topic'e bağlanması bekleniyor...");
  while (rclcpp::ok() && traj_pub->get_subscription_count() == 0)
    std::this_thread::sleep_for(100ms);

  // 3) Çember noktaları  4) her nokta için ağ  5) zamanlar
  const Circle circle(center, radius, tilt_deg * M_PI / 180.0);

  trajectory_msgs::msg::JointTrajectory traj;
  traj.joint_names.assign(kJointNames.begin(), kJointNames.end());
  // header.stamp boş (0) bırakılırsa controller "mesaj gelir gelmez başla" diye yorumlar

  visualization_msgs::msg::Marker rim;
  rim.header.frame_id = "world";
  rim.ns = "dl_rim";
  rim.type = visualization_msgs::msg::Marker::LINE_STRIP;
  rim.action = visualization_msgs::msg::Marker::ADD;
  rim.pose.orientation.w = 1.0;
  rim.scale.x = 0.01;
  rim.color.r = 1.0f;
  rim.color.g = 0.5f;
  rim.color.a = 1.0f;

  // Önce turun bütün açılarını ağdan al (k = num_points çemberi kapatır)
  std::vector<Joints> lap;
  Joints q_prev = q_now;
  for (int k = 0; k <= num_points; ++k)
  {
    lap.push_back(networkIK(circle.at(2.0 * M_PI * k / num_points), q_prev));
    q_prev = lap.back();
  }

  // Bir eklemi 2π (360°) fazla döndürmek robotun duruşunu değiştirmez. Turda wrist_3 ~360° döndüğü için
  // tur, eklem limitlerine (±2π) sığsın diye her eklemin tur boyunca orta değerini 0'a en yakın 2π katına kaydır.
  for (int j = 0; j < 6; ++j)
  {
    double lo = lap[0][j], hi = lap[0][j];
    for (const Joints& q : lap)
    {
      lo = std::min(lo, q[j]);
      hi = std::max(hi, q[j]);
    }
    const double shift = 2.0 * M_PI * std::round((lo + hi) / 2.0 / (2.0 * M_PI));
    for (Joints& q : lap)
      q[j] -= shift;
  }

  q_prev = q_now;
  double worst = 0.0;  // en büyük (eklem hızı / hız limiti) oranı
  for (int k = 0; k <= num_points; ++k)
  {
    const TipPose target = circle.at(2.0 * M_PI * k / num_points);
    const Joints q = lap[k];

    const double step = (k == 0) ? approach_time : dt;
    for (size_t j = 0; j < 6; ++j)
      worst = std::max(worst, std::abs(q[j] - q_prev[j]) / step / kMaxVelocity[j]);

    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions.assign(q.begin(), q.end());
    point.time_from_start = rclcpp::Duration::from_seconds(approach_time + k * dt);
    traj.points.push_back(point);

    geometry_msgs::msg::Point p;
    p.x = target.position.x();
    p.y = target.position.y();
    p.z = target.position.z();
    rim.points.push_back(p);

    q_prev = q;
  }

  if (worst > 1.0)
  {
    RCLCPP_ERROR(log, "Eklem hız limiti %%%.0f aşılıyor, gönderilmedi. dt veya approach_time'ı artırın.",
                 100.0 * (worst - 1.0));
    rclcpp::shutdown();
    return 1;
  }

  // 6) Gönder
  visualization_msgs::msg::MarkerArray markers;
  markers.markers.push_back(rim);
  marker_pub->publish(markers);
  traj_pub->publish(traj);
  RCLCPP_INFO(log, "%zu noktalı yörünge gönderildi, süre %.1f s (hız limitinin en fazla %%%.0f'i).",
              traj.points.size(), approach_time + num_points * dt, 100.0 * worst);

  std::this_thread::sleep_for(1s);  // mesajların gitmesi için kısa bekleme
  rclcpp::shutdown();
  return 0;
}
