// Brida XPBD sujeta por ambas palmas. Las mallas son visuales y la tensión
// se devuelve al robot mediante un actuador previo al paso de Bullet.
#pragma once

#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "stonefish_net/core/ribbon_chain.hpp"

namespace sf
{
class SimulationManager;
class SolidEntity;
}

namespace stonefish_net
{

class ZipTiePbdBimanual
{
public:
  static std::unique_ptr<ZipTiePbdBimanual> Create(sf::SimulationManager& sm, rclcpp::Node& node,
                                                 const std::string& scenario);
  void Update(double dt);

private:
  class TensionActuator;
  struct Attachment
  {
    sf::SolidEntity* palm = nullptr;
    Eigen::Isometry3d grasp = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d particle = Eigen::Isometry3d::Identity();
    std::string tool_frame;
  };

  ZipTiePbdBimanual(rclcpp::Node& node, const core::RibbonParams& params, int tip_particle);
  void ReadClampPoses();
  Eigen::Isometry3d HeadPose() const;
  // Ranura de la cabeza: Z en el sentido de inserción y X a lo ancho de la tira, como la punta publicada
  Eigen::Isometry3d InsertionPose() const;
  bool Taut() const;
  void Place() const;
  void Publish() const;
  void PublishMarkers() const;

  rclcpp::Node& node_;
  core::RibbonChain chain_;
  Attachment left_, right_;
  Eigen::Isometry3d palm_to_tool_ = Eigen::Isometry3d::Identity();
  std::vector<Eigen::Isometry3d> clamp_poses_;
  TensionActuator* tension_ = nullptr;  // de SimulationManager (AddActuator)
  double tension_warn_ = 0.0;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr tip_publisher_, head_publisher_, insertion_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr tension_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_publisher_;
  double marker_period_ = 0.0, marker_elapsed_ = 0.0;
  sf::SolidEntity* head_ = nullptr;
  sf::SolidEntity* support_ = nullptr;
  std::vector<sf::SolidEntity*> strips_;
  Eigen::Vector3d head_from_root_ = Eigen::Vector3d::Zero(), support_from_root_ = Eigen::Vector3d::Zero();
  // Caja del soporte rojo (marker de la cabeza): centro respecto a la raíz y medidas, en el marco del asset
  Eigen::Isometry3d head_to_insertion_ = Eigen::Isometry3d::Identity();
  Eigen::Vector3d support_box_center_ = Eigen::Vector3d::Zero(), support_box_size_ = Eigen::Vector3d::Constant(0.025);
  bool started_ = false;
};

}  // namespace stonefish_net
