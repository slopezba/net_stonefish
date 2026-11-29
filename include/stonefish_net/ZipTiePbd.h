// Brida ligera: la tira como cadena XPBD (core::RibbonChain) sujeta a la palma de una pinza, sin cuerpos articulados
// de Bullet, sin colisiones y sin devolver fuerzas al robot. Sus mallas siguen la cadena y la pose de la punta se
// publica como PoseStamped en el marco de la herramienta del brazo que la sujeta. Es independiente de ZipTie
// (la brida articulada de Bullet), que no se toca: un escenario usa <zip_tie_pbd> o <zip_tie>, no los dos.
#pragma once

#include <memory>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "stonefish_net/core/ribbon_chain.hpp"

namespace sf
{
class SimulationManager;
class SolidEntity;
}

namespace stonefish_net
{

class ZipTiePbd
{
public:
  // Sin <zip_tie_pbd> en la escena no crea nada y devuelve nullptr; lanza std::invalid_argument si está mal.
  static std::unique_ptr<ZipTiePbd> Create(sf::SimulationManager& sm, rclcpp::Node& node, const std::string& scenario);
  ~ZipTiePbd();

  // Tras cada paso de física: sigue la palma, mueve las mallas y publica la pose de la punta.
  void Update(double dt);

private:
  ZipTiePbd(rclcpp::Node& node, const core::RibbonParams& params);
  Eigen::Isometry3d palm_pose() const;
  Eigen::Isometry3d clamp_pose() const;
  void Place() const;
  void Publish() const;
  void PublishMarkers() const;

  rclcpp::Node& node_;
  core::RibbonChain chain_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_publisher_;  // nullptr si marker_rate = 0
  double marker_period_ = 0, marker_elapsed_ = 0;
  sf::SolidEntity* palm_ = nullptr;
  std::string tool_frame_;
  Eigen::Isometry3d palm_to_tool_ = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d palm_to_clamp_ = Eigen::Isometry3d::Identity();
  sf::SolidEntity* head_ = nullptr;
  sf::SolidEntity* support_ = nullptr;
  std::vector<sf::SolidEntity*> strips_;  // de Stonefish; el origen de cada uno es el punto medio de su tramo
  Eigen::Vector3d root_ = Eigen::Vector3d::Zero();  // la raíz de la tira en el marco del asset
  Eigen::Vector3d head_origin_ = Eigen::Vector3d::Zero(), support_origin_ = Eigen::Vector3d::Zero();
  bool started_ = false;
  bool warned_ = false;
};

}  // namespace stonefish_net
