#include "stonefish_net/ZipTiePbd.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <sstream>
#include <stdexcept>

#include <yaml-cpp/yaml.h>
#include <Stonefish/tinyxml2.h>
#include <Stonefish/core/MaterialManager.h>
#include <Stonefish/core/Robot.h>
#include <Stonefish/core/SimulationApp.h>
#include <Stonefish/core/SimulationManager.h>
#include <Stonefish/entities/forcefields/Ocean.h>
#include <Stonefish/entities/solids/Polyhedron.h>
#include <BulletDynamics/Dynamics/btRigidBody.h>
#include <BulletSoftBody/btSoftMultiBodyDynamicsWorld.h>

#include "convert.h"
#include "pose_now.h"

namespace stonefish_net
{
namespace
{
constexpr const char* kMaterial = "ZipTiePbdNylon";

[[noreturn]] void invalid(const std::string& message) { throw std::invalid_argument("zip_tie_pbd: " + message); }

std::string text(const tinyxml2::XMLElement& element, const char* name, const std::string& fallback = "")
{
  const char* value = element.Attribute(name);
  if (value != nullptr && *value != '\0') return value;
  if (fallback.empty()) invalid(std::string("missing ") + name);
  return fallback;
}

double number(const tinyxml2::XMLElement& element, const char* name, double fallback)
{
  if (element.Attribute(name) == nullptr) return fallback;
  double result;
  if (element.QueryDoubleAttribute(name, &result) != tinyxml2::XML_SUCCESS || !std::isfinite(result)) {
    invalid(std::string("invalid ") + name);
  }
  return result;
}

Eigen::Vector3d triple(const std::string& value)
{
  std::istringstream stream(value);
  double x, y, z;
  std::string excess;
  if (!(stream >> x >> y >> z) || (stream >> excess) || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
    invalid("expected three finite coordinates");
  }
  return {x, y, z};
}

Eigen::Vector3d coordinates(const YAML::Node& node)
{
  if (!node.IsSequence() || node.size() != 3) invalid("invalid asset coordinate");
  const Eigen::Vector3d v(node[0].as<double>(), node[1].as<double>(), node[2].as<double>());
  if (!v.allFinite()) invalid("non-finite asset coordinate");
  return v;
}

// roll, pitch, yaw como en el resto de escenarios de Stonefish (Rz Ry Rx)
Eigen::Matrix3d rotation_rpy(const Eigen::Vector3d& rpy)
{
  return (Eigen::AngleAxisd(rpy.z(), Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(rpy.y(), Eigen::Vector3d::UnitY()) *
          Eigen::AngleAxisd(rpy.x(), Eigen::Vector3d::UnitX())).toRotationMatrix();
}

Eigen::Isometry3d isometry_from(const Eigen::Matrix3d& rotation, const Eigen::Vector3d& translation)
{
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.linear() = rotation;
  t.translation() = translation;
  return t;
}

btTransform to_bt(const Eigen::Isometry3d& t)
{
  const Eigen::Matrix3d& m = t.linear();
  return btTransform(btMatrix3x3(m(0, 0), m(0, 1), m(0, 2), m(1, 0), m(1, 1), m(1, 2), m(2, 0), m(2, 1), m(2, 2)),
                     bt(t.translation()));
}

// El cuerpo de Stonefish solo sirve para dibujarlo: cinemático y sin colisiones con nada, su pose es la que se le da.
void make_visual_only(sf::SimulationManager& sm, sf::SolidEntity& body)
{
  btRigidBody* rigid = body.getRigidBody();
  if (rigid == nullptr) invalid("body without a rigid body: " + body.getName());
  sm.getDynamicsWorld()->removeRigidBody(rigid);
  rigid->setCollisionFlags(rigid->getCollisionFlags() | btCollisionObject::CF_KINEMATIC_OBJECT);
  rigid->setActivationState(DISABLE_DEACTIVATION);
  sm.getDynamicsWorld()->addRigidBody(rigid, 0, 0);
}

// Pone el origen del cuerpo en `origin` (mundo)
void place(sf::SolidEntity& body, const Eigen::Isometry3d& origin)
{
  body.setCGTransform(to_bt(origin) * body.getCG2OTransform().inverse());
}
}  // namespace

ZipTiePbd::ZipTiePbd(rclcpp::Node& node, const core::RibbonParams& params) : node_(node), chain_(params) {}
ZipTiePbd::~ZipTiePbd() = default;

std::unique_ptr<ZipTiePbd> ZipTiePbd::Create(sf::SimulationManager& sm, rclcpp::Node& node, const std::string& scenario)
{
  tinyxml2::XMLDocument document;
  if (document.LoadFile(scenario.c_str()) != tinyxml2::XML_SUCCESS) invalid("cannot read scenario " + scenario);
  const auto* root = document.FirstChildElement("scenario");
  if (!root) invalid("missing scenario root");
  const auto* config = root->FirstChildElement("zip_tie_pbd");
  if (!config) return nullptr;
  if (config->NextSiblingElement("zip_tie_pbd")) invalid("only one zip_tie_pbd per scene is supported");

  // Asset (las mismas mallas y tramos que la brida articulada)
  int requested = 0;
  if (config->Attribute("segments") &&
      (config->QueryIntAttribute("segments", &requested) != tinyxml2::XML_SUCCESS || requested < 2 || requested > 64)) {
    invalid("segments must be an integer from 2 to 64");
  }
  std::string asset_name = text(*config, "asset");
  const std::string token = "{segments}";
  if (const auto marker = asset_name.find(token); marker != std::string::npos) {
    if (requested == 0) invalid("segments is required for an asset path containing {segments}");
    asset_name.replace(marker, token.size(), std::to_string(requested));
  }
  const std::filesystem::path asset_path = std::filesystem::path(sf::SimulationApp::getApp()->getDataPath()) / asset_name;
  if (!std::filesystem::is_regular_file(asset_path)) invalid("missing asset " + asset_path.string());
  const auto asset = YAML::LoadFile(asset_path.string());
  const auto pieces = asset["segments"];
  if (!pieces.IsSequence() || pieces.size() < 2 || pieces.size() > 64) invalid("asset must contain 2 to 64 segments");
  if (requested != 0 && pieces.size() != static_cast<std::size_t>(requested)) {
    invalid("segments does not match the selected asset");
  }
  for (const auto& piece : {asset["support"], asset["head"]}) {
    coordinates(piece["origin"]);
    for (const char* key : {"visual", "physical"}) {
      if (!std::filesystem::is_regular_file(asset_path.parent_path() / piece[key].as<std::string>())) invalid("missing mesh");
    }
  }
  for (const auto& piece : pieces) {
    coordinates(piece["origin"]);
    for (const char* key : {"visual", "physical"}) {
      if (!std::filesystem::is_regular_file(asset_path.parent_path() / piece[key].as<std::string>())) invalid("missing mesh");
    }
  }

  // Parámetros físicos de la cinta
  core::RibbonParams params;
  params.segments = static_cast<int>(pieces.size());
  params.length = asset["length"].as<double>();
  params.width = asset["width"].as<double>();
  params.thickness = asset["thickness"].as<double>();
  params.young = number(*config, "young_modulus", 1e9) * number(*config, "stiffness_scale", 1.0);
  params.density = number(*config, "density", 1140);
  params.thin_bending_scale = number(*config, "thin_bending_scale", 1.0);
  const double ocean_density = sm.getOcean() != nullptr ? static_cast<double>(sm.getOcean()->getLiquid().density) : 1000.0;
  params.fluid_density = number(*config, "fluid_density", ocean_density);
  params.added_mass_scale = number(*config, "added_mass_scale", 1.0);
  params.drag_thin = number(*config, "drag_thin", params.drag_thin);
  params.drag_wide = number(*config, "drag_wide", params.drag_wide);
  params.drag_tangent = number(*config, "drag_tangent", params.drag_tangent);
  params.substeps = static_cast<int>(number(*config, "substeps", params.substeps));
  params.iterations = static_cast<int>(number(*config, "iterations", params.iterations));
  params.clamp_neighbors = static_cast<int>(number(*config, "clamp_neighbors", params.clamp_neighbors));
  params.gravity = eig(sm.getGravity());
  const Eigen::Vector3d first = coordinates(pieces[0]["joint"]), second = coordinates(pieces[1]["joint"]);
  if ((second - first).norm() < 1e-9) invalid("asset segments have no direction");
  params.axis = (second - first).normalized();
  params.thin = triple(text(*config, "thin_axis", "0 1 0"));
  // Sujeción a from_tip de la punta libre (como grasp_from_tip de <zip_tie>)
  const double from_tip = number(*config, "grasp_from_tip", 0.20);
  if (from_tip <= 0 || from_tip >= params.length) invalid("grasp_from_tip must lie inside the flexible strip");
  const double grasp_arc = params.length - from_tip;
  const double ds = params.length / params.segments;
  params.clamp_particle = std::clamp(static_cast<int>(std::lround(grasp_arc / ds)), 0, params.segments);

  const std::string robot_name = text(*config, "robot");
  sf::Robot* robot = sm.getRobot(robot_name);
  if (!robot) invalid("robot not found: " + robot_name);
  const std::string palm_name = text(*config, "palm");
  sf::SolidEntity* palm = robot->getLink(robot_name + "/" + palm_name);
  if (!palm) invalid("palm not found: " + palm_name);

  std::unique_ptr<ZipTiePbd> result;
  try {
    result.reset(new ZipTiePbd(node, params));
  } catch (const std::invalid_argument& error) {
    invalid(error.what());
  }
  result->palm_ = palm;
  result->root_ = coordinates(asset["root"]);
  result->head_origin_ = coordinates(asset["head"]["origin"]);
  result->support_origin_ = coordinates(asset["support"]["origin"]);

  // Palma -> marco del asset en el punto de sujeción, y de ahí a la partícula sujeta; palma -> herramienta
  const Eigen::Matrix3d grasp_rotation = rotation_rpy(triple(text(*config, "grasp_rpy", "0 0 0")));
  const Eigen::Vector3d grasp_xyz = triple(text(*config, "grasp_xyz"));
  const double clamp_arc = result->chain_.params().clamp_particle * ds;
  result->palm_to_clamp_ = isometry_from(grasp_rotation, grasp_xyz + grasp_rotation * params.axis * (clamp_arc - grasp_arc));
  result->palm_to_tool_ = isometry_from(rotation_rpy(triple(text(*config, "tool_rpy", "0 0 0"))),
                                        triple(text(*config, "tool_xyz", "0 0 0")));
  result->tool_frame_ = text(*config, "tool_frame", robot_name + "/" + palm_name);
  const std::string topic = text(*config, "topic", "/" + robot_name + "/brida/tip_pose");
  result->publisher_ = node.create_publisher<geometry_msgs::msg::PoseStamped>(topic, 10);
  // Markers para RViz, en el marco de la herramienta (así siguen al brazo con el TF del robot); marker_rate 0 los quita
  const double marker_rate = number(*config, "marker_rate", 30.0);
  if (marker_rate < 0) invalid("marker_rate must not be negative");
  if (marker_rate > 0) {
    result->marker_period_ = 1.0 / marker_rate;
    result->marker_publisher_ = node.create_publisher<visualization_msgs::msg::MarkerArray>(
      text(*config, "markers_topic", "/" + robot_name + "/brida/markers"), 10);
  }

  result->chain_.reset(result->clamp_pose());
  if (sf::SimulationApp::getApp()->hasGraphics()) {
    auto* materials = sm.getMaterialManager();
    const auto existing = materials->GetMaterialsList();
    if (std::find(existing.begin(), existing.end(), kMaterial) == existing.end()) {
      materials->CreateMaterial(kMaterial, params.density, 0);
    }
    sf::PhysicsSettings physics;
    physics.mode = sf::PhysicsMode::DISABLED;
    physics.collisions = false;
    physics.buoyancy = false;
    auto make = [&](const std::string& name, const YAML::Node& piece, const char* look) {
      auto* body = new sf::Polyhedron(name, physics, (asset_path.parent_path() / piece["visual"].as<std::string>()).string(),
                                      1, sf::I4(), (asset_path.parent_path() / piece["physical"].as<std::string>()).string(),
                                      1, sf::I4(), kMaterial, look);
      sm.AddSolidEntity(body, sf::I4());
      make_visual_only(sm, *body);
      return static_cast<sf::SolidEntity*>(body);
    };
    result->support_ = make("zip_tie_pbd_support", asset["support"], "zip_tie_red");
    result->head_ = make("zip_tie_pbd_head", asset["head"], "zip_tie_white");
    for (std::size_t i = 0; i < pieces.size(); ++i) {
      result->strips_.push_back(make("zip_tie_pbd_strip_" + std::to_string(i), pieces[i], "zip_tie_white"));
    }
    result->Place();
  }
  std::clog << "[zip_tie_pbd] brida ligera: " << pieces.size() << " tramos, sujeta en la partícula "
            << params.clamp_particle << "; pose de la punta en " << topic << " (marco " << result->tool_frame_ << ")."
            << std::endl;
  return result;
}

Eigen::Isometry3d ZipTiePbd::palm_pose() const { return isometry(o_now(palm_)); }
Eigen::Isometry3d ZipTiePbd::clamp_pose() const { return palm_pose() * palm_to_clamp_; }

void ZipTiePbd::Update(double dt)
{
  // La primera vez se parte de la pose real de la palma: el arreglo inicial de los brazos ya está resuelto
  if (!started_) {
    chain_.reset(clamp_pose());
    started_ = true;
  } else {
    chain_.step(dt, clamp_pose());
    if (!chain_.tip_pose().translation().allFinite()) {
      if (!warned_) std::clog << "[zip_tie_pbd] ADVERTENCIA: la cadena dejó de ser finita; se reinicia recta." << std::endl;
      warned_ = true;
      chain_.reset(clamp_pose());
    }
  }
  Place();
  Publish();
  if (marker_publisher_) {
    marker_elapsed_ += dt;
    if (marker_elapsed_ >= marker_period_) {
      marker_elapsed_ = std::fmod(marker_elapsed_, marker_period_);
      PublishMarkers();
    }
  }
}

void ZipTiePbd::Place() const
{
  if (support_ == nullptr) return;
  const Eigen::Isometry3d root = chain_.particle_pose(0);
  // La cabeza y el soporte son rígidos con el arranque de la tira: sus orígenes están en el marco del asset
  const Eigen::Matrix3d rotation = root.linear();
  place(*support_, isometry_from(rotation, root.translation() + rotation * (support_origin_ - root_)));
  place(*head_, isometry_from(rotation, root.translation() + rotation * (head_origin_ - root_)));
  for (std::size_t i = 0; i < strips_.size(); ++i) place(*strips_[i], chain_.segment_pose(static_cast<int>(i)));
}

void ZipTiePbd::Publish() const
{
  const Eigen::Isometry3d tool = palm_pose() * palm_to_tool_;
  const Eigen::Isometry3d relative = tool.inverse() * chain_.tip_pose();
  // Rotate the published tip frame 180 degrees around local X so its Z axis
  // points the other way, without changing the tip position or the simulation.
  const Eigen::Quaterniond q = Eigen::Quaterniond(relative.linear()) * Eigen::Quaterniond(0.0, 1.0, 0.0, 0.0);
  geometry_msgs::msg::PoseStamped msg;
  msg.header.stamp = node_.get_clock()->now();
  msg.header.frame_id = tool_frame_;
  msg.pose.position.x = relative.translation().x();
  msg.pose.position.y = relative.translation().y();
  msg.pose.position.z = relative.translation().z();
  msg.pose.orientation.x = q.x();
  msg.pose.orientation.y = q.y();
  msg.pose.orientation.z = q.z();
  msg.pose.orientation.w = q.w();
  publisher_->publish(msg);
}

// La cinta como una tira gruesa por las partículas, con el arranque (rojo, el lado del soporte) y la punta (verde)
void ZipTiePbd::PublishMarkers() const
{
  const Eigen::Isometry3d to_tool = (palm_pose() * palm_to_tool_).inverse();
  const auto stamp = node_.get_clock()->now();
  auto base = [&](int id, int type, const char* ns) {
    visualization_msgs::msg::Marker m;
    m.header.stamp = stamp;
    m.header.frame_id = tool_frame_;
    m.ns = ns;
    m.id = id;
    m.type = type;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.orientation.w = 1.0;
    m.frame_locked = true;
    return m;
  };
  auto point = [](const Eigen::Vector3d& v) {
    geometry_msgs::msg::Point p;
    p.x = v.x();
    p.y = v.y();
    p.z = v.z();
    return p;
  };
  visualization_msgs::msg::Marker strip = base(0, visualization_msgs::msg::Marker::LINE_STRIP, "brida");
  strip.scale.x = chain_.params().width;
  strip.color.r = strip.color.g = strip.color.b = 0.92f;
  strip.color.a = 1.0f;
  for (const auto& x : chain_.positions()) strip.points.push_back(point(to_tool * x));

  auto ball = [&](int id, const char* ns, const Eigen::Vector3d& at, float r, float g, float b) {
    visualization_msgs::msg::Marker m = base(id, visualization_msgs::msg::Marker::SPHERE, ns);
    m.pose.position = point(to_tool * at);
    m.scale.x = m.scale.y = m.scale.z = 2.5 * chain_.params().width;
    m.color.r = r;
    m.color.g = g;
    m.color.b = b;
    m.color.a = 1.0f;
    return m;
  };
  visualization_msgs::msg::MarkerArray array;
  array.markers.push_back(strip);
  array.markers.push_back(ball(1, "brida_head", chain_.positions().front(), 1.0f, 0.1f, 0.1f));
  array.markers.push_back(ball(2, "brida_tip", chain_.positions().back(), 0.1f, 0.9f, 0.1f));
  marker_publisher_->publish(array);
}

}  // namespace stonefish_net
