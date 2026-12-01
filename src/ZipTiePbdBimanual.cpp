#include "stonefish_net/ZipTiePbdBimanual.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <utility>

#include <yaml-cpp/yaml.h>
#include <Stonefish/tinyxml2.h>
#include <Stonefish/actuators/Actuator.h>
#include <Stonefish/core/MaterialManager.h>
#include <Stonefish/core/Robot.h>
#include <Stonefish/core/SimulationApp.h>
#include <Stonefish/core/SimulationManager.h>
#include <Stonefish/entities/forcefields/Ocean.h>
#include <Stonefish/entities/solids/Polyhedron.h>
#include <Stonefish/graphics/OpenGLDataStructs.h>
#include <BulletDynamics/Dynamics/btRigidBody.h>
#include <BulletSoftBody/btSoftMultiBodyDynamicsWorld.h>

#include "convert.h"
#include "pose_now.h"
#include "stonefish_net/core/tension.hpp"

namespace stonefish_net
{
namespace
{
constexpr const char* kMaterial = "ZipTiePbdBimanualNylon";

[[noreturn]] void invalid(const std::string& message) { throw std::invalid_argument("zip_tie_pbd_bimanual: " + message); }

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

int integer(const tinyxml2::XMLElement& element, const char* name, int fallback)
{
  if (element.Attribute(name) == nullptr) return fallback;
  int result;
  if (element.QueryIntAttribute(name, &result) != tinyxml2::XML_SUCCESS) invalid(std::string("invalid ") + name);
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

geometry_msgs::msg::Point point(const Eigen::Vector3d& v)
{
  geometry_msgs::msg::Point p;
  p.x = v.x();
  p.y = v.y();
  p.z = v.z();
  return p;
}
}  // namespace


class ZipTiePbdBimanual::TensionActuator : public sf::Actuator
{
public:
  TensionActuator(const Attachment& left, const Attachment& right, const Eigen::Vector3d& left_exit,
                  const Eigen::Vector3d& right_exit, double arc, double stiffness, double damping, double maximum)
    : sf::Actuator("zip_tie_pbd_bimanual_tension"), palms_{left.palm, right.palm},
      grasps_{bt(left.grasp.translation()), bt(right.grasp.translation())}, exits_{bt(left_exit), bt(right_exit)},
      arc_(arc), stiffness_(stiffness), damping_(damping), maximum_(maximum)
  {
  }

  sf::ActuatorType getType() const override { return sf::ActuatorType::PUSH; }

  void Update(sf::Scalar dt) override
  {
    // Antes del primer paso de la brida (condiciones iniciales) las palmas aún no están en su pose: sin fuerza.
    if (!enabled) {
      excess = force = 0.0;
      return;
    }
    const std::array<btTransform, 2> pose{o_now(palms_[0]), o_now(palms_[1])};
    const double chord = eig(pose[1] * exits_[1] - pose[0] * exits_[0]).norm();
    // En el primer tick tras las condiciones iniciales la pose de los enlaces puede venir desfasada un tick: un salto
    // de la cuerda mayor que kMaxJump en un paso es imposible para los brazos y esa lectura se descarta.
    constexpr double kMaxJump = 0.02;
    if (!std::isfinite(chord) || (previous_chord_ >= 0.0 && std::abs(chord - previous_chord_) > kMaxJump)) {
      excess = force = 0.0;
      return;
    }
    // Derivada discreta de la cuerda, incluyendo la rotación de ambas palmas.
    const double speed = previous_chord_ >= 0.0 && dt > 0.0 ? (chord - previous_chord_) / dt : 0.0;
    previous_chord_ = chord;
    excess = chord - arc_;
    force = core::tension_magnitude(excess, speed, stiffness_, damping_, maximum_);
    if (force <= 0.0) return;

    const std::array<btVector3, 2> anchors{pose[0] * grasps_[0], pose[1] * grasps_[1]};
    const Eigen::Vector3d direction = eig(anchors[1] - anchors[0]);
    if (direction.squaredNorm() < 1e-18) {
      force = 0.0;
      return;
    }
    const auto forces = core::tension_forces(direction.normalized(), force);
    for (std::size_t i = 0; i < palms_.size(); ++i) {
      const btVector3 f = bt(forces[i]);
      // Stonefish reenvía fuerza y par al enlace de Featherstone en coordenadas del mundo.
      palms_[i]->ApplyCentralForce(f);
      palms_[i]->ApplyTorque((anchors[i] - cg_now(palms_[i]).getOrigin()).cross(f));
    }
  }

  double excess = 0.0, force = 0.0;
  bool enabled = false;

private:
  std::array<sf::SolidEntity*, 2> palms_;
  std::array<btVector3, 2> grasps_, exits_;
  double arc_, stiffness_, damping_, maximum_;
  double previous_chord_ = -1.0;
};

ZipTiePbdBimanual::ZipTiePbdBimanual(rclcpp::Node& node, const core::RibbonParams& params, int tip_particle)
  : node_(node), chain_(params, {{0, 1}, {tip_particle, params.clamp_neighbors}}),
    clamp_poses_(2, Eigen::Isometry3d::Identity())
{
}

std::unique_ptr<ZipTiePbdBimanual> ZipTiePbdBimanual::Create(sf::SimulationManager& sm, rclcpp::Node& node,
                                                         const std::string& scenario)
{
  tinyxml2::XMLDocument document;
  if (document.LoadFile(scenario.c_str()) != tinyxml2::XML_SUCCESS) invalid("cannot read scenario " + scenario);
  const auto* root = document.FirstChildElement("scenario");
  if (!root) invalid("missing scenario root");
  const auto* config = root->FirstChildElement("zip_tie_pbd_bimanual");
  if (!config) return nullptr;
  if (config->NextSiblingElement("zip_tie_pbd_bimanual")) invalid("only one zip_tie_pbd_bimanual per scene is supported");

  if (root->FirstChildElement("zip_tie") || root->FirstChildElement("zip_tie_pbd")) {
    invalid("cannot be combined with <zip_tie> or <zip_tie_pbd>");
  }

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
  auto check_meshes = [&](const YAML::Node& piece) {
    coordinates(piece["origin"]);
    for (const char* key : {"visual", "physical"}) {
      const auto path = asset_path.parent_path() / piece[key].as<std::string>();
      if (!std::filesystem::is_regular_file(path)) invalid("missing mesh " + path.string());
    }
  };
  check_meshes(asset["support"]);
  check_meshes(asset["head"]);
  for (const auto& piece : pieces) check_meshes(piece);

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
  params.substeps = integer(*config, "substeps", params.substeps);
  params.iterations = integer(*config, "iterations", params.iterations);
  params.clamp_neighbors = integer(*config, "clamp_neighbors", params.clamp_neighbors);
  params.gravity = eig(sm.getGravity());
  const Eigen::Vector3d first = coordinates(pieces[0]["joint"]), second = coordinates(pieces[1]["joint"]);
  if ((second - first).norm() < 1e-9) invalid("asset segments have no direction");
  params.axis = (second - first).normalized();
  params.thin = triple(text(*config, "thin_axis", "0 1 0"));
  const double from_tip = number(*config, "grasp_from_tip", 0.10);
  if (!(from_tip > 0 && from_tip < params.length)) invalid("grasp_from_tip must lie inside the flexible strip");
  const double grasp_arc = params.length - from_tip;
  const double ds = params.length / params.segments;
  const int tip_particle = static_cast<int>(std::lround(grasp_arc / ds));

  const std::string robot_name = text(*config, "robot");
  sf::Robot* robot = sm.getRobot(robot_name);
  if (!robot) invalid("robot not found: " + robot_name);
  auto attachment = [&](const char* name, const char* xyz, const char* rpy, const char* frame) {
    Attachment value;
    const std::string palm_name = text(*config, name);
    value.palm = robot->getLink(robot_name + "/" + palm_name);
    if (!value.palm) invalid("palm not found: " + palm_name);
    value.grasp = isometry_from(rotation_rpy(triple(text(*config, rpy, "0 0 0"))), triple(text(*config, xyz)));
    value.tool_frame = text(*config, frame, robot_name + "/" + palm_name);
    return value;
  };
  auto left = attachment("head_palm", "head_grasp_xyz", "head_grasp_rpy", "head_tool_frame");
  auto right = attachment("tip_palm", "tip_grasp_xyz", "tip_grasp_rpy", "tip_tool_frame");
  if (left.palm == right.palm) invalid("head_palm and tip_palm must be distinct");

  const double stiffness = number(*config, "tension_stiffness", 2000.0);
  const double damping = number(*config, "tension_damping", 20.0);
  const double maximum = number(*config, "max_tension", 60.0);
  const double warning = number(*config, "tension_warn", 40.0);
  if (stiffness < 0 || damping < 0 || maximum < 0 || warning < 0) invalid("negative tension parameter");

  std::unique_ptr<ZipTiePbdBimanual> result;
  try {
    result.reset(new ZipTiePbdBimanual(node, params, tip_particle));
  } catch (const std::invalid_argument& error) {
    invalid(error.what());
  }
  const Eigen::Vector3d strip_root = coordinates(asset["root"]);
  result->head_from_root_ = coordinates(asset["head"]["origin"]) - strip_root;
  result->support_from_root_ = coordinates(asset["support"]["origin"]) - strip_root;
  // Caja envolvente de la malla visual del soporte para dibujarlo en RViz como el cubo rojo de Stonefish
  {
    std::ifstream mesh(asset_path.parent_path() / asset["support"]["visual"].as<std::string>());
    Eigen::Vector3d low = Eigen::Vector3d::Constant(1e9), high = Eigen::Vector3d::Constant(-1e9);
    for (std::string line; std::getline(mesh, line);) {
      if (line.rfind("v ", 0) != 0) continue;
      std::istringstream values(line.substr(2));
      Eigen::Vector3d v;
      if (values >> v.x() >> v.y() >> v.z()) {
        low = low.cwiseMin(v);
        high = high.cwiseMax(v);
      }
    }
    if ((high - low).minCoeff() > 0) {
      result->support_box_center_ = result->support_from_root_ + (low + high) / 2;
      result->support_box_size_ = high - low;
    }
  }
  left.particle = left.grasp * Eigen::Translation3d(-result->head_from_root_);
  // El centro del agarre puede caer entre partículas. El tramo sujeto conserva el desplazamiento exacto.
  right.particle = right.grasp * Eigen::Translation3d(params.axis * (tip_particle * ds - grasp_arc));
  result->left_ = left;
  result->right_ = right;
  result->palm_to_tool_ = isometry_from(rotation_rpy(triple(text(*config, "tool_rpy", "0 0 0"))),
                                       triple(text(*config, "tool_xyz", "0 0 0")));
  result->tension_warn_ = warning;
  const std::string prefix = "/" + robot_name + "/brida/";
  result->tip_publisher_ = node.create_publisher<geometry_msgs::msg::PoseStamped>(
    text(*config, "topic", prefix + "tip_pose"), 10);
  // Ranura de inserción respecto al origen de la cabeza (marco del asset). Por defecto, la del asset de 60 cm:
  // pasante por el eje delgado (Y), 7,8 x 2 mm, centrada en el ancho y 5 mm por encima del origen; girar -90 grados
  // en X deja Z en +Y (sentido de inserción) y X a lo ancho de la tira.
  result->head_to_insertion_ = isometry_from(rotation_rpy(triple(text(*config, "insertion_rpy", "-1.570796326795 0 0"))),
                                             triple(text(*config, "insertion_xyz", "0 0 0.0051")));
  result->insertion_publisher_ = node.create_publisher<geometry_msgs::msg::PoseStamped>(
    text(*config, "insertion_topic", prefix + "head_insertion_pose"), 10);
  result->head_publisher_ = node.create_publisher<geometry_msgs::msg::PoseStamped>(
    text(*config, "head_topic", prefix + "head_pose"), 10);
  result->tension_publisher_ = node.create_publisher<std_msgs::msg::Float64MultiArray>(
    text(*config, "tension_topic", prefix + "tension"), 10);
  const double marker_rate = number(*config, "marker_rate", 30.0);
  if (marker_rate < 0) invalid("marker_rate must not be negative");
  if (marker_rate > 0) {
    result->marker_period_ = 1.0 / marker_rate;
    result->marker_publisher_ = node.create_publisher<visualization_msgs::msg::MarkerArray>(
      text(*config, "markers_topic", prefix + "markers"), 10);
  }

  result->ReadClampPoses();
  result->chain_.reset(result->clamp_poses_);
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
      return body;
    };
    result->support_ = make("zip_tie_pbd_bimanual_support", asset["support"], "zip_tie_red");
    result->head_ = make("zip_tie_pbd_bimanual_head", asset["head"], "zip_tie_white");
    for (std::size_t i = 0; i < pieces.size(); ++i) {
      result->strips_.push_back(make("zip_tie_pbd_bimanual_strip_" + std::to_string(i), pieces[i], "zip_tie_white"));
    }
    result->Place();
  }

  const auto [left_exit, right_exit] = result->chain_.span_particles();
  result->tension_ = new TensionActuator(left, right, left.particle * (params.axis * (left_exit * ds)),
    right.particle * (params.axis * ((right_exit - tip_particle) * ds)), result->chain_.span_arc_length(),
    stiffness, damping, maximum);
  sm.AddActuator(result->tension_);
  RCLCPP_INFO(node.get_logger(), "Brida bimanual: %zu tramos, arco libre %.3f m, agarre derecho a %.3f m de la punta",
              pieces.size(), result->chain_.span_arc_length(), from_tip);
  return result;
}

void ZipTiePbdBimanual::ReadClampPoses()
{
  clamp_poses_[0] = isometry(o_now(left_.palm)) * left_.particle;
  clamp_poses_[1] = isometry(o_now(right_.palm)) * right_.particle;
}

Eigen::Isometry3d ZipTiePbdBimanual::HeadPose() const
{
  return chain_.particle_pose(0) * Eigen::Translation3d(head_from_root_);
}

Eigen::Isometry3d ZipTiePbdBimanual::InsertionPose() const { return HeadPose() * head_to_insertion_; }

bool ZipTiePbdBimanual::Taut() const { return chain_.span_chord() >= chain_.span_arc_length(); }

void ZipTiePbdBimanual::Update(double dt)
{
  ReadClampPoses();
  // El primer paso parte de la pose resuelta por Bullet para las condiciones iniciales.
  if (!started_) {
    chain_.reset(clamp_poses_);
    started_ = true;
    tension_->enabled = true;
  } else {
    chain_.step(dt, clamp_poses_);
  }
  Place();
  Publish();
  if (tension_->force > tension_warn_) {
    RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 2000,
                         "Tensión de la brida: %.1f N (exceso %.3f m)", tension_->force, tension_->excess);
  }
  if (marker_publisher_) {
    marker_elapsed_ += dt;
    if (marker_elapsed_ >= marker_period_) {
      marker_elapsed_ = std::fmod(marker_elapsed_, marker_period_);
      PublishMarkers();
    }
  }
}

void ZipTiePbdBimanual::Place() const
{
  if (!support_) return;
  place(*support_, chain_.particle_pose(0) * Eigen::Translation3d(support_from_root_));
  place(*head_, HeadPose());
  const int look = Taut() ? support_->getLook() : head_->getLook();
  for (std::size_t i = 0; i < strips_.size(); ++i) {
    place(*strips_[i], chain_.segment_pose(static_cast<int>(i)));
    strips_[i]->setLook(look);
  }
}

void ZipTiePbdBimanual::Publish() const
{
  const auto stamp = node_.get_clock()->now();
  auto pose_msg = [&](const Attachment& reference, const Eigen::Isometry3d& world, const Eigen::Quaterniond& offset) {
    const Eigen::Isometry3d tool = isometry(o_now(reference.palm)) * palm_to_tool_;
    const Eigen::Isometry3d relative = tool.inverse() * world;
    const Eigen::Quaterniond q = Eigen::Quaterniond(relative.linear()) * offset;
    geometry_msgs::msg::PoseStamped msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = reference.tool_frame;
    msg.pose.position = point(relative.translation());
    msg.pose.orientation.x = q.x();
    msg.pose.orientation.y = q.y();
    msg.pose.orientation.z = q.z();
    msg.pose.orientation.w = q.w();
    return msg;
  };
  // La punta conserva el giro local de 180 grados en X de la brida de una pinza.
  tip_publisher_->publish(pose_msg(right_, chain_.tip_pose(), Eigen::Quaterniond(0.0, 1.0, 0.0, 0.0)));
  head_publisher_->publish(pose_msg(left_, HeadPose(), Eigen::Quaterniond::Identity()));
  insertion_publisher_->publish(pose_msg(left_, InsertionPose(), Eigen::Quaterniond::Identity()));
  std_msgs::msg::Float64MultiArray tension;
  tension.data = {tension_->excess, tension_->force};
  tension_publisher_->publish(tension);
}

void ZipTiePbdBimanual::PublishMarkers() const
{
  const Eigen::Isometry3d to_tool = (isometry(o_now(right_.palm)) * palm_to_tool_).inverse();
  const auto stamp = node_.get_clock()->now();
  auto base = [&](int id, int type, const char* ns) {
    visualization_msgs::msg::Marker m;
    m.header.stamp = stamp;
    m.header.frame_id = right_.tool_frame;
    m.ns = ns;
    m.id = id;
    m.type = type;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.orientation.w = 1.0;
    m.frame_locked = true;
    return m;
  };
  // LINE_LIST permite dibujar los tramos con su longitud real si las pinzas sobrepasan el arco.
  auto strip = base(0, visualization_msgs::msg::Marker::LINE_LIST, "brida");
  strip.scale.x = chain_.params().width;
  strip.color.r = strip.color.g = strip.color.b = 0.92f;
  strip.color.a = 1.0f;
  if (Taut()) {
    strip.color.r = 1.0f;
    strip.color.g = strip.color.b = 0.1f;
  }
  for (int i = 0; i < chain_.params().segments; ++i) {
    const auto [first, last] = chain_.segment_endpoints(i);
    strip.points.push_back(point(to_tool * first));
    strip.points.push_back(point(to_tool * last));
  }

  auto ball = [&](int id, const char* ns, const Eigen::Vector3d& at, float r, float g, float b) {
    auto m = base(id, visualization_msgs::msg::Marker::SPHERE, ns);
    m.pose.position = point(to_tool * at);
    m.scale.x = m.scale.y = m.scale.z = 2.5 * chain_.params().width;
    m.color.r = r;
    m.color.g = g;
    m.color.b = b;
    m.color.a = 1.0f;
    return m;
  };
  visualization_msgs::msg::MarkerArray array;
  array.markers.push_back(std::move(strip));
  // La cabeza como el soporte rojo de Stonefish: caja con su pose y sus medidas
  auto head = base(1, visualization_msgs::msg::Marker::CUBE, "brida_head");
  const Eigen::Isometry3d box = to_tool * chain_.particle_pose(0) * Eigen::Translation3d(support_box_center_);
  const Eigen::Quaterniond box_rotation(box.linear());
  head.pose.position = point(box.translation());
  head.pose.orientation.x = box_rotation.x();
  head.pose.orientation.y = box_rotation.y();
  head.pose.orientation.z = box_rotation.z();
  head.pose.orientation.w = box_rotation.w();
  head.scale.x = support_box_size_.x();
  head.scale.y = support_box_size_.y();
  head.scale.z = support_box_size_.z();
  head.color.r = 1.0f;
  head.color.a = 1.0f;
  array.markers.push_back(std::move(head));
  array.markers.push_back(ball(2, "brida_tip", chain_.positions().back(), 0.1f, 0.9f, 0.1f));
  array.markers.push_back(ball(3, "brida_clamps", isometry(o_now(left_.palm)) * left_.grasp.translation(), 0.1f, 0.5f, 1.0f));
  array.markers.push_back(ball(4, "brida_clamps", isometry(o_now(right_.palm)) * right_.grasp.translation(), 0.1f, 0.5f, 1.0f));
  // Eje de inserción de la ranura: flecha de 4 cm a lo largo de su Z
  auto arrow = base(5, visualization_msgs::msg::Marker::ARROW, "brida_insertion");
  const Eigen::Isometry3d slot = to_tool * InsertionPose();
  arrow.points.push_back(point(slot.translation()));
  arrow.points.push_back(point(slot * Eigen::Vector3d(0, 0, 0.04)));
  arrow.scale.x = 0.003;
  arrow.scale.y = 0.006;
  arrow.scale.z = 0.008;
  arrow.color.r = 1.0f;
  arrow.color.g = 0.6f;
  arrow.color.a = 1.0f;
  array.markers.push_back(std::move(arrow));
  marker_publisher_->publish(array);
}

}  // namespace stonefish_net
