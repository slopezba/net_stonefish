// Cinta flexible (la brida) como cadena de partículas con XPBD: restricciones de distancia (inextensible) y de
// flexión con rigidez distinta en el eje delgado y en el ancho, más peso aparente, masa añadida y arrastre
// hidrodinámico. Uno o varios tramos siguen las poses de las pinzas; el resto se deforma con su movimiento.
// El acoplamiento es de un solo sentido: no calcula fuerzas sobre quien la sujeta. Sin ROS ni Stonefish.
#pragma once

#include <array>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace stonefish_net::core
{

struct RibbonParams
{
  int segments = 6;                 // tramos; hay segments + 1 partículas
  double length = 0.593;            // m
  double width = 0.008;             // m, dimensión ancha de la sección
  double thickness = 0.0015;        // m, dimensión delgada
  double young = 1.5e9;             // Pa (ya con stiffness_scale)
  double density = 1140.0;          // kg/m³ del material
  double thin_bending_scale = 1.0;  // multiplica solo la rigidez de flexión del eje delgado
  double fluid_density = 1000.0;    // kg/m³ del agua
  double added_mass_scale = 1.0;    // 0 desactiva la masa añadida; 1 es la de una placa plana
  double drag_thin = 1.9;           // Cd al moverse en el eje delgado (cara ancha de frente)
  double drag_wide = 2.0;           // Cd al moverse en el eje ancho (canto de frente)
  double drag_tangent = 0.02;       // Cf al moverse a lo largo de la cinta
  Eigen::Vector3d gravity = Eigen::Vector3d(0.0, 0.0, 9.81);  // m/s² en el mundo (Stonefish: z hacia abajo)
  Eigen::Vector3d axis = Eigen::Vector3d(0.0, 0.0, -1.0);     // dirección del arco en el marco del asset
  Eigen::Vector3d thin = Eigen::Vector3d(0.0, 1.0, 0.0);      // eje delgado en el marco del asset (⟂ axis)
  int clamp_particle = 3;           // partícula que ocupa la pinza
  int clamp_neighbors = 1;          // partículas a cada lado también sujetas (longitud de sujeción)
  int substeps = 4;                 // subpasos XPBD por paso de física
  int iterations = 2;               // iteraciones de restricciones por subpaso
};

// Lanza std::invalid_argument si algún parámetro está fuera de rango.
void validate(const RibbonParams& params);

struct RibbonClamp
{
  int particle;
  int neighbors;
};

class RibbonChain
{
public:
  explicit RibbonChain(const RibbonParams& params);
  // Pinzas ordenadas desde la raíz, con al menos una partícula libre entre grupos.
  RibbonChain(const RibbonParams& params, const std::vector<RibbonClamp>& clamps);

  // Cadena recta con la pose `clamp` (marco del asset, origen en la partícula sujeta) y velocidades nulas.
  void reset(const Eigen::Isometry3d& clamp);
  // Avanza dt segundos con la pose de la pinza al final del paso.
  void step(double dt, const Eigen::Isometry3d& clamp);
  void reset(const std::vector<Eigen::Isometry3d>& clamps);
  void step(double dt, const std::vector<Eigen::Isometry3d>& clamps);

  // Cada vano une las partículas sujetas interiores de dos pinzas consecutivas.
  std::array<int, 2> span_particles(std::size_t span = 0) const;
  double span_arc_length(std::size_t span = 0) const;
  double span_chord(std::size_t span = 0) const;

  const std::vector<Eigen::Vector3d>& positions() const { return x_; }
  // Pose de la partícula `index` en el mundo, con la orientación del marco del asset: sin deformar, es la de la
  // pinza. Para el último índice se usa el último tramo.
  Eigen::Isometry3d particle_pose(int index) const;
  Eigen::Isometry3d tip_pose() const { return particle_pose(params_.segments); }
  // Pose de un tramo (entre las partículas index e index + 1): su origen en el punto medio.
  Eigen::Isometry3d segment_pose(int index) const;
  // Si la cuerda excede el arco, el dibujo reparte la separación sobrante entre los dos extremos del vano.
  std::array<Eigen::Vector3d, 2> segment_endpoints(int index) const;
  double segment_length() const { return ds_; }
  const RibbonParams& params() const { return params_; }

private:
  struct Frame
  {
    Eigen::Vector3d tangent, thin, wide;
  };
  struct Span
  {
    int first, last;
    bool taut = false;
  };
  void reset(const Eigen::Isometry3d* clamps);
  void step(double dt, const Eigen::Isometry3d* clamps);
  Eigen::Vector3d target(int i, const Eigen::Isometry3d& pose, std::size_t clamp) const;
  void lay_span(std::vector<Eigen::Vector3d>& positions, const Span& span) const;
  void constrain_lengths();
  bool pinned(int i) const;
  double inverse_mass(int i) const;
  // Longitud de cinta que representa la partícula (la mitad en los extremos)
  double length_share(int i) const;
  void compute_frames();
  Frame particle_frame(int i) const;
  Eigen::Matrix3d basis_local() const;
  Eigen::Isometry3d pose_from(const Eigen::Vector3d& position, const Frame& frame) const;

  RibbonParams params_;
  std::vector<RibbonClamp> clamps_;
  std::vector<int> pin_owner_;
  std::vector<Span> spans_;
  std::vector<int> segment_span_;
  double ds_ = 0, mass_ = 0, end_mass_ = 0;
  double stretch_compliance_ = 0, bend_compliance_thin_ = 0, bend_compliance_wide_ = 0;
  double weight_per_particle_ = 0;
  Eigen::Matrix3d clamp_rotation_ = Eigen::Matrix3d::Identity();
  std::vector<Eigen::Vector3d> x_, v_, predicted_;
  std::vector<Frame> frames_;  // por tramo
  std::vector<double> stretch_lambda_, bend_thin_lambda_, bend_wide_lambda_;
  std::vector<Eigen::Isometry3d> clamp_poses_, substep_poses_;
  std::vector<double> substep_mass_;
};

}  // namespace stonefish_net::core
