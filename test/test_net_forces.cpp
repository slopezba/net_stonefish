#include <gtest/gtest.h>

#include <Stonefish/core/ConsoleSimulationApp.h>
#include <Stonefish/core/SimulationManager.h>
#include <BulletSoftBody/btSoftMultiBodyDynamicsWorld.h>

#include "stonefish_net/NetForces.h"

namespace
{
class EmptySimulation : public sf::SimulationManager
{
public:
  void BuildScenario() override {}
  int ticks = 0;
};

void post_tick(btDynamicsWorld* world, btScalar)
{
  ++static_cast<EmptySimulation*>(world->getWorldUserInfo())->ticks;
}

class RecordingSolver : public stonefish_net::NetSolver
{
public:
  void begin_step(double dt) override { begin_dt = dt; }
  void end_step(double dt) override { end_dt = dt; }
  const std::vector<Eigen::Vector3f>& positions() const override { return points; }
  double begin_dt = 0, end_dt = 0;
  std::vector<Eigen::Vector3f> points;
};

TEST(NetForces, WithoutANetReinstallsThePostTickAfterInitialConditions)
{
  EmptySimulation simulation;
  sf::ConsoleSimulationApp app("test", "", &simulation);
  simulation.RestartScenario();
  stonefish_net::core::RealtimeReport report;
  stonefish_net::NetForces updates("manipulation_updates", nullptr, &simulation, post_tick, report);
  for (int tick = 0; tick < 2; ++tick) {
    simulation.getDynamicsWorld()->setInternalTickCallback(nullptr, &simulation, false);
    updates.Update(0.005);
    simulation.getDynamicsWorld()->stepSimulation(0.005, 0);
    updates.end_step(0.005);
    EXPECT_EQ(simulation.ticks, tick + 1);
  }
}

TEST(NetForces, WithANetStillUpdatesBothSolverSteps)
{
  EmptySimulation simulation;
  sf::ConsoleSimulationApp app("test", "", &simulation);
  simulation.RestartScenario();
  RecordingSolver solver;
  stonefish_net::core::RealtimeReport report;
  stonefish_net::NetForces forces("net_forces", &solver, &simulation, post_tick, report);
  forces.Update(0.005);
  forces.end_step(0.005);
  EXPECT_DOUBLE_EQ(solver.begin_dt, 0.005);
  EXPECT_DOUBLE_EQ(solver.end_dt, 0.005);
}
}  // namespace
