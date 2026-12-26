#include <chrono/physics/ChBody.h>
#include <chrono/physics/ChSystemNSC.h>
#include <fstream>
#include <iomanip>
#include <memory>

int main(int argc, char **argv) {
  if (argc != 2)
    return 1;
  chrono::ChSystemNSC system;
  auto body = std::make_shared<chrono::ChBody>();
  system.AddBody(body);
  system.SetGravitationalAcceleration({0, -9.81, 0});
  for (int i = 0; i < 100; ++i)
    system.DoStepDynamics(.001);
  std::ofstream out(argv[1]);
  out << std::setprecision(16) << -body->GetPosDt().y() << '\n';
  return out ? 0 : 2;
}
