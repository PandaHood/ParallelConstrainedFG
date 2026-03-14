/**
 * Minimal test to isolate heap corruption.
 */
#include "CartpoleDynamics.h"

#include <gtsam/constrained/AugmentedLagrangianOptimizer.h>
#include <gtsam/constrained/ConstrainedOptProblem.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/linear/NoiseModel.h>

#include <iostream>

using namespace gtsam;
using namespace pcfg;

// Test 1: Just dynamics evaluation (no optimizer)
void testDynamicsEval() {
  std::cout << "Test: Dynamics evaluation... ";
  CartpoleParams p;
  Vector4 x; x << 0, 0, 0.5, 0;
  double u = 1.0;

  Matrix44 Hx;
  Matrix41 Hu;
  Vector4 next = cartpoleDynamics(x, u, p, Hx, Hu);
  std::cout << "next=" << next.transpose() << " PASSED" << std::endl;
}

// Test 2: Factor evaluation (no optimizer)
void testFactorEval() {
  std::cout << "Test: Factor evaluation... ";
  CartpoleParams p;
  auto noise = noiseModel::Isotropic::Sigma(4, 1.0);
  CartpoleDynamicsFactor f(stateKey(0), controlKey(0), stateKey(1), p, noise);

  Vector4 x0; x0 << 0, 0, 0.5, 0;
  double u0 = 1.0;
  Vector4 x1; x1 << 0.1, 0.1, 0.5, -0.1;

  Values vals;
  vals.insert(stateKey(0), x0);
  vals.insert(controlKey(0), u0);
  vals.insert(stateKey(1), x1);

  double err = f.error(vals);
  std::cout << "error=" << err << " PASSED" << std::endl;
}

// Test 3: Optimizer with just priors (no custom factors)
void testPriorsOnly() {
  std::cout << "Test: Optimizer with priors only... ";

  NonlinearFactorGraph costs;
  NonlinearEqualityConstraints eqs;
  NonlinearInequalityConstraints ineqs;
  Values init;

  Vector4 goal = Vector4::Zero();
  auto noise = noiseModel::Isotropic::Sigma(4, 1.0);

  for (size_t t = 0; t <= 3; t++) {
    costs.emplace_shared<PriorFactor<Vector4>>(stateKey(t), goal, noise);
    Vector4 x; x << 0.1*t, 0, 0, 0;
    init.insert(stateKey(t), x);
  }

  ConstrainedOptProblem problem(costs, eqs, ineqs);
  auto alp = std::make_shared<AugmentedLagrangianParams>();
  alp->maxIterations = 5;
  AugmentedLagrangianOptimizer opt(problem, init, alp);
  Values result = opt.optimize();
  std::cout << "PASSED" << std::endl;
}

// Test 4: Optimizer with dynamics constraint (ZeroCostConstraint)
void testWithDynamics() {
  std::cout << "Test: Optimizer with dynamics constraint... ";

  NonlinearFactorGraph costs;
  NonlinearEqualityConstraints eqs;
  NonlinearInequalityConstraints ineqs;
  Values init;

  CartpoleParams p;
  p.dt = 0.1;

  Vector4 goal = Vector4::Zero();
  auto noise = noiseModel::Isotropic::Sigma(4, 1.0);
  auto cnoise = noiseModel::Isotropic::Sigma(1, 1.0);

  // Just 1 time step: x0, u0, x1
  Vector4 x0; x0 << 0, 0, 0.3, 0;
  init.insert(stateKey(0), x0);
  init.insert(controlKey(0), 0.0);
  init.insert(stateKey(1), x0);  // same as x0 for init

  // Costs
  costs.emplace_shared<PriorFactor<Vector4>>(stateKey(0), goal, noise);
  costs.emplace_shared<PriorFactor<Vector4>>(stateKey(1), goal, noise);
  costs.emplace_shared<PriorFactor<double>>(controlKey(0), 0.0, cnoise);

  // Dynamics constraint
  eqs.push_back(makeDynamicsConstraint(stateKey(0), controlKey(0), stateKey(1), p));

  ConstrainedOptProblem problem(costs, eqs, ineqs);
  auto alp = std::make_shared<AugmentedLagrangianParams>();
  alp->maxIterations = 5;
  alp->verbose = true;
  AugmentedLagrangianOptimizer opt(problem, init, alp);
  Values result = opt.optimize();
  std::cout << "PASSED" << std::endl;
}

// Test 5: control bounds as soft penalty
void testWithControlBounds() {
  std::cout << "Test: Control bound penalty factor... ";

  NonlinearFactorGraph costs;
  NonlinearEqualityConstraints eqs;
  NonlinearInequalityConstraints ineqs;
  Values init;

  auto cnoise = noiseModel::Isotropic::Sigma(1, 1.0);
  auto bound_noise = noiseModel::Isotropic::Sigma(1, 0.1);

  init.insert(controlKey(0), 15.0);  // start violating bound
  costs.emplace_shared<PriorFactor<double>>(controlKey(0), 0.0, cnoise);
  costs.emplace_shared<ControlBoundPenaltyFactor>(controlKey(0), 10.0, bound_noise);

  ConstrainedOptProblem problem(costs, eqs, ineqs);
  auto alp = std::make_shared<AugmentedLagrangianParams>();
  alp->maxIterations = 5;
  AugmentedLagrangianOptimizer opt(problem, init, alp);
  Values result = opt.optimize();
  double u = result.at<double>(controlKey(0));
  assert(std::abs(u) <= 10.5 && "Control should be within bounds");
  std::cout << "u=" << u << " PASSED" << std::endl;
}

int main(int argc, char* argv[]) {
  std::cout << "=== Minimal Tests ===" << std::endl;
  if (argc > 1) {
    int t = std::atoi(argv[1]);
    if (t == 1) testDynamicsEval();
    else if (t == 2) testFactorEval();
    else if (t == 3) testPriorsOnly();
    else if (t == 4) testWithDynamics();
    else if (t == 5) testWithControlBounds();
  } else {
    testDynamicsEval();
    testFactorEval();
    testPriorsOnly();
    testWithDynamics();
    testWithControlBounds();
  }
  std::cout << "All tests passed!" << std::endl;
  return 0;
}
