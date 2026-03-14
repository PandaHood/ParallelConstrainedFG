/**
 * @file    test_consensus_admm.cpp
 * @brief   Tests for the Consensus ADMM solver. Validates that partitioned
 *          solve converges to a similar solution as sequential AL-ILS.
 * @author  Nikolas Sanderson
 */

#include "CartpoleDynamics.h"
#include "OverlappingWindowPartitioner.h"
#include "ConsensusADMMSolver.h"

#include <gtsam/constrained/AugmentedLagrangianOptimizer.h>

#include <cassert>
#include <cmath>
#include <iostream>

using namespace pcfg;
using namespace gtsam;

void testSequentialSolve() {
  std::cout << "Test: Sequential AL-ILS solve... ";

  CartpoleParams params;
  params.dt = 0.1;
  params.u_max = 15.0;

  Vector4 x0;
  x0 << 0, 0, 0.5, 0;  // small angle
  Vector4 x_goal = Vector4::Zero();

  Matrix44 Q = Matrix44::Identity() * 1.0;
  double R = 0.1;
  Matrix44 Qf = Matrix44::Identity() * 10.0;

  size_t T = 20;
  auto [problem, initValues] = buildCartpoleMPC(T, x0, x_goal, params, Q, R, Qf);

  auto alParams = std::make_shared<AugmentedLagrangianParams>();
  alParams->maxIterations = 20;

  AugmentedLagrangianOptimizer optimizer(problem, initValues, alParams);
  Values result = optimizer.optimize();

  auto [cost, eqVio, ineqVio] = problem.evaluate(result);
  std::cout << "cost=" << cost << " eqVio=" << eqVio << " ineqVio=" << ineqVio;

  // Should converge to something reasonable
  assert(eqVio < 1.0 && "Equality constraint violation too large");
  std::cout << " PASSED" << std::endl;
}

void testPartitionedSolve() {
  std::cout << "Test: Partitioned ADMM solve... ";

  CartpoleParams params;
  params.dt = 0.1;
  params.u_max = 15.0;

  Vector4 x0;
  x0 << 0, 0, 0.5, 0;
  Vector4 x_goal = Vector4::Zero();

  Matrix44 Q = Matrix44::Identity() * 1.0;
  double R = 0.1;
  Matrix44 Qf = Matrix44::Identity() * 10.0;

  size_t T = 20;
  size_t P = 2;

  auto partProblem = partitionCartpoleMPC(T, P, x0, x_goal, params, Q, R, Qf);

  ConsensusADMMParams admmParams;
  admmParams.maxADMMIterations = 20;
  admmParams.maxALIterations = 10;
  admmParams.parallel = false;  // sequential for determinism in tests
  admmParams.verbose = false;

  ConsensusADMMSolver solver(partProblem, admmParams);
  Values result = solver.solve();

  // Check that result contains all keys
  for (size_t t = 0; t <= T; t++) {
    assert(result.exists(stateKey(t)));
  }
  for (size_t t = 0; t < T; t++) {
    assert(result.exists(controlKey(t)));
  }

  // Check that boundary disagreement decreased
  const auto& progress = solver.progress();
  assert(!progress.empty());
  if (progress.size() > 1) {
    assert(progress.back().maxBoundaryDisagreement <=
           progress.front().maxBoundaryDisagreement + 1e-6);
  }

  std::cout << "boundary=" << progress.back().maxBoundaryDisagreement
            << " PASSED" << std::endl;
}

void testCorrectnessCheck() {
  std::cout << "Test: Correctness (sequential vs partitioned)... ";

  CartpoleParams params;
  params.dt = 0.1;
  params.u_max = 15.0;

  Vector4 x0;
  x0 << 0, 0, 0.3, 0;
  Vector4 x_goal = Vector4::Zero();

  Matrix44 Q = Matrix44::Identity() * 1.0;
  double R = 0.1;
  Matrix44 Qf = Matrix44::Identity() * 10.0;

  size_t T = 10;

  // Sequential
  auto [seqProblem, seqInit] = buildCartpoleMPC(T, x0, x_goal, params, Q, R, Qf);
  auto alParams = std::make_shared<AugmentedLagrangianParams>();
  alParams->maxIterations = 30;
  AugmentedLagrangianOptimizer seqOpt(seqProblem, seqInit, alParams);
  Values seqResult = seqOpt.optimize();
  auto [seqCost, seqEq, seqIneq] = seqProblem.evaluate(seqResult);

  // Partitioned (P=2)
  auto partProblem = partitionCartpoleMPC(T, 2, x0, x_goal, params, Q, R, Qf);
  ConsensusADMMParams admmParams;
  admmParams.maxADMMIterations = 30;
  admmParams.maxALIterations = 15;
  admmParams.parallel = false;

  ConsensusADMMSolver solver(partProblem, admmParams);
  Values parResult = solver.solve();
  auto [parCost, parEq, parIneq] = seqProblem.evaluate(parResult);

  std::cout << "seqCost=" << seqCost << " parCost=" << parCost;

  // Costs should be in the same ballpark (within 50% for this simple test)
  double costRatio = parCost / (seqCost + 1e-10);
  assert(costRatio < 2.0 && costRatio > 0.5 &&
         "Partitioned cost diverged significantly from sequential");

  std::cout << " PASSED" << std::endl;
}

int main() {
  std::cout << "=== Consensus ADMM Tests ===" << std::endl;
  testSequentialSolve();
  testPartitionedSolve();
  testCorrectnessCheck();
  std::cout << "All tests passed!" << std::endl;
  return 0;
}
