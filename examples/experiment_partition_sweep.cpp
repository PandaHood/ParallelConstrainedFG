/**
 * @file    experiment_partition_sweep.cpp
 * @brief   Experiment 2 (Section III-B): Partition Sweep.
 *          Fix T=400, sweep P in {1, 2, 4, 8, 16}. Report wall-clock time,
 *          speedup, and ADMM iterations to convergence.
 *          Uses regulation problem (near-convex) for fair cold-start comparison.
 * @author  Nikolas Sanderson
 */

#include "CartpoleDynamics.h"
#include "OverlappingWindowPartitioner.h"
#include "ConsensusADMMSolver.h"

#include <gtsam/constrained/AugmentedLagrangianOptimizer.h>

#include <chrono>
#include <iostream>
#include <iomanip>
#include <vector>

using namespace pcfg;
using namespace gtsam;

int main() {
  const size_t T = 2000;
  std::vector<size_t> partitions = {1, 2, 4, 8, 16};

  CartpoleParams params;
  params.dt = 0.05;
  params.u_max = 10.0;

  // Regulation: small perturbation from upright (near-convex)
  Vector4 x0;
  x0 << 0.5, 0.0, 0.3, 0.0;
  Vector4 x_goal = Vector4::Zero();

  Matrix44 Q = Matrix44::Identity() * 0.1;
  double R = 0.01;
  Matrix44 Qf = Matrix44::Identity() * 10.0;

  // Baseline: sequential solve (P=1)
  auto [seqProblem, seqInit] = buildCartpoleMPC(T, x0, x_goal, params, Q, R, Qf);
  auto alParams = std::make_shared<AugmentedLagrangianParams>();
  alParams->maxIterations = 20;

  auto t1 = std::chrono::high_resolution_clock::now();
  AugmentedLagrangianOptimizer seqOpt(seqProblem, seqInit, alParams);
  Values seqResult = seqOpt.optimize();
  auto t2 = std::chrono::high_resolution_clock::now();
  double baselineTime = std::chrono::duration<double>(t2 - t1).count();

  auto [seqCost, seqEq, seqIneq] = seqProblem.evaluate(seqResult);

  std::cout << "T = " << T << ", Baseline sequential time: " << baselineTime << " s"
            << ", cost: " << seqCost << ", eq_vio: " << seqEq << "\n" << std::endl;

  std::cout << std::setw(6) << "P"
            << " | " << std::setw(14) << "Time (s)"
            << " | " << std::setw(10) << "Speedup"
            << " | " << std::setw(12) << "ADMM Iters"
            << " | " << std::setw(14) << "BoundaryErr"
            << " | " << std::setw(14) << "EqViolation"
            << " | " << std::setw(14) << "Cost"
            << std::endl;
  std::cout << std::string(100, '-') << std::endl;

  // Print sequential baseline
  std::cout << std::setw(6) << 1
            << " | " << std::setw(14) << std::setprecision(4) << baselineTime
            << " | " << std::setw(10) << "1.000"
            << " | " << std::setw(12) << "-"
            << " | " << std::setw(14) << "-"
            << " | " << std::setw(14) << std::setprecision(6) << seqEq
            << " | " << std::setw(14) << std::setprecision(6) << seqCost
            << std::endl;

  for (size_t P : partitions) {
    if (P == 1) continue;

    auto partProblem = partitionCartpoleMPC(T, P, x0, x_goal, params, Q, R, Qf);

    ConsensusADMMParams admmParams;
    // Scale inner iterations inversely with P to keep total work manageable
    admmParams.maxADMMIterations = 50;
    admmParams.maxALIterations = 5;
    admmParams.maxGNIterations = 10;
    admmParams.initialBeta = 0.1;
    admmParams.betaIncreaseFactor = 1.05;
    admmParams.initialMuEq = 100.0;
    admmParams.boundaryTolerance = 1e-3;
    admmParams.constraintTolerance = 1e-3;
    admmParams.parallel = true;

    auto t3 = std::chrono::high_resolution_clock::now();
    ConsensusADMMSolver solver(partProblem, admmParams);
    Values parResult = solver.solve();
    auto t4 = std::chrono::high_resolution_clock::now();
    double parTime = std::chrono::duration<double>(t4 - t3).count();

    const auto& progress = solver.progress();
    size_t admmIters = progress.size();
    double boundaryErr = progress.empty() ? 0 : progress.back().maxBoundaryDisagreement;

    auto [pc, pe, pi] = seqProblem.evaluate(parResult);

    std::cout << std::setw(6) << P
              << " | " << std::setw(14) << std::setprecision(4) << parTime
              << " | " << std::setw(10) << std::setprecision(3) << baselineTime / parTime
              << " | " << std::setw(12) << admmIters
              << " | " << std::setw(14) << std::setprecision(6) << boundaryErr
              << " | " << std::setw(14) << std::setprecision(6) << pe
              << " | " << std::setw(14) << std::setprecision(6) << pc
              << std::endl;
  }

  return 0;
}
