/**
 * @file    cartpole_mpc.cpp
 * @brief   Cartpole MPC example comparing sequential AL-ILS vs. parallel
 *          Consensus ADMM solver. Three tests:
 *          1. Sequential baseline (full horizon)
 *          2. Parallel cold-start on regulation problem (convex-ish)
 *          3. Parallel warm-started from sequential solution
 * @author  Nikolas Sanderson
 */

#include "CartpoleDynamics.h"
#include "OverlappingWindowPartitioner.h"
#include "ConsensusADMMSolver.h"

#include <gtsam/constrained/AugmentedLagrangianOptimizer.h>
#include <gtsam/base/timing.h>

#include <chrono>
#include <iostream>
#include <iomanip>

using namespace pcfg;
using namespace gtsam;

/**
 * Warm-start partition initial values from a full solution.
 */
void warmStartPartitions(PartitionedProblem& pp, const Values& fullSolution) {
  for (size_t p = 0; p < pp.numPartitions(); p++) {
    auto& part = pp.partition(p);
    Values warmInit;
    for (const auto& kv : part.initialValues) {
      if (fullSolution.exists(kv.key)) {
        warmInit.insert(kv.key, fullSolution.at(kv.key));
      } else {
        warmInit.insert(kv.key, kv.value);
      }
    }
    part.initialValues = warmInit;
  }
}

void printTrajectory(const Values& vals, size_t T, size_t maxSteps = 10) {
  for (size_t t = 0; t <= std::min(T, maxSteps); t++) {
    Key k = stateKey(t);
    if (vals.exists(k)) {
      auto x = vals.at<Vector4>(k);
      std::cout << std::setw(5) << t << " | "
                << std::setprecision(4) << x.transpose() << std::endl;
    }
  }
}

int main() {
  // Problem setup
  const size_t T = 100;
  const size_t P = 4;

  CartpoleParams params;
  params.dt = 0.05;
  params.u_max = 10.0;

  // Cost weights
  Matrix44 Q = Matrix44::Identity() * 0.1;
  double R = 0.01;
  Matrix44 Qf = Matrix44::Identity() * 10.0;

  // Goal: pole upright, cart at origin
  Vector4 x_goal;
  x_goal << 0.0, 0.0, 0.0, 0.0;

  // =====================================================================
  // TEST 1: Regulation problem (small perturbation from upright)
  // This is convex-ish — ADMM should converge to the same solution.
  // =====================================================================
  std::cout << "========================================" << std::endl;
  std::cout << "TEST 1: Regulation (near-convex)" << std::endl;
  std::cout << "========================================" << std::endl;

  Vector4 x0_reg;
  x0_reg << 0.5, 0.0, 0.3, 0.0;  // slight displacement + tilt

  // Sequential
  std::cout << "\n--- Sequential ---" << std::endl;
  auto [regProblem, regInit] = buildCartpoleMPC(T, x0_reg, x_goal, params, Q, R, Qf);
  auto alParams = std::make_shared<AugmentedLagrangianParams>();
  alParams->maxIterations = 30;
  alParams->verbose = true;

  auto t1 = std::chrono::high_resolution_clock::now();
  AugmentedLagrangianOptimizer regSeqOpt(regProblem, regInit, alParams);
  Values regSeqResult = regSeqOpt.optimize();
  auto t2 = std::chrono::high_resolution_clock::now();
  double regSeqTime = std::chrono::duration<double>(t2 - t1).count();

  auto [regSeqCost, regSeqEq, regSeqIneq] = regProblem.evaluate(regSeqResult);
  std::cout << "\nSequential:  cost=" << regSeqCost
            << "  eq_vio=" << regSeqEq << "  time=" << regSeqTime << "s" << std::endl;

  // Parallel (cold start)
  std::cout << "\n--- Parallel (cold start) ---" << std::endl;
  auto regPartProblem = partitionCartpoleMPC(T, P, x0_reg, x_goal, params, Q, R, Qf);

  ConsensusADMMParams admmParams;
  admmParams.maxADMMIterations = 100;
  admmParams.maxALIterations = 30;
  admmParams.maxGNIterations = 50;
  admmParams.initialBeta = 0.1;
  admmParams.betaIncreaseFactor = 1.05;
  admmParams.initialMuEq = 100.0;
  admmParams.boundaryTolerance = 1e-3;
  admmParams.constraintTolerance = 1e-3;
  admmParams.verbose = true;
  admmParams.parallel = true;

  auto t3 = std::chrono::high_resolution_clock::now();
  ConsensusADMMSolver regAdmmSolver(regPartProblem, admmParams);
  Values regParResult = regAdmmSolver.solve();
  auto t4 = std::chrono::high_resolution_clock::now();
  double regParTime = std::chrono::duration<double>(t4 - t3).count();

  auto [regParCost, regParEq, regParIneq] = regProblem.evaluate(regParResult);
  std::cout << "\nParallel:    cost=" << regParCost
            << "  eq_vio=" << regParEq << "  time=" << regParTime << "s"
            << "  speedup=" << regSeqTime / regParTime << "x" << std::endl;

  std::cout << "\n--- Trajectory comparison (regulation) ---" << std::endl;
  std::cout << std::setw(5) << "t"
            << " | " << std::setw(40) << "Sequential"
            << " | " << std::setw(40) << "Parallel" << std::endl;
  for (size_t t = 0; t <= std::min(T, (size_t)10); t++) {
    Key k = stateKey(t);
    if (regSeqResult.exists(k) && regParResult.exists(k)) {
      auto xs = regSeqResult.at<Vector4>(k);
      auto xp = regParResult.at<Vector4>(k);
      std::cout << std::setw(5) << t << " | "
                << std::setprecision(4) << xs.transpose() << " | "
                << xp.transpose() << std::endl;
    }
  }

  // =====================================================================
  // TEST 2: Swing-up (sequential baseline)
  // =====================================================================
  std::cout << "\n\n========================================" << std::endl;
  std::cout << "TEST 2: Swing-up (sequential baseline)" << std::endl;
  std::cout << "========================================" << std::endl;

  Vector4 x0_swing;
  x0_swing << 0.0, 0.0, M_PI, 0.0;

  auto [swingProblem, swingInit] = buildCartpoleMPC(T, x0_swing, x_goal, params, Q, R, Qf);
  auto alParams2 = std::make_shared<AugmentedLagrangianParams>();
  alParams2->maxIterations = 30;
  alParams2->verbose = true;

  auto t5 = std::chrono::high_resolution_clock::now();
  AugmentedLagrangianOptimizer swingSeqOpt(swingProblem, swingInit, alParams2);
  Values swingSeqResult = swingSeqOpt.optimize();
  auto t6 = std::chrono::high_resolution_clock::now();
  double swingSeqTime = std::chrono::duration<double>(t6 - t5).count();

  auto [swingSeqCost, swingSeqEq, swingSeqIneq] = swingProblem.evaluate(swingSeqResult);
  std::cout << "\nSequential:  cost=" << swingSeqCost
            << "  eq_vio=" << swingSeqEq << "  time=" << swingSeqTime << "s" << std::endl;

  // =====================================================================
  // TEST 3: Swing-up parallel with sequential warm-start
  // Verifies the ADMM framework can maintain/refine a good solution.
  // =====================================================================
  std::cout << "\n\n========================================" << std::endl;
  std::cout << "TEST 3: Swing-up (warm-started from seq)" << std::endl;
  std::cout << "========================================" << std::endl;

  auto swingPartProblem = partitionCartpoleMPC(T, P, x0_swing, x_goal, params, Q, R, Qf);
  warmStartPartitions(swingPartProblem, swingSeqResult);

  ConsensusADMMParams warmParams;
  warmParams.maxADMMIterations = 50;
  warmParams.maxALIterations = 30;
  warmParams.maxGNIterations = 50;
  warmParams.initialBeta = 0.1;
  warmParams.betaIncreaseFactor = 1.05;
  warmParams.initialMuEq = 100.0;
  warmParams.boundaryTolerance = 1e-4;
  warmParams.constraintTolerance = 1e-4;
  warmParams.verbose = true;
  warmParams.parallel = true;

  auto t7 = std::chrono::high_resolution_clock::now();
  ConsensusADMMSolver warmSolver(swingPartProblem, warmParams);
  Values warmResult = warmSolver.solve();
  auto t8 = std::chrono::high_resolution_clock::now();
  double warmTime = std::chrono::duration<double>(t8 - t7).count();

  auto [warmCost, warmEq, warmIneq] = swingProblem.evaluate(warmResult);
  std::cout << "\nWarm-started parallel:  cost=" << warmCost
            << "  eq_vio=" << warmEq << "  time=" << warmTime << "s" << std::endl;
  std::cout << "Sequential reference:   cost=" << swingSeqCost
            << "  eq_vio=" << swingSeqEq << std::endl;
  std::cout << "Cost ratio (par/seq):   " << warmCost / swingSeqCost << std::endl;

  std::cout << "\n--- Trajectory comparison (warm-started swing-up) ---" << std::endl;
  std::cout << std::setw(5) << "t"
            << " | " << std::setw(40) << "Sequential"
            << " | " << std::setw(40) << "Warm-started" << std::endl;
  for (size_t t = 0; t <= std::min(T, (size_t)10); t++) {
    Key k = stateKey(t);
    if (swingSeqResult.exists(k) && warmResult.exists(k)) {
      auto xs = swingSeqResult.at<Vector4>(k);
      auto xp = warmResult.at<Vector4>(k);
      std::cout << std::setw(5) << t << " | "
                << std::setprecision(4) << xs.transpose() << " | "
                << xp.transpose() << std::endl;
    }
  }

  return 0;
}
