/**
 * @file    experiment_horizon_scaling.cpp
 * @brief   Experiment 1 (Section III-A): Horizon Scaling.
 *          Sequential AL-ILS solve time grows with horizon length T while
 *          the partitioned solver's wall-clock time stays roughly constant
 *          when P scales proportionally (P = T/50).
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
  std::vector<size_t> horizons = {50, 100, 200, 400};
  const size_t windowSize = 50;

  CartpoleParams params;
  params.dt = 0.05;
  params.u_max = 10.0;

  Vector4 x0;
  x0 << 0.0, 0.0, M_PI, 0.0;
  Vector4 x_goal = Vector4::Zero();

  Matrix44 Q = Matrix44::Identity() * 0.1;
  double R = 0.01;
  Matrix44 Qf = Matrix44::Identity() * 10.0;

  std::cout << std::setw(8) << "T"
            << " | " << std::setw(8) << "P"
            << " | " << std::setw(14) << "Seq Time (s)"
            << " | " << std::setw(14) << "Par Time (s)"
            << " | " << std::setw(10) << "Speedup"
            << " | " << std::setw(14) << "Seq EqVio"
            << " | " << std::setw(14) << "Par EqVio"
            << std::endl;
  std::cout << std::string(100, '-') << std::endl;

  for (size_t T : horizons) {
    size_t P = std::max((size_t)1, T / windowSize);

    // Sequential solve
    auto [seqProblem, seqInit] = buildCartpoleMPC(T, x0, x_goal, params, Q, R, Qf);
    auto alParams = std::make_shared<AugmentedLagrangianParams>();
    alParams->maxIterations = 20;

    auto t1 = std::chrono::high_resolution_clock::now();
    AugmentedLagrangianOptimizer seqOpt(seqProblem, seqInit, alParams);
    Values seqResult = seqOpt.optimize();
    auto t2 = std::chrono::high_resolution_clock::now();
    double seqTime = std::chrono::duration<double>(t2 - t1).count();
    auto [seqCost, seqEqVio, seqIneqVio] = seqProblem.evaluate(seqResult);

    // Parallel solve
    double parTime = 0;
    double parEqVio = 0;
    if (P > 1) {
      auto partProblem = partitionCartpoleMPC(T, P, x0, x_goal, params, Q, R, Qf);
      ConsensusADMMParams admmParams;
      admmParams.maxADMMIterations = 30;
      admmParams.maxALIterations = 10;
      admmParams.parallel = true;

      auto t3 = std::chrono::high_resolution_clock::now();
      ConsensusADMMSolver solver(partProblem, admmParams);
      Values parResult = solver.solve();
      auto t4 = std::chrono::high_resolution_clock::now();
      parTime = std::chrono::duration<double>(t4 - t3).count();
      auto [pc, pe, pi] = seqProblem.evaluate(parResult);
      parEqVio = pe;
    } else {
      parTime = seqTime;
      parEqVio = seqEqVio;
    }

    std::cout << std::setw(8) << T
              << " | " << std::setw(8) << P
              << " | " << std::setw(14) << std::setprecision(4) << seqTime
              << " | " << std::setw(14) << std::setprecision(4) << parTime
              << " | " << std::setw(10) << std::setprecision(3) << seqTime / parTime
              << " | " << std::setw(14) << std::setprecision(6) << seqEqVio
              << " | " << std::setw(14) << std::setprecision(6) << parEqVio
              << std::endl;
  }

  return 0;
}
