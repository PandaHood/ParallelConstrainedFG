/**
 * @file    experiment_boundary_convergence.cpp
 * @brief   Experiment 3 (Section III-C): Boundary Convergence.
 *          Fix T=200, P=4. Track boundary disagreement and physical
 *          constraint violation across ADMM iterations.
 * @author  Nikolas Sanderson
 */

#include "CartpoleDynamics.h"
#include "OverlappingWindowPartitioner.h"
#include "ConsensusADMMSolver.h"

#include <chrono>
#include <iostream>
#include <iomanip>
#include <fstream>

using namespace pcfg;
using namespace gtsam;

int main() {
  const size_t T = 200;
  const size_t P = 4;

  CartpoleParams params;
  params.dt = 0.05;
  params.u_max = 10.0;

  Vector4 x0;
  x0 << 0.0, 0.0, M_PI, 0.0;
  Vector4 x_goal = Vector4::Zero();

  Matrix44 Q = Matrix44::Identity() * 0.1;
  double R = 0.01;
  Matrix44 Qf = Matrix44::Identity() * 10.0;

  auto partProblem = partitionCartpoleMPC(T, P, x0, x_goal, params, Q, R, Qf);

  ConsensusADMMParams admmParams;
  admmParams.maxADMMIterations = 50;
  admmParams.maxALIterations = 10;
  admmParams.boundaryTolerance = 1e-4;
  admmParams.constraintTolerance = 1e-4;
  admmParams.parallel = true;
  admmParams.verbose = true;

  ConsensusADMMSolver solver(partProblem, admmParams);
  Values result = solver.solve();

  // Output convergence data to CSV
  std::ofstream csv("boundary_convergence.csv");
  csv << "iteration,boundary_disagreement,max_eq_violation,max_ineq_violation,total_cost\n";

  std::cout << "\n=== Convergence History ===" << std::endl;
  std::cout << std::setw(6) << "Iter"
            << " | " << std::setw(16) << "BoundaryDisagree"
            << " | " << std::setw(16) << "MaxEqViolation"
            << " | " << std::setw(16) << "MaxIneqViolation"
            << " | " << std::setw(12) << "TotalCost"
            << std::endl;
  std::cout << std::string(80, '-') << std::endl;

  for (const auto& info : solver.progress()) {
    double maxEq = *std::max_element(info.partitionEqViolations.begin(),
                                      info.partitionEqViolations.end());
    double maxIneq = *std::max_element(info.partitionIneqViolations.begin(),
                                        info.partitionIneqViolations.end());

    std::cout << std::setw(6) << info.iteration
              << " | " << std::setw(16) << std::setprecision(8) << info.maxBoundaryDisagreement
              << " | " << std::setw(16) << std::setprecision(8) << maxEq
              << " | " << std::setw(16) << std::setprecision(8) << maxIneq
              << " | " << std::setw(12) << std::setprecision(6) << info.totalCost
              << std::endl;

    csv << info.iteration << ","
        << info.maxBoundaryDisagreement << ","
        << maxEq << ","
        << maxIneq << ","
        << info.totalCost << "\n";
  }

  csv.close();
  std::cout << "\nConvergence data written to boundary_convergence.csv" << std::endl;

  return 0;
}
