/**
 * @file    CartpoleDynamics.cpp
 * @author  Nikolas Sanderson
 */

#include "CartpoleDynamics.h"

#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/slam/PriorFactor.h>

#include <cmath>

namespace pcfg {

using gtsam::Matrix, gtsam::Vector, gtsam::Vector1, gtsam::Vector4;
using gtsam::Key, gtsam::Values, gtsam::Symbol;
using gtsam::Double_;

/* ************************************************************************* */
Vector4 cartpoleDynamics(const Vector4& state, const double& control,
                          const CartpoleParams& p,
                          gtsam::OptionalJacobian<4, 4> Hx,
                          gtsam::OptionalJacobian<4, 1> Hu) {
  double x = state(0), xd = state(1), th = state(2), thd = state(3);
  double u = control;
  double mc = p.mc, mp = p.mp, l = p.l, g = p.g, dt = p.dt;

  double s = std::sin(th), c = std::cos(th);
  double total_mass = mc + mp;
  double denom = total_mass - mp * c * c;

  // Continuous-time accelerations
  double xdd = (u + mp * s * (l * thd * thd + g * c)) / denom;
  double thdd = (-u * c - mp * l * thd * thd * c * s -
                  total_mass * g * s) / (l * denom);

  // Euler integration
  Vector4 next;
  next(0) = x + dt * xd;
  next(1) = xd + dt * xdd;
  next(2) = th + dt * thd;
  next(3) = thd + dt * thdd;

  if (Hx || Hu) {
    double eps = 1e-6;

    if (Hx) {
      gtsam::Matrix44 J = gtsam::Matrix44::Zero();
      for (int i = 0; i < 4; i++) {
        Vector4 sp = state, sm = state;
        sp(i) += eps;
        sm(i) -= eps;
        Vector4 fp = cartpoleDynamics(sp, control, p);
        Vector4 fm = cartpoleDynamics(sm, control, p);
        J.col(i) = (fp - fm) / (2.0 * eps);
      }
      *Hx = J;
    }
    if (Hu) {
      Eigen::Matrix<double, 4, 1> J;
      double up = control + eps;
      double um = control - eps;
      Vector4 fp = cartpoleDynamics(state, up, p);
      Vector4 fm = cartpoleDynamics(state, um, p);
      J = (fp - fm) / (2.0 * eps);
      *Hu = J;
    }
  }

  return next;
}

/* ************************************************************************* */
gtsam::Vector CartpoleDynamicsFactor::evaluateError(
    const Vector4& x_t, const double& u_t, const Vector4& x_next,
    gtsam::OptionalMatrixType H1,
    gtsam::OptionalMatrixType H2,
    gtsam::OptionalMatrixType H3) const {
  gtsam::Matrix44 Hx;
  gtsam::Matrix41 Hu;
  Vector4 predicted = cartpoleDynamics(
      x_t, u_t, params_,
      (H1 || H2) ? &Hx : nullptr,
      (H1 || H2) ? &Hu : nullptr);

  if (H1) *H1 = -Hx;
  if (H2) *H2 = -Hu;
  if (H3) *H3 = gtsam::Matrix44::Identity();

  return x_next - predicted;
}

/* ************************************************************************* */

/* ************************************************************************* */
std::pair<gtsam::ConstrainedOptProblem, Values>
buildCartpoleMPC(size_t T, const Vector4& x0, const Vector4& x_goal,
                 const CartpoleParams& params,
                 const gtsam::Matrix44& Q, double R,
                 const gtsam::Matrix44& Qf) {
  gtsam::NonlinearFactorGraph costs;
  gtsam::NonlinearEqualityConstraints eqConstraints;
  gtsam::NonlinearInequalityConstraints ineqConstraints;
  Values initValues;

  // Initial state prior (hard constraint)
  auto init_noise = gtsam::noiseModel::Constrained::All(4);
  eqConstraints.emplace_shared<gtsam::ZeroCostConstraint>(
      std::make_shared<gtsam::PriorFactor<Vector4>>(stateKey(0), x0, init_noise));

  // Cost noise models
  auto state_noise = gtsam::noiseModel::Gaussian::SqrtInformation(
      Q.llt().matrixL().transpose());
  auto control_noise = gtsam::noiseModel::Isotropic::Sigma(1, 1.0 / std::sqrt(R));
  auto terminal_noise = gtsam::noiseModel::Gaussian::SqrtInformation(
      Qf.llt().matrixL().transpose());

  // Stage costs and constraints
  for (size_t t = 0; t < T; t++) {
    // State tracking cost
    costs.emplace_shared<gtsam::PriorFactor<Vector4>>(
        stateKey(t), x_goal, state_noise);

    // Control cost (double, not Vector1)
    costs.emplace_shared<gtsam::PriorFactor<double>>(
        controlKey(t), 0.0, control_noise);

    // Dynamics constraint: x_{t+1} = f(x_t, u_t)
    eqConstraints.push_back(makeDynamicsConstraint(
        stateKey(t), controlKey(t), stateKey(t + 1), params));

    // Control bounds (soft penalty in cost to avoid GTSAM ineq constraint bug)
    auto bound_noise = gtsam::noiseModel::Isotropic::Sigma(1, 0.1);
    costs.emplace_shared<ControlBoundPenaltyFactor>(
        controlKey(t), params.u_max, bound_noise);
  }

  // Terminal cost
  costs.emplace_shared<gtsam::PriorFactor<Vector4>>(
      stateKey(T), x_goal, terminal_noise);

  // Initial values
  for (size_t t = 0; t <= T; t++) {
    double alpha = static_cast<double>(t) / T;
    Vector4 x_init = (1.0 - alpha) * x0 + alpha * x_goal;
    initValues.insert(stateKey(t), x_init);
  }
  for (size_t t = 0; t < T; t++) {
    initValues.insert(controlKey(t), 0.0);
  }

  gtsam::ConstrainedOptProblem problem(costs, eqConstraints, ineqConstraints);
  return {problem, initValues};
}

}  // namespace pcfg
