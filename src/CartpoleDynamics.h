/**
 * @file    CartpoleDynamics.h
 * @brief   Cartpole dynamics model for trajectory optimization experiments.
 *          State: [x, x_dot, theta, theta_dot] (4D)
 *          Control: [F] (1D, horizontal force on cart)
 * @author  Nikolas Sanderson
 */

#pragma once

#include <gtsam/base/Vector.h>
#include <gtsam/base/Matrix.h>
#include <gtsam/base/OptionalJacobian.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/nonlinear/ExpressionFactor.h>
#include <gtsam/nonlinear/expressions.h>
#include <gtsam/constrained/NonlinearEqualityConstraint.h>
#include <gtsam/constrained/NonlinearInequalityConstraint.h>
#include <gtsam/constrained/ConstrainedOptProblem.h>
#include <gtsam/inference/Symbol.h>

namespace pcfg {

// System parameters
struct CartpoleParams {
  double mc = 1.0;     // cart mass [kg]
  double mp = 0.3;     // pole mass [kg]
  double l = 0.5;      // pole half-length [m]
  double g = 9.81;     // gravity [m/s^2]
  double dt = 0.05;    // time step [s]
  double u_max = 10.0; // max force [N]
};

/**
 * Cartpole discrete dynamics using Euler integration.
 * Returns the predicted next state given current state and control.
 * Control is a scalar (double), converted internally to Vector1 for computation.
 */
gtsam::Vector4 cartpoleDynamics(const gtsam::Vector4& state,
                                 const double& control,
                                 const CartpoleParams& params,
                                 gtsam::OptionalJacobian<4, 4> Hx = {},
                                 gtsam::OptionalJacobian<4, 1> Hu = {});

/**
 * Dynamics factor: x_{t+1} - f(x_t, u_t) = 0
 * Used both as a cost factor (with Gaussian noise) and wrapped as an
 * equality constraint via ZeroCostConstraint.
 * Control variable is stored as double (not Vector1) so that
 * ScalarExpressionInequalityConstraint works correctly.
 */
class CartpoleDynamicsFactor : public gtsam::NoiseModelFactor3<gtsam::Vector4,
                                                                double,
                                                                gtsam::Vector4> {
 public:
  using Base = gtsam::NoiseModelFactor3<gtsam::Vector4, double, gtsam::Vector4>;
  CartpoleParams params_;

  CartpoleDynamicsFactor(gtsam::Key x_t, gtsam::Key u_t, gtsam::Key x_next,
                         const CartpoleParams& params,
                         const gtsam::SharedNoiseModel& noise)
      : Base(noise, x_t, u_t, x_next), params_(params) {}

  gtsam::Vector evaluateError(
      const gtsam::Vector4& x_t, const double& u_t,
      const gtsam::Vector4& x_next,
      gtsam::OptionalMatrixType H1 = nullptr,
      gtsam::OptionalMatrixType H2 = nullptr,
      gtsam::OptionalMatrixType H3 = nullptr) const override;

  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        std::make_shared<CartpoleDynamicsFactor>(*this));
  }
};

/**
 * Helper: create a dynamics equality constraint using ZeroCostConstraint.
 */
inline gtsam::NonlinearEqualityConstraint::shared_ptr
makeDynamicsConstraint(gtsam::Key x_t, gtsam::Key u_t, gtsam::Key x_next,
                       const CartpoleParams& params) {
  // Use unit noise model for the inner factor; ZeroCostConstraint
  // will create the constrained version from these sigmas.
  auto noise = gtsam::noiseModel::Isotropic::Sigma(4, 1.0);
  auto factor = std::make_shared<CartpoleDynamicsFactor>(
      x_t, u_t, x_next, params, noise);
  return std::make_shared<gtsam::ZeroCostConstraint>(factor);
}

/**
 * Control bound penalty factor: penalizes |u| > u_max via cost.
 * Uses soft penalty: weight * max(0, u^2 - u_max^2)^2
 * This avoids a GTSAM bug with multiple inequality constraints in AL-ILS.
 */
class ControlBoundPenaltyFactor : public gtsam::NoiseModelFactor1<double> {
 public:
  using Base = gtsam::NoiseModelFactor1<double>;
  double u_max_;

  ControlBoundPenaltyFactor(gtsam::Key u_key, double u_max,
                            const gtsam::SharedNoiseModel& noise)
      : Base(noise, u_key), u_max_(u_max) {}

  gtsam::Vector evaluateError(
      const double& u,
      gtsam::OptionalMatrixType H1 = nullptr) const override {
    double violation = u * u - u_max_ * u_max_;
    if (violation <= 0) {
      if (H1) *H1 = gtsam::Matrix11::Zero();
      return gtsam::Vector1::Zero();
    }
    if (H1) *H1 = gtsam::Matrix11::Constant(2.0 * u);
    return gtsam::Vector1(violation);
  }

  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        std::make_shared<ControlBoundPenaltyFactor>(*this));
  }
};

// Key generation helpers
inline gtsam::Key stateKey(size_t t) { return gtsam::Symbol('x', t); }
inline gtsam::Key controlKey(size_t t) { return gtsam::Symbol('u', t); }

/**
 * Build a full (non-partitioned) cartpole MPC problem.
 */
std::pair<gtsam::ConstrainedOptProblem, gtsam::Values>
buildCartpoleMPC(size_t T, const gtsam::Vector4& x0,
                 const gtsam::Vector4& x_goal,
                 const CartpoleParams& params,
                 const gtsam::Matrix44& Q, double R,
                 const gtsam::Matrix44& Qf);

}  // namespace pcfg
