/**
 * @file    BiasedPriorFactor.h
 * @brief   Biased prior factor for ADMM consensus on partition boundaries.
 *          Implements Equation (7) from the paper: the quadratic penalty
 *          (beta/2) * ||q_s(theta_sp, z_s) + lambda_s / beta||^2
 *          which acts as a soft prior pulling shared boundary variables
 *          toward the current edge variable estimate.
 * @author  Nikolas Sanderson
 */

#pragma once

#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/base/Vector.h>
#include <gtsam/base/Matrix.h>

namespace pcfg {

/**
 * BiasedPriorFactor: a unary factor on a variable key that penalizes
 * deviation from a target value z, with an additive bias term lambda/beta.
 *
 * Error: e = (x - z) + lambda / beta
 * Cost:  (beta/2) * ||e||^2
 *
 * This is expressed as a NoiseModelFactor with noise sigma = 1/sqrt(beta)
 * and unwhitened error = (x - z) + lambda/beta.
 *
 * For Euclidean variables (R^n), q_s(theta, z) = theta - z.
 */
template <typename T>
class BiasedPriorFactor : public gtsam::NoiseModelFactor1<T> {
 public:
  using Base = gtsam::NoiseModelFactor1<T>;
  using This = BiasedPriorFactor<T>;
  using shared_ptr = std::shared_ptr<This>;

 private:
  T z_;              // edge variable (target)
  gtsam::Vector lambda_;  // dual variable
  double beta_;      // penalty parameter

 public:
  BiasedPriorFactor() = default;

  /**
   * @param key      Variable key for the shared boundary variable
   * @param z        Current edge variable estimate
   * @param lambda   Dual variable for this boundary
   * @param beta     ADMM penalty parameter
   * @param dim      Dimension of the variable
   */
  BiasedPriorFactor(gtsam::Key key, const T& z, const gtsam::Vector& lambda,
                    double beta, size_t dim)
      : Base(gtsam::noiseModel::Isotropic::Sigma(dim, 1.0 / std::sqrt(beta)),
             key),
        z_(z),
        lambda_(lambda),
        beta_(beta) {}

  ~BiasedPriorFactor() override = default;

  gtsam::Vector evaluateError(
      const T& x,
      gtsam::OptionalMatrixType H = nullptr) const override {
    // For Euclidean types: error = (x - z) + lambda/beta
    if (H) {
      *H = gtsam::Matrix::Identity(lambda_.size(), lambda_.size());
    }
    // Use traits for manifold-aware subtraction
    gtsam::Vector diff = gtsam::traits<T>::Local(z_, x);
    return diff + lambda_ / beta_;
  }

  const T& edgeVariable() const { return z_; }
  const gtsam::Vector& dualVariable() const { return lambda_; }
  double penalty() const { return beta_; }

  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        std::make_shared<This>(*this));
  }
};

// Specialization for gtsam::Vector (most common case for states/controls)
using BiasedPriorFactorVector = BiasedPriorFactor<gtsam::Vector>;

}  // namespace pcfg
