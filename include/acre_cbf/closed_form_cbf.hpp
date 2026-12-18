/**
 *  @file closed_form_cbf.hpp
 *  @brief Closed-form solution of the single-constraint CBF-QP.
 *  @author Nicholas Sutton
 *  @date 2026-12-17
 *
 *  Copyright 2026 Nicholas Sutton
 *
 *  Licensed under the Apache License, Version 2.0 (the "License");
 *  you may not use this file except in compliance with the License.
 *  You may obtain a copy of the License at
 *
 *  http://www.apache.org/licenses/LICENSE-2.0
 */

#pragma once

#include <algorithm>

#include <Eigen/Dense>

#include <acre_core/dynamics/dynamics_model.hpp>

#include "acre_cbf/barrier_function.hpp"

namespace acre_cbf {

/**
 * @brief Minimally modifies u_nom so that Lf_h + Lg_h u + alpha h >= 0.
 *
 * Solves 
 *    min ||u - u_nom||^2 s.t. Lf_h + Lg_h u + alpha h >= 0
 * 
 * which for one constraint has the closed form 
 *    u = u_nom + max(0, eta) Lg_h^T with
 *    eta = -(Lf_h + Lg_h u_nom + alpha h) / ||Lg_h||^2.
 *
 * @param x Current state.
 * @param model The robot's dynamics model (relative degree 1).
 * @param barrier The barrier function evaluated at x.
 * @param u_nom Nominal input.
 * @return The safe input.
 */
inline Eigen::VectorXd closed_form_cbf(const Eigen::VectorXd& x,
                                       const acre_core::DynamicsModel& model,
                                       const BarrierValue& barrier,
                                       const Eigen::VectorXd& u_nom)
{
  const double Lf_h = barrier.grad_x.dot(model.f(x));
  const Eigen::RowVectorXd Lg_h = barrier.grad_x.transpose() * model.g(x);

  Eigen::VectorXd u = u_nom;
  const double denom = Lg_h.squaredNorm();
  if (denom > 1e-9) {  // avoid dividing by a near-zero Lg_h
    const double eta = -(Lf_h + Lg_h.dot(u_nom) + barrier.alpha * barrier.h) / denom;
    u += std::max(0.0, eta) * Lg_h.transpose();
  }
  return u;
}

}  // namespace acre_cbf
