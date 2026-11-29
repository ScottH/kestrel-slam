// SPDX-License-Identifier: Apache-2.0
//
// The persistence filter in log space. See kestrel/mapping/persistence_filter.hpp.

#include "kestrel/mapping/persistence_filter.hpp"

#include <algorithm>
#include <stdexcept>

namespace kestrel {

double logSumExp(double a, double b) {
  if (a == -std::numeric_limits<double>::infinity()) return b;
  if (b == -std::numeric_limits<double>::infinity()) return a;
  const double m = std::max(a, b);
  return m + std::log1p(std::exp(-std::abs(a - b)));
}

PersistenceFilter PersistenceFilter::fromState(double t_birth, double t_last, double log_lambda,
                                               double log_partial_evidence, double lifetime_s) {
  PersistenceFilter f(t_birth, lifetime_s);
  f.t_last_ = t_last;
  f.log_lambda_ = log_lambda;
  f.log_partial_evidence_ = log_partial_evidence;
  f.n_ = t_last > t_birth ? 1 : 0;  // (only used for statistics)
  return f;
}

double PersistenceFilter::logFDifference(double a, double b) const {
  if (b <= a) return -std::numeric_limits<double>::infinity();
  return logSurvival(a) + std::log(-std::expm1(-(b - a) / tau_));
}

void PersistenceFilter::update(bool detected, double t, double p_miss, double p_false) {
  if (t < t_last_) throw std::invalid_argument("PersistenceFilter: observations must be in order");
  // Likelihoods of this observation if the point is present (1) or gone (0).
  const double log_p1 = std::log(detected ? 1.0 - p_miss : p_miss);
  const double log_p0 = std::log(detected ? p_false : 1.0 - p_false);
  // E⁻ ← p(y|0) · [E⁻ + Λ · (F(t) − F(t_last))]: every "vanished before t" hypothesis, including
  // the previously open one now truncated to [t_last, t), explains y as an absent point.
  log_partial_evidence_ =
      log_p0 + logSumExp(log_partial_evidence_, log_lambda_ + logFDifference(t_last_, t));
  log_lambda_ += log_p1;  // Λ ← Λ · p(y|1): "still there" explains y as a present point
  t_last_ = t;
  ++n_;
}

double PersistenceFilter::posterior(double t) const {
  t = std::max(t, t_last_);
  const double log_present = log_lambda_ + logSurvival(t);  // L_N · S(t)
  // p(Y) = E⁻ + Λ·S(t_N); the posterior at t ≥ t_N is L_N·S(t) / p(Y).
  const double log_evidence = logSumExp(log_partial_evidence_, log_lambda_ + logSurvival(t_last_));
  return std::exp(log_present - log_evidence);
}

}  // namespace kestrel
