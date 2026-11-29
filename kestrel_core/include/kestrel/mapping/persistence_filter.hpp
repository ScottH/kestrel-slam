// SPDX-License-Identifier: Apache-2.0
//
// kestrel/mapping/persistence_filter.hpp — is a map point still there?
//
// TUTORIAL NOTE
// -------------
// Theory: docs/theory/09_lifelong_mapping.md §2–3.  Reference: [Rosen16].
//
// Each map point has an unknown time T at which it vanishes (a pallet is taken away), with prior
// survival function S(t) = P(T > t) = exp(−(t − t_birth)/τ): exponential, expected lifetime τ.
// Whenever the point should be visible we get a noisy observation y ∈ {detected, missed} with
//     P(missed | present) = P_M,   P(detected | gone) = P_F.
// The posterior that it still exists at time t ≥ t_N is
//     p(X_t = 1 | Y_N) = L_N · S(t) / p(Y_N),
// and p(Y_N) follows from three running numbers per point (§3.1), so each update is O(1):
//     E⁻_{N+1} = p(y_{N+1}|0) · [E⁻_N + Λ_N (F(t_{N+1}) − F(t_N))]
//     Λ_{N+1}  = Λ_N · p(y_{N+1}|1)
//     p(Y)     = E⁻ + Λ · S(t)
// Products of hundreds of probabilities underflow, so everything is kept as LOGARITHMS, and the
// only subtraction (F(b) − F(a) = S(a) − S(b)) is rewritten as S(a)·(1 − e^{−(b−a)/τ}) and
// computed with log1p/expm1, which stay accurate when b − a ≪ τ.
//
// Why not a library: none is packaged for ROS/Ubuntu; the reference implementation is about as
// long as this file; and every line here maps to an equation in the theory chapter. The
// closed-form posterior is implemented separately in the test and the two are compared.

#pragma once

#include <cmath>
#include <limits>

namespace kestrel {

class PersistenceFilter {
 public:
  /// The point was created (first seen) at t_birth; τ = expected lifetime [s].
  PersistenceFilter(double t_birth, double lifetime_s)
      : t_birth_(t_birth), t_last_(t_birth), tau_(lifetime_s) {}

  /// Restores a saved state (map files).
  static PersistenceFilter fromState(double t_birth, double t_last, double log_lambda,
                                     double log_partial_evidence, double lifetime_s);

  /// One observation at time t ≥ lastTime(). p_miss = P(missed | present), p_false =
  /// P(detected | gone); they may differ per observation (e.g. higher P_M without depth).
  void update(bool detected, double t, double p_miss, double p_false);

  /// p(X_t = 1 | observations), for t ≥ lastTime() (the point still exists at time t).
  double posterior(double t) const;

  double birthTime() const { return t_birth_; }
  double lastTime() const { return t_last_; }
  double logLambda() const { return log_lambda_; }
  double logPartialEvidence() const { return log_partial_evidence_; }
  int observations() const { return n_; }

 private:
  /// log S(t) = −(t − t_birth)/τ.
  double logSurvival(double t) const { return -(t - t_birth_) / tau_; }
  /// log(F(b) − F(a)) = log S(a) + log(1 − e^{−(b−a)/τ}), for b ≥ a.
  double logFDifference(double a, double b) const;

  double t_birth_, t_last_, tau_;
  double log_lambda_ = 0.0;  ///< log Λ_N = Σ log p(y_k | present)
  double log_partial_evidence_ = -std::numeric_limits<double>::infinity();  ///< log E⁻_N
  int n_ = 0;
};

/// log(e^a + e^b) without overflow or underflow.
double logSumExp(double a, double b);

}  // namespace kestrel
