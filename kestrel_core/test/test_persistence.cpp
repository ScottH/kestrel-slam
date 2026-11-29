// SPDX-License-Identifier: Apache-2.0
//
// Tests for the persistence filter (theory ch. 09): the O(1) log-space recursion must equal the
// closed-form posterior, reproduce the worked examples of §3.3, survive thousands of
// observations without underflow, and restore exactly from its saved state.

#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <vector>

#include "kestrel/mapping/persistence_filter.hpp"

namespace kestrel {
namespace {

struct Obs {
  double t;
  bool detected;
};

/// Direct evaluation of §3: p(X_t=1 | Y) = L_N S(t) / Σ_i L_i [F(t_{i+1}) − F(t_i)], t_0 = birth.
double closedForm(const std::vector<Obs>& y, double t_birth, double tau, double pm, double pf,
                  double t) {
  const auto S = [&](double x) { return std::exp(-(x - t_birth) / tau); };
  const auto F = [&](double x) { return 1.0 - S(x); };
  const auto p = [&](bool det, bool present) {
    return present ? (det ? 1 - pm : pm) : (det ? pf : 1 - pf);
  };
  const int n = static_cast<int>(y.size());
  double evidence = 0.0, L_N = 1.0;
  for (int i = 0; i <= n; ++i) {
    double L = 1.0;  // vanished in [t_i, t_{i+1}): observations 1..i present, i+1..N absent
    for (int k = 0; k < n; ++k) L *= p(y[k].detected, k < i);
    const double lo = i == 0 ? t_birth : y[i - 1].t;
    const double hi_F = i == n ? 1.0 : F(y[i].t);
    evidence += L * (hi_F - F(lo));
    if (i == n) L_N = L;
  }
  return L_N * S(t) / evidence;
}

TEST(PersistenceFilter, RecursionEqualsClosedForm) {
  std::mt19937 rng(5);
  std::uniform_real_distribution<double> u01(0, 1);
  double worst = 0;
  for (int trial = 0; trial < 500; ++trial) {
    const double tau = std::exp(std::log(60.0) + u01(rng) * std::log(1e5));  // 1 min … ~70 days
    const double pm = 0.05 + 0.4 * u01(rng), pf = 0.01 + 0.2 * u01(rng);
    const int n = 1 + static_cast<int>(u01(rng) * 25);
    std::vector<Obs> y;
    double t = 0;
    PersistenceFilter f(0.0, tau);
    for (int k = 0; k < n; ++k) {
      t += u01(rng) * tau * 0.3;
      y.push_back({t, u01(rng) < 0.6});
      f.update(y.back().detected, t, pm, pf);
    }
    const double query = t + u01(rng) * tau * 0.2;
    const double expected = closedForm(y, 0.0, tau, pm, pf, query);
    worst = std::max(worst, std::abs(f.posterior(query) - expected));
  }
  std::printf("[persistence] worst |recursion − closed form| over 500 sequences: %.2e\n", worst);
  EXPECT_LT(worst, 1e-9);
}

TEST(PersistenceFilter, ReproducesTheWorkedExamples) {
  // Theory ch. 09 §3.3: P_M = 0.2, P_F = 0.05, τ = 7 days; detected at t ≈ 0, then n misses at t.
  const double tau = 7 * 86400.0;
  auto after = [&](double t, int misses) {
    PersistenceFilter f(0.0, tau);
    f.update(true, 0.0, 0.2, 0.05);
    for (int i = 0; i < misses; ++i) f.update(false, t, 0.2, 0.05);
    return f.posterior(t);
  };
  EXPECT_NEAR(after(86400, 1), 0.58, 0.01);
  EXPECT_NEAR(after(86400, 2), 0.22, 0.01);
  EXPECT_NEAR(after(86400, 3), 0.06, 0.01);
  EXPECT_NEAR(after(600, 3), 0.90, 0.01);
  EXPECT_NEAR(after(600, 5), 0.29, 0.01);
  EXPECT_NEAR(after(600, 6), 0.08, 0.01);
}

TEST(PersistenceFilter, ThousandsOfObservationsStayFinite) {
  PersistenceFilter seen(0.0, 86400.0), gone(0.0, 86400.0);
  for (int i = 1; i <= 5000; ++i) {
    seen.update(true, i * 1.0, 0.2, 0.05);
    gone.update(false, i * 1.0, 0.2, 0.05);
  }
  const double ps = seen.posterior(5000.0), pg = gone.posterior(5000.0);
  std::printf("[persistence] after 5000 detections %.6f, after 5000 misses %.3e\n", ps, pg);
  EXPECT_TRUE(std::isfinite(ps) && std::isfinite(pg));
  EXPECT_GT(ps, 0.99);
  EXPECT_LT(pg, 1e-6);
  EXPECT_GE(pg, 0.0);
}

TEST(PersistenceFilter, PriorAloneDecaysWithLifetime) {
  // No observations after birth: the posterior is the prior survival S(t) = e^{−t/τ}.
  const PersistenceFilter f(100.0, 1000.0);
  EXPECT_NEAR(f.posterior(100.0), 1.0, 1e-12);
  EXPECT_NEAR(f.posterior(1100.0), std::exp(-1.0), 1e-12);
}

TEST(PersistenceFilter, RestoresExactlyFromItsState) {
  PersistenceFilter f(10.0, 5000.0);
  f.update(true, 20.0, 0.2, 0.05);
  f.update(false, 900.0, 0.2, 0.05);
  const PersistenceFilter g = PersistenceFilter::fromState(
      f.birthTime(), f.lastTime(), f.logLambda(), f.logPartialEvidence(), 5000.0);
  EXPECT_EQ(f.posterior(1000.0), g.posterior(1000.0));
}

}  // namespace
}  // namespace kestrel
