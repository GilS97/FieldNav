// Tests du rejet des mesures GPS aberrantes (InnovationGate).
#include <gtest/gtest.h>

#include <cmath>
#include <fieldnav/estimation/innovation_gate.hpp>
#include <random>

namespace est = fieldnav::estimation;

namespace {

// κ = 1 − exp(−k²/2) pour k = 3 (voir l'en-tête).
const double kKappa = 1.0 - std::exp(-4.5);

est::GateParams params(double sigma_init, double beta) {
    est::GateParams p;
    p.sigma_init = sigma_init;
    p.beta = beta;
    return p;
}

} // namespace

TEST(InnovationGate, StartsFromNominalSigma) {
    const est::InnovationGate g;
    EXPECT_DOUBLE_EQ(g.sigma(), 1.0);
    EXPECT_DOUBLE_EQ(g.params().k, 3.0);
    EXPECT_EQ(g.acceptedCount(), 0);
    EXPECT_EQ(g.rejectedCount(), 0);
}

TEST(InnovationGate, SmallInnovationIsAccepted) {
    est::InnovationGate g;
    EXPECT_TRUE(g.accept(0.5, -0.5));
    EXPECT_EQ(g.acceptedCount(), 1);
    EXPECT_EQ(g.rejectedCount(), 0);
}

TEST(InnovationGate, HugeInnovationIsRejected) {
    est::InnovationGate g;
    EXPECT_FALSE(g.accept(20.0, 0.0)); // échoue tant que le stub accepte tout
    EXPECT_EQ(g.acceptedCount(), 0);
    EXPECT_EQ(g.rejectedCount(), 1);
}

TEST(InnovationGate, ThresholdIsKSigmaOnTheNorm) {
    // σ̂ = 1, k = 3 : seuil à 3 m sur |r| = √(dx² + dy²), pas sur chaque axe séparément.
    est::InnovationGate a, b, c;
    EXPECT_TRUE(a.accept(2.9, 0.0));
    EXPECT_FALSE(b.accept(3.1, 0.0));
    EXPECT_FALSE(c.accept(2.2, 2.2)); // 2,2 < 3 sur chaque axe, mais |r| = 3,11 > 3
}

TEST(InnovationGate, AcceptedMeasurementUpdatesVariance) {
    // Piège 3 : u = r²/2 = (1 + 1)/2 = 1 (variance PAR axe).
    // var = (1 − 0,1)·1 + 0,1·1/κ.
    est::InnovationGate g(params(1.0, 0.1));
    EXPECT_TRUE(g.accept(1.0, 1.0));
    EXPECT_NEAR(g.sigma(), std::sqrt(0.9 + 0.1 / kKappa), 1e-12);
}

TEST(InnovationGate, RejectedMeasurementCountsButIsCapped) {
    // Pièges 1 et 2 : la mesure est rejetée avec la variance D'AVANT (σ̂ = 1), puis elle
    // met quand même à jour la variance, mais plafonnée à c·var = 4,5 (et non u = 5000).
    est::InnovationGate g(params(1.0, 0.1));
    EXPECT_FALSE(g.accept(100.0, 0.0));
    EXPECT_NEAR(g.sigma(), std::sqrt(0.9 + 0.1 * 4.5 / kKappa), 1e-12);
}

TEST(InnovationGate, LearnsTheNoiseLevel) {
    // Bruit gaussien σ = 2 m par axe, σ̂ de départ faux (1 m) : σ̂ doit retrouver 2 m, et le
    // taux de rejet à tort doit être proche de exp(−4,5) = 1,1 %.
    std::mt19937 rng(7);
    std::normal_distribution<double> noise(0.0, 2.0);
    est::InnovationGate g;
    for (int i = 0; i < 1000; ++i) { // mise en route
        (void)g.accept(noise(rng), noise(rng));
    }
    const long rejected_before = g.rejectedCount();
    double sum_sigma = 0.0;
    for (int i = 0; i < 20000; ++i) {
        (void)g.accept(noise(rng), noise(rng));
        sum_sigma += g.sigma();
    }
    EXPECT_NEAR(sum_sigma / 20000.0, 2.0, 0.1);
    const double rate = static_cast<double>(g.rejectedCount() - rejected_before) / 20000.0;
    EXPECT_GT(rate, 0.005);
    EXPECT_LT(rate, 0.025);
}

TEST(InnovationGate, RejectsInjectedOutliers) {
    // GPS σ = 1 m, plus 5 % de sauts de 15 m (multitrajets) : presque tous les sauts sont
    // rejetés, et ils ne font pas exploser σ̂ (grâce au plafond).
    std::mt19937 rng(11);
    std::normal_distribution<double> noise(0.0, 1.0);
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    est::InnovationGate g;
    int outliers = 0, outliers_rejected = 0;
    for (int i = 0; i < 20000; ++i) {
        double dx = noise(rng), dy = noise(rng);
        const bool outlier = unit(rng) < 0.05;
        if (outlier) {
            dx += 15.0;
        }
        const bool ok = g.accept(dx, dy);
        if (outlier) {
            ++outliers;
            outliers_rejected += ok ? 0 : 1;
        }
    }
    EXPECT_GT(outliers_rejected, 0.95 * outliers);
    EXPECT_GT(g.sigma(), 0.9);
    EXPECT_LT(g.sigma(), 1.4);
}

TEST(InnovationGate, RecoversAfterPersistentJump) {
    // L'estimée s'est vraiment écartée de 6 m (après un long trou GNSS, par exemple) : toutes
    // les innovations valent ≈ 6 m. Le portillon doit se rouvrir, sinon la fusion ne corrige
    // plus jamais et suit l'odométrie seule (piège 2).
    std::mt19937 rng(3);
    std::normal_distribution<double> noise(0.0, 1.0);
    est::InnovationGate g;
    EXPECT_FALSE(g.accept(6.0, 0.0));
    for (int i = 0; i < 100; ++i) {
        (void)g.accept(6.0 + noise(rng), noise(rng));
    }
    const long before = g.acceptedCount();
    for (int i = 0; i < 100; ++i) {
        (void)g.accept(6.0 + noise(rng), noise(rng));
    }
    EXPECT_GE(g.acceptedCount() - before, 90);
}
