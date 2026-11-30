#include <gtest/gtest.h>

#include <cmath>
#include <fieldnav/sensors/gps_sim.hpp>
#include <vector>

using fieldnav::sensors::GpsFix;
using fieldnav::sensors::GpsParams;
using fieldnav::sensors::GpsSim;

namespace {

constexpr double kDt = 0.002; // pas de la simulation MuJoCo

// Appelle update() pendant `seconds` (pas de 2 ms), robot immobile en (x, y).
std::vector<GpsFix> run(GpsSim& gps, double seconds, double x = 0.0, double y = 0.0) {
    std::vector<GpsFix> fixes;
    const auto steps = static_cast<int>(std::lround(seconds / kDt));
    for (int i = 1; i <= steps; ++i) {
        if (const auto f = gps.update(i * kDt, x, y)) {
            fixes.push_back(*f);
        }
    }
    return fixes;
}

GpsParams perfect() {
    GpsParams p;
    p.sigma_noise = 0.0;
    p.sigma_rw = 0.0;
    p.p_loss = 0.0;
    return p;
}

} // namespace

// ─── Planning des mesures (déjà écrit, passe tout de suite) ───

TEST(GpsSim, FiveFixesPerSecond) {
    GpsSim gps(1, perfect());
    EXPECT_EQ(run(gps, 10.0).size(), 50U);
}

TEST(GpsSim, OutageRemovesFixesInsideWindowOnly) {
    GpsParams p = perfect();
    p.outage_start = 10.0;
    p.outage_end = 20.0;
    GpsSim gps(1, p);
    const auto fixes = run(gps, 30.0);
    bool before = false, after = false;
    for (const auto& f : fixes) {
        EXPECT_FALSE(f.t >= 10.0 && f.t <= 20.0) << "mesure pendant le trou à t = " << f.t;
        before = before || f.t < 10.0;
        after = after || f.t > 20.0;
    }
    EXPECT_TRUE(before);
    EXPECT_TRUE(after);
}

// ─── Modèle de mesure (à écrire par Gil) ───

TEST(GpsSim, PerfectGpsGivesTruth) {
    GpsSim gps(3, perfect());
    for (const auto& f : run(gps, 5.0, 4.0, -1.5)) {
        EXPECT_DOUBLE_EQ(f.x, 4.0);
        EXPECT_DOUBLE_EQ(f.y, -1.5);
    }
}

TEST(GpsSim, WhiteNoiseHasSigmaNoise) {
    // 10 000 mesures autour de (0, 0), sans biais ni perte : écart-type ≈ 1 m (à 10 % près).
    GpsParams p = perfect();
    p.sigma_noise = 1.0;
    GpsSim gps(7, p);
    const auto fixes = run(gps, 2000.0);
    ASSERT_EQ(fixes.size(), 10000U);
    double sum = 0.0, sum_sq = 0.0;
    for (const auto& f : fixes) {
        sum += f.x;
        sum_sq += f.x * f.x;
    }
    const double n = static_cast<double>(fixes.size());
    const double mean = sum / n;
    EXPECT_NEAR(mean, 0.0, 0.05); // écart-type de la moyenne : 1/√10000 = 0,01 m
    EXPECT_NEAR(std::sqrt(sum_sq / n - mean * mean), 1.0, 0.1);
}

TEST(GpsSim, LossRateMatchesProbability) {
    GpsParams p = perfect();
    p.p_loss = 0.2;
    GpsSim gps(11, p);
    const auto received = static_cast<double>(run(gps, 2000.0).size());
    EXPECT_NEAR(1.0 - received / 10000.0, 0.2, 0.02);
}

TEST(GpsSim, BiasRandomWalkGrowsLikeSqrtTime) {
    // 200 GPS indépendants, 100 s chacun : l'écart-type du biais final ≈ 0,02·√100 = 0,2 m.
    GpsParams p = perfect();
    p.sigma_rw = 0.02;
    double sum_sq = 0.0;
    const int runs = 200;
    for (int s = 0; s < runs; ++s) {
        GpsSim gps(static_cast<std::uint32_t>(1000 + s), p);
        (void)run(gps, 100.0);
        sum_sq += gps.biasX() * gps.biasX();
    }
    EXPECT_NEAR(std::sqrt(sum_sq / runs), 0.2, 0.03);
}

TEST(GpsSim, BiasIsSlowComparedToNoise) {
    // Entre deux mesures (0,2 s), le biais ne bouge que de 0,02·√0,2 ≈ 9 mm : c'est une erreur
    // lente, que le filtrage ne peut pas moyenner.
    GpsParams p = perfect();
    p.sigma_rw = 0.02;
    GpsSim gps(5, p);
    double previous = 0.0, max_jump = 0.0;
    for (int i = 1; i <= 5000; ++i) {
        (void)gps.update(i * kDt, 0.0, 0.0);
        max_jump = std::fmax(max_jump, std::fabs(gps.biasX() - previous));
        previous = gps.biasX();
    }
    EXPECT_GT(max_jump, 0.0);  // échoue tant que stepBias() ne fait rien
    EXPECT_LT(max_jump, 0.05); // 5 σ d'un pas : aucun saut brutal
}

// ─── Reproductibilité ───

TEST(GpsSim, SameSeedSameFixes) {
    GpsSim a(42), b(42);
    const auto fa = run(a, 20.0, 3.0, 1.0);
    const auto fb = run(b, 20.0, 3.0, 1.0);
    ASSERT_EQ(fa.size(), fb.size());
    for (std::size_t i = 0; i < fa.size(); ++i) {
        EXPECT_DOUBLE_EQ(fa[i].x, fb[i].x);
        EXPECT_DOUBLE_EQ(fa[i].y, fb[i].y);
    }
}

TEST(GpsSim, DifferentSeedsDiffer) {
    GpsSim a(1), b(2);
    const auto fa = run(a, 5.0), fb = run(b, 5.0);
    ASSERT_FALSE(fa.empty());
    ASSERT_FALSE(fb.empty());
    EXPECT_NE(fa.front().x, fb.front().x);
}

TEST(GpsSim, OutageDoesNotShiftTheRandomSequence) {
    // Même seed, l'un avec un trou GNSS entre 2 et 4 s : après le trou, mêmes mesures.
    GpsParams with_outage;
    with_outage.outage_start = 2.0;
    with_outage.outage_end = 4.0;
    GpsSim a(9), b(9, with_outage);
    const auto fa = run(a, 10.0), fb = run(b, 10.0);
    std::vector<GpsFix> fa_after, fb_after;
    for (const auto& f : fa) {
        if (f.t > 4.0)
            fa_after.push_back(f);
    }
    for (const auto& f : fb) {
        if (f.t > 4.0)
            fb_after.push_back(f);
    }
    ASSERT_EQ(fa_after.size(), fb_after.size());
    ASSERT_FALSE(fa_after.empty());
    for (std::size_t i = 0; i < fa_after.size(); ++i) {
        EXPECT_DOUBLE_EQ(fa_after[i].x, fb_after[i].x);
    }
}

// ─── Sauts / multitrajets (multipath() à écrire par Gil) ───

namespace {

// GPS parfait (ni bruit, ni biais, ni perte) avec des sauts : chaque mesure vaut exactement la
// vérité (0, 0) plus le saut, ce qui permet de lire les sauts directement.
GpsParams jumpsOnly(double p_multipath) {
    GpsParams p = perfect();
    p.p_multipath = p_multipath;
    return p;
}

double norm(const GpsFix& f) {
    return std::hypot(f.x, f.y);
}

} // namespace

TEST(GpsSim, NoMultipathByDefault) {
    // Passe tout de suite : le défaut doit rester le GPS de la v0.1.0.
    EXPECT_DOUBLE_EQ(GpsParams{}.p_multipath, 0.0);
    GpsSim gps(3, jumpsOnly(0.0));
    for (const auto& f : run(gps, 20.0)) {
        EXPECT_DOUBLE_EQ(norm(f), 0.0);
    }
}

TEST(GpsSim, MultipathRateMatchesProbability) {
    GpsSim gps(21, jumpsOnly(0.1));
    const auto fixes = run(gps, 2000.0); // 10 000 mesures
    int jumps = 0;
    for (const auto& f : fixes) {
        jumps += norm(f) > 0.0 ? 1 : 0;
    }
    // Loi binomiale : écart-type √(10000·0,1·0,9) = 30 sauts, soit 0,3 % ; on tolère 1,5 %.
    EXPECT_NEAR(jumps / 10000.0, 0.1, 0.015);
}

TEST(GpsSim, MultipathLengthIsUniformInRange) {
    GpsSim gps(22, jumpsOnly(0.5));
    double sum = 0.0;
    int n = 0;
    for (const auto& f : run(gps, 2000.0)) {
        if (norm(f) > 0.0) {
            EXPECT_GE(norm(f), 3.0 - 1e-9);
            EXPECT_LE(norm(f), 10.0 + 1e-9);
            sum += norm(f);
            ++n;
        }
    }
    ASSERT_GT(n, 1000);
    EXPECT_NEAR(sum / n, 6.5, 0.3); // moyenne d'une loi uniforme sur [3, 10]
}

TEST(GpsSim, MultipathDirectionIsUniform) {
    // Pas de direction privilégiée : la moyenne des sauts est nulle, et ils partent dans les
    // quatre quadrants (piège : un angle tiré dans [0, π] au lieu de [0, 2π] ne donne jamais
    // y < 0).
    GpsSim gps(23, jumpsOnly(0.5));
    double sx = 0.0, sy = 0.0;
    int n = 0, quadrants[4] = {0, 0, 0, 0};
    for (const auto& f : run(gps, 2000.0)) {
        if (norm(f) > 0.0) {
            sx += f.x;
            sy += f.y;
            ++n;
            ++quadrants[(f.x < 0.0 ? 1 : 0) + (f.y < 0.0 ? 2 : 0)];
        }
    }
    ASSERT_GT(n, 1000);
    EXPECT_NEAR(sx / n, 0.0, 0.3);
    EXPECT_NEAR(sy / n, 0.0, 0.3);
    for (const int q : quadrants) {
        EXPECT_GT(q, n / 8); // ≈ n/4 attendu dans chaque quadrant
    }
}

TEST(GpsSim, DefaultFixesUnchangedSinceV010) {
    // Décision 1 : sans sauts, la seed 42 donne EXACTEMENT les mesures de la v0.1.0 (valeurs
    // relevées sur le commit f5df064). Si les sauts tiraient dans rng_, toute la suite serait
    // décalée et tous les résultats publiés (README, ADR 0005) changeraient.
    // Valeurs propres à libstdc++ (gcc et clang de la CI, MinGW) : std::normal_distribution
    // n'a pas le même algorithme d'une bibliothèque standard à l'autre.
    GpsSim gps(42);
    const auto fixes = run(gps, 0.6);
    ASSERT_EQ(fixes.size(), 3U);
    EXPECT_DOUBLE_EQ(fixes[0].x, 0.46893940873386447);
    EXPECT_DOUBLE_EQ(fixes[0].y, 1.3730602957427986);
    EXPECT_DOUBLE_EQ(fixes[1].x, -0.89099809639312089);
    EXPECT_DOUBLE_EQ(fixes[1].y, -0.41588598750170669);
    EXPECT_DOUBLE_EQ(fixes[2].x, 0.01716810414577883);
    EXPECT_DOUBLE_EQ(fixes[2].y, -0.43291722339118938);
}

TEST(GpsSim, MultipathKeepsTheMainRandomSequence) {
    // Décision 1 : même seed, avec et sans sauts. Chaque mesure est soit IDENTIQUE à celle sans
    // sauts (bruit, biais et pertes inchangés), soit décalée d'un saut de 3 à 10 m.
    GpsParams with_jumps;
    with_jumps.p_multipath = 0.2;
    GpsSim a(31), b(31, with_jumps);
    const auto fa = run(a, 200.0), fb = run(b, 200.0);
    ASSERT_EQ(fa.size(), fb.size()); // mêmes pertes
    int identical = 0, jumped = 0;
    for (std::size_t i = 0; i < fa.size(); ++i) {
        const double d = std::hypot(fb[i].x - fa[i].x, fb[i].y - fa[i].y);
        if (d == 0.0) {
            ++identical;
        } else {
            ++jumped;
            EXPECT_GE(d, 3.0 - 1e-9);
            EXPECT_LE(d, 10.0 + 1e-9);
        }
    }
    EXPECT_GT(identical, 0);
    EXPECT_GT(jumped, 0); // échoue tant que le stub ne fait jamais de saut
}

TEST(GpsSim, JumpsAreNestedAcrossRates) {
    // Décision 2, pour les expériences de décembre (erreur en fonction du taux de sauts) : même
    // seed, chaque saut tiré à 10 % se retrouve à l'identique à 20 %. Les deux runs ne diffèrent
    // que par les sauts EN PLUS. Échoue si l'angle et la longueur ne sont tirés qu'en cas de saut.
    GpsSim a(51, jumpsOnly(0.1)), b(51, jumpsOnly(0.2));
    const auto fa = run(a, 200.0), fb = run(b, 200.0);
    ASSERT_EQ(fa.size(), fb.size());
    int jumps_a = 0, jumps_b = 0;
    for (std::size_t i = 0; i < fa.size(); ++i) {
        if (norm(fa[i]) > 0.0) {
            ++jumps_a;
            EXPECT_DOUBLE_EQ(fa[i].x, fb[i].x);
            EXPECT_DOUBLE_EQ(fa[i].y, fb[i].y);
        }
        jumps_b += norm(fb[i]) > 0.0 ? 1 : 0;
    }
    EXPECT_GT(jumps_a, 0);
    EXPECT_GT(jumps_b, jumps_a);
}

TEST(GpsSim, LostFixesDoNotShiftTheJumps) {
    // Décision 2 : avec 50 % de pertes, les mesures reçues ont le MÊME saut qu'au même instant
    // sans perte (les tirages des sauts sont faits même pour une mesure perdue).
    GpsParams lossy = jumpsOnly(0.3);
    lossy.p_loss = 0.5;
    GpsSim a(41, jumpsOnly(0.3)), b(41, lossy);
    const auto fa = run(a, 200.0), fb = run(b, 200.0);
    ASSERT_LT(fb.size(), fa.size());
    std::size_t i = 0;
    int jumps_compared = 0;
    for (const auto& f : fb) {
        while (i < fa.size() && fa[i].t < f.t - 1e-9) {
            ++i;
        }
        ASSERT_LT(i, fa.size());
        EXPECT_DOUBLE_EQ(f.x, fa[i].x);
        EXPECT_DOUBLE_EQ(f.y, fa[i].y);
        jumps_compared += norm(f) > 0.0 ? 1 : 0;
    }
    EXPECT_GT(jumps_compared, 0);
}
