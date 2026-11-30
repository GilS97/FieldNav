// Fusion complémentaire odométrie + GPS : l'odométrie prédit la pose à chaque pas (lisse mais
// dérive), chaque mesure GPS la tire d'une fraction α vers la position mesurée (bruitée mais
// sans dérive). Rien à écrire dans ce fichier : le code va dans src/estimation/complementary.cpp.
#pragma once

#include <fieldnav/odometry/odometry.hpp>
#include <fieldnav/sensors/gps_sim.hpp>

namespace fieldnav::estimation {

// α par défaut. Historique :
// - 9 nov. 2026 : 0,05, choisi sur la chaîne capteurs seule (GPS σ = 1 m, 5 Hz, 120 s, 5 seeds) ;
//   α = 0,1 à 0,3 (première idée de CLAUDE.md) recopie trop de bruit GPS : 0,35 à 0,65 m.
// - 30 nov. 2026 : 0,01, réglé en boucle fermée par scripts/tune.py (rang de 50 m, trou GNSS
//   de 10 s ; réglage sur les seeds 100–129, mesure sur 200–229 jamais vues) : médiane de
//   l'erreur latérale RMS 22,1 → 16,7 cm. Le bruit GPS recopié vaut σ·√(α/(2−α)) ≈ 7 cm au
//   lieu de 16 cm ; la constante de temps 1/(α·f) = 20 s reste courte devant la dérive de
//   l'odométrie. En dessous, l'odométrie dérive et l'erreur remonte (seeds 100–129 : 12,8 cm
//   pour 0,01, 14,3 cm pour 0,0075, 15,2 cm pour 0,005).
inline constexpr double kDefaultAlpha = 0.01;

class ComplementaryFuser {
public:
    explicit ComplementaryFuser(double alpha = kDefaultAlpha, const odometry::Pose2D& initial = {})
        : alpha_(alpha), odom_(initial) {}

    // Prédiction : un pas d'odométrie (v en m/s, w en rad/s, dt en s). Appelée à chaque pas.
    void predict(double v, double w, double dt) noexcept;

    // Correction : rapproche x et y de la mesure GPS d'une fraction alpha. Ne touche JAMAIS au
    // cap theta : le GPS ne mesure pas le cap. Appelée seulement quand une mesure arrive.
    void correct(const sensors::GpsFix& fix) noexcept;

    [[nodiscard]] const odometry::Pose2D& estimate() const noexcept { return odom_.pose(); }
    [[nodiscard]] double alpha() const noexcept { return alpha_; }

private:
    double alpha_;
    odometry::DiffDriveOdometry odom_; // porte la pose estimée
};

} // namespace fieldnav::estimation
