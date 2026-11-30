// Rejet des mesures GPS aberrantes (voir innovation_gate.hpp pour les maths et les pièges).

#include <algorithm>
#include <fieldnav/estimation/innovation_gate.hpp>

namespace fieldnav::estimation {

bool InnovationGate::accept(double dx, double dy) noexcept {
    // TODO(Gil) : remplacer les 3 lignes du stub par, DANS CET ORDRE :
    //   1. r2 = dx² + dy²  (carré de la norme de l'innovation, en m²).
    //   2. Décider avec la variance ACTUELLE (piège 1) :
    //        const bool ok = r2 <= k² · var_      (k est dans p_.k)
    //      Comparer des carrés évite une racine carrée : |r| ≤ k·σ̂  ⟺  r² ≤ k²·σ̂².
    //   3. u = r2 / 2 (variance PAR axe, piège 3), plafonné à c_ · var_ (piège 2) :
    //        const double u = std::min(r2 / 2.0, c_ * var_);
    //   4. Mettre à jour la variance avec u, pour TOUTE mesure, acceptée ou non :
    //        var_ = (1 − β)·var_ + β·u / kappa_      (β est dans p_.beta)
    //   5. Incrémenter accepted_ si ok, sinon rejected_ ; return ok.
    // Membres déjà prêts : p_ (k, beta), var_, c_ = k²/2, kappa_ = 1 − exp(−c_).
    // Vérif mentale (σ̂ = 1, β = 0,1) : accept(100, 0) → false ; u plafonné à 4,5 ;
    //   var = 0,9 + 0,1 × 4,5 / 0,98889 = 1,3551 → σ̂ = 1,164.
    (void)dx;
    (void)dy;
    return true;
}

} // namespace fieldnav::estimation
