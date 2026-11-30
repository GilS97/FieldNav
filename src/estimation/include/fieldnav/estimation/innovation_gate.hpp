// Rejet des mesures GPS aberrantes, à partir de l'INNOVATION : l'écart entre la mesure GPS et la
// position prédite par l'odométrie (r = GPS − estimée, en x et en y). Deux rôles :
//   1. ESTIMER le bruit : σ̂, l'écart-type de l'innovation par axe, appris en ligne mesure après
//      mesure (moyenne glissante exponentielle de r²/2).
//   2. REJETER une mesure dont l'innovation est trop grande devant ce bruit : |r| > k·σ̂.
//
// Ce que ça corrige, et ce que ça ne corrige pas (voir ADR 0005, « Réglage ») :
//   - corrige : les sauts isolés de quelques mètres (multitrajets près des haies, des arbres,
//     des bâtiments), qu'une fusion à α fixe recopie en partie dans l'estimée ;
//   - ne corrige pas : le biais lent du GPS. Il apparaît dans l'innovation exactement comme la
//     dérive lente de l'odométrie, et rien ne permet de séparer l'un de l'autre sans une
//     troisième source absolue (station de base, détection du rang).
//
// ─── À CODER (Gil) ─────────────────────────────────────────────────────────────────────────────
// Une seule fonction : InnovationGate::accept(), dans src/estimation/innovation_gate.cpp, à la
// place du stub marqué TODO(Gil). Tout le reste (constructeur, κ, accesseurs) est écrit.
// Test qui valide : src/estimation/tests/test_innovation_gate.cpp (9 tests, 8 échouent tant que
// le stub est là). Commande :
//   cmake --build --preset debug && ctest --preset debug -R estimation --output-on-failure
//
// Les maths, à lire avant de coder.
//   Si le GPS n'a que du bruit gaussien d'écart-type σ par axe, alors r²/σ² = (dx² + dy²)/σ²
//   suit une loi du χ² à 2 degrés de liberté, et u = r²/2 suit σ²·Exp(1) (loi exponentielle).
//   Conséquences :
//     - P(|r| > k·σ) = exp(−k²/2) : avec k = 3, on rejette à tort 1,1 % des bonnes mesures.
//     - E[u] = σ² : la moyenne de u estime la variance σ̂² par axe.
//   Mise à jour de la variance (β petit, 0,02 = mémoire d'environ 50 mesures = 10 s à 5 Hz) :
//       var ← (1 − β)·var + β·min(u, c·var)/κ,   avec c = k²/2 et κ = 1 − exp(−c).
//   min(u, c·var) : l'aberrant compte quand même, mais PLAFONNÉ à c·var (rejeté ⟺ u > c·var).
//   /κ : corrige le plafond, car E[min(u, c·σ²)] = κ·σ² ; sans lui, σ̂ serait 1 % trop petit.
//
// Les 3 pièges, chacun couvert par un test :
//   1. Décider AVANT de mettre à jour la variance. Sinon un aberrant gonfle d'abord σ̂, puis
//      passe sous son propre seuil.
//   2. Mettre à jour avec TOUTES les mesures (plafonnées), pas seulement les acceptées. Ne garder
//      que les acceptées tronque la loi à k·σ̂ : σ̂ baisse un peu, le seuil aussi, on tronque
//      plus, σ̂ baisse encore... et le portillon finit fermé à tout. Avec le plafond, une
//      série de rejets fait au contraire grandir σ̂ : le portillon se rouvre si l'estimée a
//      vraiment dérivé (test RecoversAfterPersistentJump).
//   3. u = r²/2 et pas r² : r² additionne DEUX axes, σ̂ est l'écart-type PAR axe.
// ───────────────────────────────────────────────────────────────────────────────────────────────
#pragma once

#include <cmath>

namespace fieldnav::estimation {

struct GateParams {
    double k{3.0};          // seuil en écarts-types : rejet si |r| > k·σ̂
    double sigma_init{1.0}; // m, σ̂ de départ (bruit GPS nominal, GpsParams::sigma_noise)
    double beta{0.02};      // gain de la moyenne glissante de la variance (0 < β ≤ 1)
};

class InnovationGate {
public:
    explicit InnovationGate(const GateParams& params = {})
        : p_(params), var_(params.sigma_init * params.sigma_init), c_(params.k * params.k / 2.0),
          kappa_(1.0 - std::exp(-c_)) {}

    // Innovation (dx, dy) = mesure GPS − position estimée, en m. Renvoie true si la mesure est
    // acceptée (à utiliser pour corriger l'estimée), false si elle est rejetée. Met à jour σ̂
    // dans les deux cas.
    [[nodiscard]] bool accept(double dx, double dy) noexcept;

    [[nodiscard]] double sigma() const noexcept { return std::sqrt(var_); } // σ̂ par axe (m)
    [[nodiscard]] long acceptedCount() const noexcept { return accepted_; }
    [[nodiscard]] long rejectedCount() const noexcept { return rejected_; }
    [[nodiscard]] const GateParams& params() const noexcept { return p_; }

private:
    GateParams p_;
    double var_;   // σ̂², variance de l'innovation par axe (m²)
    double c_;     // k²/2 : plafond de u, en unités de var_
    double kappa_; // 1 − exp(−c) : correction du plafond
    long accepted_{0};
    long rejected_{0};
};

} // namespace fieldnav::estimation
