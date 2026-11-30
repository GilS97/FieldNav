// Rejet des mesures GPS aberrantes (voir innovation_gate.hpp pour les maths et les pièges).

#include <algorithm>
#include <fieldnav/estimation/innovation_gate.hpp>

namespace fieldnav::estimation {

bool InnovationGate::accept(double dx, double dy) noexcept {
    const double r2 = (dx * dx) + (dy * dy);
    const double k = p_.k;
    const bool ok = r2 <= k * k * var_;
    const double u = std::min(r2 / 2.0, c_ * var_);
    const double beta = p_.beta;
    var_ = (1 - beta) * var_ + (beta * u) / kappa_;
    if (ok) {
        ++accepted_;
    } else {
        ++rejected_;
    }
    return ok;
}

} // namespace fieldnav::estimation
