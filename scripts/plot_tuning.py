"""Figures du réglage des hyperparamètres (résultats de scripts/tune.py), au style du mémoire.

Usage : .venv/Scripts/python scripts/plot_tuning.py   →  results/tuning/fig/
    tuning_grille     médiane de l'erreur latérale RMS pour chaque (α, lookahead), un panneau par
                      vitesse (étape grossière, 10 seeds) ; case barrée = au moins une sortie de rang
    tuning_test       distribution sur les 30 seeds de test : réglage par défaut contre réglage choisi

Une seule teinte (bleu, du clair au foncé) pour la carte : c'est une grandeur ordonnée (une erreur),
pas des catégories ; la valeur est écrite dans chaque case, la couleur n'est qu'un repère.
"""

import csv
import pathlib
import statistics
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.colors import LinearSegmentedColormap  # noqa: E402

ROOT = pathlib.Path(__file__).resolve().parents[1]
TUNING = ROOT / "results" / "tuning"
CM = 1 / 2.54
INK, MUTED = "#2b2b2b", "#8a8a85"
BLUES = LinearSegmentedColormap.from_list("bleus", ["#e8f1fc", "#86b6ef", "#2a78d6", "#104281"])
DEFAULT_COLOR, TUNED_COLOR = "#8a8a85", "#1baf7a"

plt.rcParams.update({"font.size": 9, "axes.titlesize": 9, "legend.fontsize": 8,
                     "xtick.labelsize": 8, "ytick.labelsize": 8, "savefig.dpi": 200,
                     "pdf.fonttype": 42, "axes.spines.top": False, "axes.spines.right": False})


def read_summary() -> list[dict]:
    with (TUNING / "summary.csv").open(encoding="utf-8") as f:
        return [{k: (v if k == "stage" else float(v)) for k, v in r.items()} for r in csv.DictReader(f)]


def read_runs() -> list[dict]:
    with (TUNING / "runs.csv").open(encoding="utf-8") as f:
        return [{k: float(v) for k, v in r.items()} for r in csv.DictReader(f)]


def save(fig, name: str) -> None:
    out = TUNING / "fig"
    out.mkdir(parents=True, exist_ok=True)
    for ext in ("png", "pdf"):
        fig.savefig(out / f"{name}.{ext}", bbox_inches="tight")
    plt.close(fig)
    print(f"écrit : {out / name}.png + .pdf")


def plot_grid(rows: list[dict]) -> None:
    coarse = [r for r in rows if r["stage"] == "coarse"]
    alphas = sorted({r["alpha"] for r in coarse})
    looks = sorted({r["lookahead"] for r in coarse})
    speeds = sorted({r["speed"] for r in coarse})
    vmin = min(r["median"] for r in coarse) * 100
    vmax = max(r["median"] for r in coarse) * 100
    fig, axes = plt.subplots(1, len(speeds), figsize=(16 * CM, 7.5 * CM), sharey=True)
    for ax, v in zip(axes, speeds):
        grid = [[None] * len(alphas) for _ in looks]
        for r in coarse:
            if r["speed"] == v:
                grid[looks.index(r["lookahead"])][alphas.index(r["alpha"])] = r
        values = [[c["median"] * 100 for c in row] for row in grid]
        ax.imshow(values, cmap=BLUES, vmin=vmin, vmax=vmax, aspect="auto", origin="lower")
        for i, row in enumerate(grid):
            for j, c in enumerate(row):
                dark = c["median"] * 100 > (vmin + vmax) / 2
                ax.text(j, i, f"{c['median'] * 100:.0f}", ha="center", va="center", fontsize=7,
                        color="white" if dark else INK)
                if c["off_row"] > 0:  # au moins une sortie de rang : configuration exclue
                    ax.plot([j - 0.45, j + 0.45], [i - 0.45, i + 0.45], color="#e34948", lw=1)
        ax.set_xticks(range(len(alphas)), [f"{a:g}" for a in alphas])
        ax.set_yticks(range(len(looks)), [f"{l:g}" for l in looks])
        ax.set_title(f"v = {v:g} m/s", loc="left")
        ax.set_xlabel("α (gain de la fusion)")
        for side in ("left", "bottom"):
            ax.spines[side].set_visible(False)
    axes[0].set_ylabel("lookahead L (m)")
    fig.suptitle("Médiane de l'erreur latérale RMS (cm), 10 seeds d'entraînement — "
                 "case barrée : au moins une sortie de rang", x=0.01, ha="left", fontsize=9)
    fig.tight_layout()
    save(fig, "tuning_grille")


def plot_test(rows: list[dict], runs: list[dict]) -> None:
    test = [r for r in rows if r["stage"] == "test"]
    v010 = next(r for r in test if (r["alpha"], r["lookahead"], r["speed"]) == (0.05, 0.8, 0.3))
    tuned = next(r for r in test if r is not v010) if len(test) > 1 else v010
    fig, ax = plt.subplots(figsize=(16 * CM, 6.5 * CM))
    for y, (cfg, color, name) in enumerate(((v010, DEFAULT_COLOR, "v0.1.0"),
                                            (tuned, TUNED_COLOR, "réglé (défaut actuel)"))):
        vals = sorted(r["rms"] * 100 for r in runs
                      if (r["alpha"], r["lookahead"], r["speed"]) ==
                      (cfg["alpha"], cfg["lookahead"], cfg["speed"]) and 200 <= r["seed"] < 230)
        jitter = [((i * 37) % 11 - 5) * 0.03 for i in range(len(vals))]
        ax.scatter(vals, [y + j for j in jitter], s=14, color=color, edgecolor="white", lw=0.6,
                   zorder=3)
        med = statistics.median(vals)
        ax.plot([med, med], [y - 0.3, y + 0.3], color=INK, lw=2, zorder=4)
        ax.text(med, y + 0.36, f"médiane {med:.1f} cm", ha="center", fontsize=8, color=INK)
        label = (f"{name}\nα = {cfg['alpha']:g}, L = {cfg['lookahead']:g} m, "
                 f"v = {cfg['speed']:g} m/s")
        ax.text(-0.01, y, label, transform=ax.get_yaxis_transform(), ha="right", va="center",
                fontsize=8)
    ax.axvline(15, color="#e34948", lw=1, ls="--", zorder=2)
    ax.text(15, 1.62, "objectif 15 cm", color="#e34948", fontsize=8, ha="left")
    ax.set_yticks([])
    ax.set_ylim(-0.6, 1.8)
    ax.set_xlabel("erreur latérale RMS par seed (cm) — 30 seeds de test, jamais vues au réglage")
    ax.grid(axis="x", color="#e6e6e2", lw=0.6)
    ax.spines["left"].set_visible(False)
    save(fig, "tuning_test")


def main() -> int:
    sys.stdout.reconfigure(encoding="utf-8")
    rows = read_summary()
    plot_grid(rows)
    plot_test(rows, read_runs())
    return 0


if __name__ == "__main__":
    sys.exit(main())
