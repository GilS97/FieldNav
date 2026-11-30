"""Mesure du rejet des mesures GPS aberrantes (--gps-gate) avec et sans sauts GPS (multitrajets).

Usage (depuis la racine du dépôt, après « cmake --build --preset release ») :
    .venv/Scripts/python scripts/eval_gate.py               # missions + tableau + figure
    .venv/Scripts/python scripts/eval_gate.py --workers 3

Protocole : les 30 seeds de test du réglage (200 à 229, jamais utilisées pour régler), les
valeurs par défaut (α = 0,01, lookahead 0,6 m, 0,3 m/s), les conditions de la métrique (rang
droit de 50 m, GPS σ = 1 m, 20 % de pertes, trou GNSS de 10 s au milieu du rang), et pour
chaque taux de sauts p ∈ {0 ; 0,05 ; 0,1 ; 0,2} : portillon désactivé puis activé.
Même seed = mêmes mesures GPS dans les deux cas (générateur des sauts à part, sauts emboîtés
d'un taux à l'autre) : la comparaison off / on est appariée, seed par seed.

Sorties : results/gate/runs.csv (une ligne par mission, reprise possible), le tableau dans la
console, et results/gate/fig/gate_multipath.{png,pdf} au style du mémoire.
"""

import argparse
import csv
import pathlib
import statistics
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from tune import RE_RMS, ROW_LENGTH, exe  # noqa: E402  (même exécutable, même lecture du RMS)

ROOT = pathlib.Path(__file__).resolve().parents[1]
OUT = ROOT / "results" / "gate"
RUNS = OUT / "runs.csv"
SEEDS = range(200, 230)
RATES = [0.0, 0.05, 0.1, 0.2]
GATES = ["off", "on"]
SPEED = 0.3
CM = 1 / 2.54


def run_one(rate: float, gate: str, seed: int) -> tuple[float, float, int]:
    mid = ROW_LENGTH / SPEED / 2
    cmd = [str(exe()), "--scene", "robot_diffdrive", "--reference",
           str(ROOT / "data" / "reference_straight.csv"), "--pose-source", "fusion",
           "--seed", str(seed), "--gps-multipath", str(rate), "--gps-gate", gate,
           "--gps-outage", f"{mid - 5:.1f},{mid + 5:.1f}"]
    out = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8")
    m = RE_RMS.search(out.stdout)
    if out.returncode == 2 or not m:
        raise RuntimeError(f"échec de {' '.join(cmd)} :\n{out.stdout}{out.stderr}")
    return float(m.group(1)), float(m.group(2)), int(out.returncode == 1)


def key(rate: float, gate: str, seed: int) -> str:
    return f"{rate:g}|{gate}|{seed}"


def load() -> dict:
    if not RUNS.exists():
        return {}
    with RUNS.open(encoding="utf-8") as f:
        return {key(float(r["rate"]), r["gate"], int(r["seed"])):
                (float(r["rms"]), float(r["max"]), int(r["off_row"])) for r in csv.DictReader(f)}


def evaluate(workers: int) -> dict:
    cache = load()
    todo = [(r, g, s) for r in RATES for g in GATES for s in SEEDS if key(r, g, s) not in cache]
    if todo:
        print(f"{len(todo)} missions à lancer ({workers} en parallèle)...", flush=True)
        OUT.mkdir(parents=True, exist_ok=True)
        new_file = not RUNS.exists()
        with RUNS.open("a", newline="", encoding="utf-8") as f, \
                ThreadPoolExecutor(max_workers=workers) as pool:
            w = csv.writer(f)
            if new_file:
                w.writerow(["rate", "gate", "seed", "rms", "max", "off_row"])
            futures = {pool.submit(run_one, *job): job for job in todo}
            for i, fut in enumerate(futures, 1):
                job = futures[fut]
                cache[key(*job)] = fut.result()
                w.writerow([*job, *cache[key(*job)]])
                f.flush()
                if i % 40 == 0:
                    print(f"  {i}/{len(todo)}", flush=True)
    return cache


def report(cache: dict) -> list[dict]:
    rows = []
    print(f"\n30 seeds de test (200 à 229), α = 0,01, L = 0,6 m, v = {SPEED} m/s")
    print("  sauts   portillon   médiane     p90   sous 15 cm   sorties   seeds améliorées")
    for rate in RATES:
        rms = {g: [cache[key(rate, g, s)][0] for s in SEEDS] for g in GATES}
        better = sum(on < off for on, off in zip(rms["on"], rms["off"]))
        for g in GATES:
            vals = sorted(rms[g])
            row = {"rate": rate, "gate": g, "median": statistics.median(vals),
                   "p90": vals[int(0.9 * (len(vals) - 1))],
                   "under_15": sum(v < 0.15 for v in vals),
                   "off_row": sum(cache[key(rate, g, s)][2] for s in SEEDS), "values": vals}
            rows.append(row)
            extra = f"{better}/30" if g == "on" else ""
            print(f"  {rate:5.0%}   {g:>9}   {row['median'] * 100:5.1f} cm  "
                  f"{row['p90'] * 100:5.1f} cm   {row['under_15']:4d}/30   {row['off_row']:5d}"
                  f"     {extra}")
    return rows


def plot(rows: list[dict]) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.rcParams.update({"font.size": 9, "legend.fontsize": 8, "xtick.labelsize": 8,
                         "ytick.labelsize": 8, "savefig.dpi": 200, "pdf.fonttype": 42,
                         "axes.spines.top": False, "axes.spines.right": False})
    colors = {"off": "#8a8a85", "on": "#2a78d6"}
    labels = {"off": "sans portillon", "on": "avec portillon (k = 3)"}
    fig, ax = plt.subplots(figsize=(16 * CM, 9 * CM))
    for g, dx in (("off", -0.12), ("on", 0.12)):
        sub = [r for r in rows if r["gate"] == g]
        for i, r in enumerate(sub):
            xs = [i + dx + ((j * 37) % 11 - 5) * 0.012 for j in range(len(r["values"]))]
            ax.scatter(xs, [v * 100 for v in r["values"]], s=9, color=colors[g], alpha=0.55,
                       edgecolor="none", zorder=3)
            ax.plot([i + dx - 0.09, i + dx + 0.09], [r["median"] * 100] * 2, color=colors[g],
                    lw=2.2, zorder=4)
        ax.plot([i + dx for i in range(len(sub))], [r["median"] * 100 for r in sub],
                color=colors[g], lw=1, ls=":", zorder=2,
                label=f"{labels[g]} — médianes "
                      + " / ".join(f"{r['median'] * 100:.1f}" for r in sub) + " cm")
    ax.axhline(15, color="#e34948", lw=1, ls="--", zorder=1)
    ax.text(1.01, 15, "objectif\n15 cm", color="#e34948", fontsize=8, ha="left", va="center",
            transform=ax.get_yaxis_transform())
    ax.set_xticks(range(len(RATES)), [f"{r:.0%} de sauts" for r in RATES])
    ax.set_ylabel("erreur latérale RMS par seed (cm)")
    ax.set_title("Rejet des mesures GPS aberrantes — 30 seeds de test, sauts de 3 à 10 m",
                 loc="left", fontsize=9)
    ax.grid(axis="y", color="#e6e6e2", lw=0.6)
    ax.set_xlim(-0.5, len(RATES) - 0.5)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.1), frameon=False, ncol=1)
    out = OUT / "fig"
    out.mkdir(parents=True, exist_ok=True)
    for ext in ("png", "pdf"):
        fig.savefig(out / f"gate_multipath.{ext}", bbox_inches="tight")
    plt.close(fig)
    print(f"\nécrit : {out / 'gate_multipath'}.png + .pdf")


def main() -> int:
    sys.stdout.reconfigure(encoding="utf-8")
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--workers", type=int, default=3)
    args = p.parse_args()
    plot(report(evaluate(args.workers)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
