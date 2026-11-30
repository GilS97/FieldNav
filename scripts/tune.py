"""Réglage des hyperparamètres de FieldNav (fusion α, lookahead, vitesse) par recherche en grille.

Usage (depuis la racine du dépôt, après « cmake --build --preset release ») :
    .venv/Scripts/python scripts/tune.py               # grossier → affinage → test
    .venv/Scripts/python scripts/tune.py --workers 3   # nombre de missions en parallèle

Protocole (pour ne pas « régler sur le bruit ») :
  1. GROSSIER : toute la grille, sur 10 seeds d'entraînement (100 à 109).
  2. AFFINAGE : les 6 meilleures configurations, sur 30 seeds d'entraînement (100 à 129).
  3. TEST : la meilleure configuration ET la configuration par défaut, sur 30 seeds JAMAIS vues
     pendant le réglage (200 à 229). C'est ce chiffre-là, et lui seul, qui mesure le gain.
Critère, dans l'ordre : le nombre de sorties de rang (un robot qui écrase les plants ne « gagne »
pas en moyenne), puis la médiane de l'erreur latérale RMS, puis le 90e centile. Ce n'est pas une
exclusion stricte : certaines réalisations du GPS (la seed 115, biais très défavorable pendant le
trou) font sortir le robot quelle que soit la configuration, défaut compris.

Conditions fixes (celles de la métrique, ADR 0005) : rang droit de 50 m, GPS σ = 1 m, 20 % de
pertes, biais 0,02 m/√s, trou GNSS de 10 s au milieu du rang (placé selon la vitesse).
La scène « robot_diffdrive » (sans plants) donne exactement la même physique que « row_straight »
(les plants n'ont aucune collision) et tourne deux fois plus vite.

Les résultats sont gardés dans results/tuning/runs.csv : relancer le script reprend là où il
s'est arrêté (les missions déjà faites ne sont pas refaites).
"""

import argparse
import csv
import itertools
import pathlib
import re
import statistics
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

ROOT = pathlib.Path(__file__).resolve().parents[1]
OUT = ROOT / "results" / "tuning"
RUNS = OUT / "runs.csv"
ROW_LENGTH = 50.0

GRID = {
    "alpha": [0.01, 0.02, 0.03, 0.05, 0.08, 0.12],
    "lookahead": [0.6, 0.8, 1.2, 1.6, 2.0],
    "speed": [0.3, 0.45, 0.6],
}
DEFAULT = (0.05, 0.8, 0.3)  # réglage d'avant le 30 nov. 2026, gardé comme point de comparaison
TRAIN_COARSE = range(100, 110)
TRAIN_REFINE = range(100, 130)
TEST = range(200, 230)
RE_RMS = re.compile(r"latérale RMS : ([0-9.]+) m \(max ([0-9.]+) m\)")


def exe() -> pathlib.Path:
    for p in ("build/release/apps/fieldnav_run.exe", "build/release/apps/fieldnav_run"):
        if (ROOT / p).exists():
            return ROOT / p
    raise SystemExit("fieldnav_run introuvable : cmake --preset release && cmake --build --preset release")


def key(alpha: float, look: float, speed: float, seed: int) -> str:
    return f"{alpha:g}|{look:g}|{speed:g}|{seed}"


def load_cache() -> dict[str, tuple[float, float, int]]:
    if not RUNS.exists():
        return {}
    with RUNS.open(encoding="utf-8") as f:
        return {key(float(r["alpha"]), float(r["lookahead"]), float(r["speed"]), int(r["seed"])):
                (float(r["rms"]), float(r["max"]), int(r["off_row"])) for r in csv.DictReader(f)}


def run_one(alpha: float, look: float, speed: float, seed: int) -> tuple[float, float, int]:
    # Trou GNSS de 10 s au milieu du rang, quelle que soit la vitesse.
    mid = ROW_LENGTH / speed / 2
    cmd = [str(exe()), "--scene", "robot_diffdrive", "--reference",
           str(ROOT / "data" / "reference_straight.csv"), "--pose-source", "fusion",
           "--seed", str(seed), "--alpha", str(alpha), "--lookahead", str(look),
           "--speed", str(speed), "--gps-outage", f"{mid - 5:.1f},{mid + 5:.1f}"]
    out = subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8")
    m = RE_RMS.search(out.stdout)
    if out.returncode == 2 or not m:
        raise RuntimeError(f"échec de {' '.join(cmd)} :\n{out.stdout}{out.stderr}")
    return float(m.group(1)), float(m.group(2)), int(out.returncode == 1)


def evaluate(configs, seeds, workers: int, cache: dict) -> dict:
    """Lance les missions manquantes (en parallèle), renvoie {config: [(rms, max, off_row)...]}."""
    todo = [(c, s) for c in configs for s in seeds if key(*c, s) not in cache]
    if todo:
        print(f"  {len(todo)} missions à lancer ({workers} en parallèle)...", flush=True)
        new_file = not RUNS.exists()
        OUT.mkdir(parents=True, exist_ok=True)
        with RUNS.open("a", newline="", encoding="utf-8") as f, \
                ThreadPoolExecutor(max_workers=workers) as pool:
            w = csv.writer(f)
            if new_file:
                w.writerow(["alpha", "lookahead", "speed", "seed", "rms", "max", "off_row"])
            futures = {pool.submit(run_one, *c, s): (c, s) for c, s in todo}
            for i, fut in enumerate(futures, 1):
                c, s = futures[fut]
                res = fut.result()
                cache[key(*c, s)] = res
                w.writerow([*c, s, *res])
                f.flush()
                if i % 50 == 0:
                    print(f"  {i}/{len(todo)}", flush=True)
    return {c: [cache[key(*c, s)] for s in seeds] for c in configs}


def summary(results: list[tuple[float, float, int]]) -> dict:
    rms = [r[0] for r in results]
    return {"median": statistics.median(rms), "p90": sorted(rms)[int(0.9 * (len(rms) - 1))],
            "worst_max": max(r[1] for r in results), "off_row": sum(r[2] for r in results),
            "under_15": sum(r < 0.15 for r in rms), "n": len(rms)}


def rank(scored: dict) -> list:
    return sorted(scored.items(), key=lambda cs: (cs[1]["off_row"], cs[1]["median"], cs[1]["p90"]))


def fmt(c, s) -> str:
    return (f"α={c[0]:<5g} L={c[1]:<4g} v={c[2]:<4g}  médiane {s['median'] * 100:5.1f} cm  "
            f"p90 {s['p90'] * 100:5.1f} cm  sous 15 cm : {s['under_15']}/{s['n']}  "
            f"max {s['worst_max'] * 100:4.0f} cm  sorties : {s['off_row']}")


def main() -> int:
    sys.stdout.reconfigure(encoding="utf-8")
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--workers", type=int, default=3)
    args = p.parse_args()
    cache = load_cache()
    grid = list(itertools.product(GRID["alpha"], GRID["lookahead"], GRID["speed"]))

    print(f"1. GROSSIER : {len(grid)} configurations × {len(TRAIN_COARSE)} seeds")
    coarse = {c: summary(r) for c, r in evaluate(grid, TRAIN_COARSE, args.workers, cache).items()}
    best6 = [c for c, _ in rank(coarse)[:6]]
    for c in best6:
        print("   " + fmt(c, coarse[c]))

    print(f"2. AFFINAGE : 6 meilleures + défaut × {len(TRAIN_REFINE)} seeds")
    refine_cfgs = list(dict.fromkeys(best6 + [DEFAULT]))
    refine = {c: summary(r) for c, r in evaluate(refine_cfgs, TRAIN_REFINE, args.workers, cache).items()}
    for c, s in rank(refine):
        print("   " + fmt(c, s) + ("   ← défaut actuel" if c == DEFAULT else ""))
    best = rank(refine)[0][0]

    print(f"3. TEST sur {len(TEST)} seeds jamais vues (200 à 229)")
    test = {c: summary(r) for c, r in evaluate([DEFAULT, best], TEST, args.workers, cache).items()}
    for c in (DEFAULT, best):
        print(("   défaut  " if c == DEFAULT else "   réglé   ") + fmt(c, test[c]))
    gain = (test[DEFAULT]["median"] - test[best]["median"]) * 100
    print(f"Gain mesuré sur les seeds de test : {gain:+.1f} cm de médiane.")

    with (OUT / "summary.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["stage", "alpha", "lookahead", "speed", "median", "p90", "under_15", "n",
                    "worst_max", "off_row"])
        for stage, scored in (("coarse", coarse), ("refine", refine), ("test", test)):
            for c, s in scored.items():
                w.writerow([stage, *c, s["median"], s["p90"], s["under_15"], s["n"],
                            s["worst_max"], s["off_row"]])
    print(f"Détail : {RUNS} ; synthèse : {OUT / 'summary.csv'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
