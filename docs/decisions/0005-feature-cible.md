# ADR-0005 — Feature cible : suivre un rang de culture à partir d'une pose estimée

## Statut

Accepté — 1er novembre 2026 (planning recalé d'une semaine le même jour)
Amendé — 27 novembre 2026 : livrable recalé au 1er décembre ; résultat mesuré de la métrique
(section « Résultat mesuré »).
Amendé — 30 novembre 2026 : valeurs par défaut réglées (α = 0,01, lookahead 0,6 m), section
« Réglage des hyperparamètres ».

## Contexte

Au 1er novembre 2026, FieldNav a un squelette de build, une CI verte et un module
`sensor_utils` (ADR-0004), mais aucune fonctionnalité de bout en bout. Le dépôt sert de support
au mémoire de M2 et au dossier de thèse : il faut une démonstration mesurable, reproductible et
montrable avant fin novembre, puis des expériences en décembre.

Le planning initial (jalons du 26 octobre au 23 novembre) a pris une semaine de retard : le
code de `sensor_utils` était perdu et la CI de `main` était rouge depuis mai.

## Décision

D'ici le 23 novembre 2026, FieldNav fait une seule chose :

- un robot différentiel simulé dans MuJoCo ;
- qui estime sa pose en fusionnant une odométrie bruitée (±2 % sur les roues) et un GPS bruité
  (filtre complémentaire, correction de x et y seulement) ;
- qui suit un rang de culture droit en boucle fermée (pure pursuit) à partir de cette estimée ;
- qui exporte sa télémétrie dans un format documenté (`docs/telemetry_format.md`), réutilisable
  tel quel par le robot réel en janvier ;
- qui est montré par une vidéo de 30 s et un README avec une figure d'erreur.

**Métrique de succès** : erreur latérale RMS < 15 cm sur 50 m, avec un GPS à σ = 1,0 m, 20 % de
pertes et un trou GNSS de 10 s au milieu du rang. Toute expérience est seedée : même seed, même
CSV.

**Jalons** (une issue GitHub « Jalon <date> » par jalon ; fermer l'issue = jalon atteint) :

| Date | Jalon | On sait que c'est fait quand… |
|---|---|---|
| 3 nov | Fondations | ADR 0004 et 0005 commités ; 4 issues ouvertes ; module `odometry` avec API et tests (ligne droite, quart de tour, cercle à 5 cm) ; CI verte |
| 9 nov | Capteurs | Odométrie alimentée par la sim ; `GpsSim` seedé avec tests statistiques ; fusion complémentaire ; scène de rang droit + CSV de référence ; RMS odo / gps / fusion imprimés en fin de run |
| 16 nov | Contrôle | `Path` et `PurePursuit` testés ; suivi sur vérité terrain puis sur fusion, rang droit ; `fieldnav_run` avec options ; `scripts/run_matrix.sh` ; matrice réduite dans la CI |
| 23 nov | Livrable | `TelemetryWriter` CSV ; `scripts/plot_run.py` ; README avec GIF, tableau RMS et quickstart vérifié sur clone frais ; tag `v0.1.0` ; MP4 de 30 s en release |

**Hors périmètre** jusqu'au 23 novembre : lidar, vision, SLAM, détection réelle du rang,
demi-tour en bout de rang, multi-robots, Isaac Lab, Kalman / UKF / graphes de facteurs (pas
avant janvier), refonte de l'architecture, nouveau framework de build, nouvelle dépendance
lourde.

## Conséquences

- ✅ Une définition de « fini » unique et chiffrée : chaque tâche se juge à son effet sur la
  métrique.
- ✅ Les courbes de décembre (RMS en fonction de σ GPS, du taux de pertes, de la durée du trou)
  réutilisent directement `fieldnav_run` et `run_matrix.sh`.
- ⚠️ Le rang courbe n'est plus garanti. Mitigation : il est ajouté au jalon Contrôle seulement si
  le suivi sur le rang droit est validé avant le 13 novembre ; sinon il passe en décembre.
- ⚠️ La sortie JSON Lines (pour MQTT) n'est plus dans un jalon. Mitigation : même clés que le CSV,
  ajoutée s'il reste du temps avant le 23 novembre, et au plus tard pour le banc réel de janvier.
- ⚠️ Le planning suppose environ une tâche de 50 minutes par jour jusqu'au 16 novembre.
  Mitigation : si un jalon glisse encore, la vidéo passe en décembre plutôt que de couper la
  feature.

## Résultat mesuré (27 novembre 2026)

Mesuré avec `fieldnav_run` (rang droit de 50 m, GPS σ = 1 m, 20 % de pertes, trou GNSS de 80 à
90 s, α = 0,05, lookahead 0,8 m), erreur latérale **vraie** RMS sur toute la mission :

| Pose donnée au pilote | Seed 42 | 11 seeds (1 à 10 et 42) |
|---|---|---|
| vérité terrain | 0,0 cm | — |
| odométrie seule | 34,8 cm, sortie de rang à 43,7 m | — |
| fusion | 14,4 cm (max 30,9 cm) | médiane 18,1 cm (13,0 à 30,8 cm) ; 3 seeds sur 11 sous 15 cm ; 0 sortie de rang (max ≤ 54 cm) |

**L'objectif RMS < 15 cm n'est pas atteint en médiane.** Il est conservé tel quel : le déplacer
après la mesure ôterait toute valeur à la métrique. Ce qui est atteint : la fusion termine le rang
dans tous les cas, là où l'odométrie seule en sort.

**Cause identifiée.** Le GPS simulé porte un biais en marche aléatoire (0,02 m/√s), soit
0,02·√170 ≈ 26 cm d'écart-type au bout des 170 s du rang. Le GPS étant le seul capteur absolu,
aucun filtre (complémentaire ou de Kalman) ne peut séparer ce biais de la position : il passe dans
l'estimée. Faire varier α (0,02 à 0,1) et le lookahead (0,8 à 1,5 m) ne descend pas sous ce
plancher (12 à 21 cm selon la seed).

**Conséquence.** Les expériences de décembre mesureront l'erreur latérale en fonction de σ_GPS,
du taux de pertes, de la durée du trou **et de l'intensité du biais**, sur un nombre de seeds
suffisant pour donner médiane et dispersion. Le chiffre du mémoire sera une distribution, pas une
seed.

## Réglage des hyperparamètres (30 novembre 2026)

**Protocole** (`scripts/tune.py`, mêmes conditions que la métrique, trou GNSS de 10 s au milieu
du rang) : grille α ∈ {0,01 ; 0,02 ; 0,03 ; 0,05 ; 0,08 ; 0,12} × lookahead ∈ {0,6 ; 0,8 ; 1,2 ;
1,6 ; 2,0 m} × vitesse ∈ {0,3 ; 0,45 ; 0,6 m/s} sur 10 seeds (100 à 109) ; affinage des 6
meilleures sur 30 seeds (100 à 129) ; classement par sorties de rang, puis médiane, puis 90e
centile ; mesure finale sur 30 seeds **jamais vues** (200 à 229).

| 30 seeds de test | Médiane RMS | 90e centile | Sous 15 cm | Sorties de rang |
|---|---|---|---|---|
| v0.1.0 (α 0,05, L 0,8 m, 0,3 m/s) | 22,1 cm | 36,4 cm | 3 | 3 |
| réglé (α 0,01, L 0,6 m, 0,3 m/s) | **16,7 cm** | 30,2 cm | 11 | 1 |

**Décision.** α = 0,01 et lookahead 0,6 m deviennent les valeurs par défaut ; la vitesse reste
0,3 m/s.

- α domine : le bruit GPS recopié dans l'estimée vaut σ·√(α/(2−α)), soit ≈ 7 cm pour α = 0,01
  contre 16 cm pour 0,05. Plus bas, l'odométrie dérive trop entre deux corrections (médiane sur
  les seeds d'entraînement 100 à 129 : 12,8 cm pour 0,01 ; 14,3 cm pour 0,0075 ; 15,2 cm pour
  0,005 ; 15,8 cm pour 0,003).
- Le lookahead change la médiane de ±1 cm sur le rang droit : l'erreur vient de l'estimée.
- 0,45 et 0,6 m/s font plus de sorties de rang (11 sur 50 à 0,6 m/s avec α = 0,01).

**Limites, à dire dans le mémoire.**

- L'écart d'une seed à l'autre (9 à 46 cm) est grand devant le gain. Sur les 11 seeds du
  27 novembre (1 à 10 et 42), la médiane passe de 18,1 à 18,9 cm : le gain ne se voit pas sur un
  si petit échantillon. Seul l'échantillon de 30 seeds jamais vues fait foi. Seed 42 : 14,4 → 19,0 cm.
- α = 0,01 est réglé pour le rang droit. Sur un parcours en virages permanents (test
  d'intégration des capteurs), l'erreur de position de la fusion passe de 0,28 à 0,59 m : à
  revoir pour le rang courbe.
- La seed 115 sort du rang quelle que soit la configuration : le biais du GPS reste le plancher.

## Rejet des mesures GPS aberrantes (30 novembre 2026)

**Idée.** Comparer chaque mesure GPS à la position prédite par l'odométrie (l'innovation),
apprendre en ligne l'écart-type σ̂ de cette innovation, et rejeter la mesure si son innovation
dépasse 3σ̂ (`estimation::InnovationGate`, `fieldnav_run --gps-gate on`). Pour l'évaluer, le
GPS simulé peut produire des sauts de 3 à 10 m (multitrajets, `--gps-multipath P`).

**Mesure** (`scripts/eval_gate.py`, 30 seeds de test 200 à 229, réglage par défaut ; même seed =
mêmes mesures GPS avec et sans portillon, comparaison appariée) :

| Sauts | Médiane sans portillon | Médiane avec | Seeds améliorées | Sorties de rang (sans → avec) |
|---|---|---|---|---|
| 0 % | 16,7 cm | 15,9 cm | 17/30 | 1 → 1 |
| 5 % | 18,9 cm | 16,2 cm | 19/30 | 2 → 1 |
| 10 % | 19,3 cm | 16,2 cm | 21/30 | 2 → 0 |
| 20 % | 23,8 cm | 17,8 cm | 21/30 | 2 → 2 |

**Lecture.** Avec des sauts, le portillon rend la fusion presque insensible à leur taux (médiane
16 à 18 cm au lieu de 19 à 24 cm). 21 seeds améliorées sur 30 : un test du signe donne p ≈ 0,02,
le gain n'est pas un effet du hasard. Sans sauts, le gain (0,8 cm, 17/30, p ≈ 0,3) n'est pas
significatif : le GPS gaussien n'a presque pas d'aberrants à rejeter. Le portillon ne touche pas
au biais lent du GPS, qui reste le plancher.

**Décision.** Le portillon reste désactivé par défaut tant que le GPS par défaut n'a pas de sauts
(la mission par défaut reste celle de la v0.1.0). Il sera activé sur le banc réel de janvier,
dont le GPS aura de vrais multitrajets.
