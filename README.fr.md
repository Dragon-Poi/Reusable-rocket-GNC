# GNC pour fusées réutilisables dans KSP — Atterrissage de précision avec kRPC · v0.2.1

[English](README.md) · [简体中文](README.zh-CN.md) · Français

Ce système de guidage, navigation et commande (GNC) en Python pilote des fusées réutilisables dans Kerbal Space Program (KSP) via kRPC. Il gère le décollage, prévoit l’apogée de la trajectoire et le point de chute, allume le moteur pour corriger la trajectoire si nécessaire, puis règle la poussée et l’attitude jusqu’au contact avec la surface. Il peut aussi prendre en charge un véhicule déjà en vol pour l’atterrissage.

Le projet inclut un simulateur 3D hors ligne qui partage la machine à états, le guidage et les contrôleurs avec l’interface KSP. Les deux modes enregistrent la télémétrie dans un fichier CSV, à partir duquel on peut générer une relecture 3D interactive consultable hors ligne dans un navigateur. Dans KSP, il est également possible d’afficher des vecteurs de suivi pendant le vol.

![Une fusée réutilisable allume son moteur juste au-dessus du toit du VAB dans KSP](docs/images/landing.jpg)

*Approche finale du toit du bâtiment d’assemblage des véhicules (VAB) dans KSP, après un vol qui a atteint environ 20 km au-dessus du pas de tir.*

## Nouveautés de la v0.2.1

La fusée corrige le point de chute prévu en altitude, puis utilise sa position et sa vitesse horizontales pour s’aligner sur le toit. En sortie d’alignement, la v0.2.1 reprend la consigne de vitesse verticale et l’accélération anticipée du cycle précédent pour éviter une coupure brusque des gaz.

Trois vols dans KSP ont donné des écarts horizontaux de **0,479 m, 0,524 m et 0,537 m**. Pour ces trois vols, les gaz sont restés ouverts entre la fin de l’alignement et le contact. Ces mesures dépendent du véhicule et de la sauvegarde. La simulation hors ligne part de conditions différentes.

## Organisation du projet

- `landing/` — Pilotage, simulateur, générateur de relecture et ressources web
- `tests/` — Tests unitaires et test facultatif d’export dans le navigateur
- `docs/images/` — Illustrations du README
- `logs/` — Journaux CSV et relectures HTML créés en local et ignorés par Git

## Démarrage rapide

Le projet nécessite **Python 3.10 ou supérieur**. Les exemples utilisent Python 3.12 et PowerShell. Après avoir cloné ou téléchargé le projet, exécutez les commandes à la racine du dépôt.

### Avec uv

Installez uv, puis synchronisez les dépendances de `uv.lock` et lancez la simulation hors ligne. [Installation d’uv](https://docs.astral.sh/uv/getting-started/installation/)

```powershell
uv sync --locked --python 3.12
uv run --locked -m landing --simulate
```

Par défaut, la simulation démarre au sol, vise une apogée de **20 000 m** au-dessus du point de départ et cible un point situé à **250 m à l’est** et **100 m au nord**. Le terminal affiche l’apogée atteinte, les vitesses au contact, l’inclinaison et l’écart horizontal au point visé. Lors d’un essai, la fusée a atteint environ **20 003 m**, s’est posée à **1,27 m** de la cible et a touché le sol à une vitesse verticale de **1,33 m/s**.

Le premier lancement crée `logs/take01.csv`. Le numéro augmente à chaque nouvel essai. Utilisez le chemin affiché dans le terminal pour la commande de relecture, puis ouvrez le fichier HTML obtenu dans un navigateur.

```powershell
uv run --locked -m landing.replay logs/take01.csv
```

### Avec Python et pip

Lorsque la commande `python` est disponible dans votre terminal, créez un environnement virtuel, installez les dépendances de [`requirements.txt`](requirements.txt), puis lancez la simulation et générez sa relecture.

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe -m landing --simulate
.\.venv\Scripts\python.exe -m landing.replay logs/take01.csv
```

Sous macOS ou Linux, créez l’environnement avec `python3 -m venv .venv` et utilisez `.venv/bin/python` pour les commandes suivantes.

## Vol dans KSP

Avec une installation via pip, remplacez le préfixe `uv run --locked` des exemples par `.\.venv\Scripts\python.exe` sous Windows ou `.venv/bin/python` sous macOS et Linux. La configuration de kRPC dans le jeu et les paramètres de vol sont les mêmes.

### Préparer le jeu et la fusée

1. Dans KSP 1.12.5, installez le module **kRPC 0.8.x** compatible avec le client Python. Consultez la version fixée du client Python dans [`requirements.txt`](requirements.txt). [Versions de kRPC](https://github.com/krpc/krpc/releases) · [Installation du serveur](https://krpc.github.io/krpc/0.8.0/getting-started.html)
2. Chargez une sauvegarde et ouvrez la fenêtre kRPC. Vérifiez que le serveur **Protobuf over TCP/IP** est actif. L’adresse locale par défaut est `127.0.0.1:50000`. [Configuration du serveur kRPC](https://krpc.github.io/krpc/0.8.0/getting-started.html#configuration)
3. Sélectionnez la fusée et laissez-la se stabiliser sur le pas de tir. Pour un premier essai, utilisez une fusée réutilisable à un étage, équipée d’un moteur principal qu’il est possible d’arrêter et de rallumer, de jambes d’atterrissage et de propulseurs RCS.
4. Renseignez `--leg-offset-m` avec la distance, mesurée dans l’axe de la fusée, entre le centre de masse et les pieds des jambes déployées, en mètres. Les exemples utilisent **8,5 m**. Utilisez la mesure de votre propre fusée.

Par défaut, le contrôleur sélectionne en priorité les moteurs déjà activés. Pour sélectionner des moteurs précis, donnez à leurs pièces la même étiquette dans KSP, puis indiquez `--engine-tag landing`. Le contrôleur peut déclencher une seule fois l’étape suivante de la séquence de lancement pour allumer les moteurs sélectionnés. Vérifiez l’ordre des étapes avant de lancer le programme. Avec `--stage-auto-separate off`, utilisez des moteurs déjà activés ou que le contrôleur peut rallumer directement.

### Revenir au pas de tir

Les décalages vers l’est et le nord sont mesurés depuis la position de la fusée au moment où le programme configure la cible. Si la fusée se trouve sur le pas de tir, `0, 0` désigne le point de décollage.

```powershell
uv run --locked -m landing --leg-offset-m 8.5 --target-height-m 10000 `
  --target-east-m 0 --target-north-m 0 --draw-vectors --log logs/return_to_pad.csv
```

`--target-height-m` fixe l’apogée balistique visée au-dessus du point de décollage. L’apogée réelle dépend de la poussée, de la traînée et de la réserve d’ergols prévue pour l’atterrissage.

### Cibler une latitude et une longitude

Les coordonnées sont exprimées en degrés décimaux. Le nord et l’est sont positifs, le sud et l’ouest sont négatifs. Renseignez ensemble la latitude et la longitude, ou utilisez les décalages est et nord. Si `--target-altitude-m` est omis, le programme utilise l’altitude de la surface indiquée par kRPC à ces coordonnées.

L’exemple utilise un point mesuré sur le toit du bâtiment d’assemblage des véhicules (VAB) au Centre spatial Kerbal. Vérifiez la position et l’altitude de la plateforme dans votre sauvegarde, car le niveau du bâtiment et les mods de terrain peuvent modifier la surface de collision.

```powershell
uv run --locked -m landing --leg-offset-m 8.5 --target-height-m 20000 `
  --target-latitude -0.096706 --target-longitude -74.618806 --target-altitude-m 175.5 `
  --draw-vectors --log logs/vab.csv
```

`--target-altitude-m` correspond à l’altitude de la surface visée au-dessus du niveau de la mer. `--leg-offset-m` tient compte de la distance entre le centre de masse et les pieds. Pour mesurer un toit, lancez un rayon vertical depuis un point situé au-dessus de la cible avec `space_center.raycast_distance()`, puis transmettez le point d’intersection à `body.altitude_at_position()` pour obtenir son altitude. [API de lancer de rayons de kRPC](https://krpc.github.io/krpc/0.8.0/python/api/space-center/space-center.html)

![La fusée réutilisable repose sur ses pieds d’atterrissage sur l’hélisurface du VAB](docs/images/landed.jpg)

*La fusée a atteint sa cible sur le toit du VAB dans KSP.*

### Atterrissage seul

Ajoutez `--landing-only` pour prendre en charge un véhicule déjà en descente. La machine à états démarre en descente balistique. Dans KSP, renseignez la cible et la distance entre le centre de masse et les pieds. En simulation, vous pouvez régler la hauteur et la vitesse verticale initiales.

```powershell
uv run --locked -m landing --simulate --landing-only --sim-height-m 500 `
  --sim-speed-mps -50 --log logs/landing_only.csv
```

## Options en ligne de commande

Exécutez `uv run --locked -m landing --help` pour afficher l’aide complète. Sous Windows, avec une installation via pip, exécutez `.\.venv\Scripts\python.exe -m landing --help`. Les durées de vol sont exprimées en temps de jeu.

### Mission et cible

| Option | Valeur par défaut | Description |
| --- | --- | --- |
| `--simulate` | Désactivée | Utilise le simulateur 3D hors ligne. |
| `--landing-only` | Désactivée | Démarre en descente balistique pour tester la séquence d’atterrissage. |
| `--target-height-m` | `20000` | Apogée visée au-dessus du point de décollage, en mètres. |
| `--target-east-m`, `--target-north-m` | `250, 100` pour un vol simulé complet, `0, 0` pour le mode atterrissage seul | Décalages vers l’est et le nord depuis le point de départ, en mètres. Dans KSP, renseignez au moins un décalage si vous utilisez ce mode. La composante omise vaut zéro. |
| `--target-latitude`, `--target-longitude` | Calculées à partir des décalages | Latitude et longitude de la cible dans KSP, en degrés. |
| `--target-altitude-m` | Altitude de la surface indiquée par kRPC | Altitude de la cible au-dessus du niveau de la mer, en mètres. S’applique au mode KSP. |
| `--landing-radius-m` | `15` | Écart horizontal maximal, en mètres, pour considérer l’atterrissage comme réussi sur la cible. |
| `--max-runtime-s` | `1000` | Durée maximale d’exécution, en secondes de jeu. |

### Connexion KSP, commandes et sorties

| Option | Valeur par défaut | Description |
| --- | --- | --- |
| `--address`, `--rpc-port` | `127.0.0.1`, `50000` | Adresse et port du serveur kRPC TCP/IP. |
| `--leg-offset-m` | Obligatoire dans KSP | Distance axiale entre le centre de masse et les pieds déployés, en mètres. |
| `--engine-tag` | Sélection automatique | Sélectionne les moteurs par étiquette de pièce dans KSP. |
| `--stage-auto-separate` | `on` | Autorise le déclenchement de l’étape suivante pour allumer les moteurs au décollage. Avec `off`, utilise les moteurs déjà activés ou directement rallumables. |
| `--draw-vectors` | Désactivée | Affiche la vitesse, l’orientation commandée et le point de chute prévu dans KSP. |
| `--record-trajectory`, `--no-record-trajectory` | Activée | Active ou désactive l’enregistrement dans le CSV de la position du centre de masse dans le repère solidaire de l’astre. |
| `--log` | À partir de `logs/take01.csv` | Les vols et les simulations prennent le numéro suivant le plus élevé dans `logs`. Un chemin explicite doit être inédit. Dans le lecteur hors ligne, « 选择 CSV » permet de choisir plusieurs journaux et de passer de l’un à l’autre. |

### Simulation hors ligne

| Option | Valeur par défaut | Description |
| --- | --- | --- |
| `--sim-height-m` | `0` en vol complet, `500` en atterrissage seul | Hauteur initiale au-dessus du sol, en mètres. |
| `--sim-speed-mps` | `0` en vol complet, `-50` en atterrissage seul | Vitesse verticale initiale, en m/s. Une valeur positive indique une montée. |
| `--sim-thrust-n` | `430000` | Poussée maximale du moteur, en newtons. |
| `--sim-fuel-kg` | `8000` | Masse initiale des ergols, en kilogrammes. |
| `--sim-dry-mass-kg` | `7000` | Masse à vide de la fusée, en kilogrammes. |

## Logique de vol

La machine à états choisit la phase de vol à partir de la télémétrie et des prévisions du guidage. Le tableau suit l’ordre habituel des phases. [Implémentation de la machine à états](landing/state_machine.py)

| Phase | Comportement |
| --- | --- |
| `prelaunch` | Vérifie le contact avec le sol, l’attitude et la poussée disponible. |
| `countdown` | Lance un compte à rebours de trois secondes de jeu lorsque l’attitude est stable, puis continue de vérifier les conditions de décollage. |
| `launch_ascent` | Monte à pleine poussée lorsque l’attitude le permet. Coupe la poussée quand l’apogée prévue atteint la cible ou quand la réserve d’ergols est atteinte. Rentre les jambes une fois les pieds à plus de 10 m du sol. |
| `terminal_coast` | Poursuit le vol à poussée nulle, calcule le point de chute prévu et surveille les ergols. |
| `correction_align` | Oriente la fusée avec le RCS si le point de chute prévu se situe hors du rayon cible et si les ergols permettent une correction. |
| `correction_burn` | Effectue une courte poussée de correction après l’alignement. La commande des gaz est limitée à 55 % et la phase dure au plus quatre secondes. |
| `ballistic_descent` | Descend à poussée nulle, redresse la fusée et actualise la marge de freinage. |
| `landing_burn` | Commence à freiner selon la distance de freinage estimée et la hauteur restante. Un PID de vitesse verticale règle la descente. Le contrôle de la position et de la vitesse horizontales réduit l’écart à la cible. Déploie les jambes dès que les pieds sont à 15 m ou moins au-dessus du plan cible. |
| `touchdown_shutdown` | Ramène les gaz à zéro au contact, arrête les moteurs qui le permettent et désengage le pilote automatique. |

Le guidage intègre la trajectoire sans poussée dans un repère non tournant, centré sur l’astre. Il tient compte de la rotation de l’astre et actualise la gravité et la densité de l’air selon l’altitude. Le contrôle utilise un repère local centré sur la cible, dont les composantes sont ordonnées **est, nord, haut**. Le modèle estime la traînée à partir d’une surface effective. Le calcul du freinage tient aussi compte de la poussée disponible, des délais de réponse et des ergols restants.

Pendant l’atterrissage, le module de commande donne la priorité au freinage vertical. La poussée restante, la hauteur au-dessus du plan cible et la pression dynamique limitent la poussée latérale. À basse altitude, si la fusée se trouve hors du rayon cible et dispose d’assez de poussée, d’ergols et de temps, la phase `landing_burn` vise une hauteur d’alignement d’environ **80 m**. Le programme dispose d’au plus **35 secondes** pour réduire l’écart latéral avant de reprendre la descente.

La boucle de position commande une vitesse vers la cible de `min(0,25 × d, v_max)` m/s. Pour une distance horizontale `d` et une hauteur des pieds `h` en mètres, `v_max = min(22, max(1, 0,15 × h))`. Une boucle PI suit cette vitesse. Avec le rayon par défaut, l’alignement est acquis à **4 m** ou moins et à une vitesse horizontale de **1,5 m/s** ou moins. Un délai dépassé ou une réserve insuffisante peuvent aussi y mettre fin.

En sortie d’alignement, le guidage limite l’accélération demandée vers le bas à la plus petite des valeurs **2,5 m/s²** et **30 % de la gravité locale**. La consigne et le terme anticipé rejoignent progressivement le profil de freinage. Le freinage garde la priorité si la marge est épuisée et que la vitesse de descente atteint ou dépasse celle du profil.

Le budget d’ergols repose sur les ressources accessibles aux moteurs principaux. kRPC lit les quantités disponibles. L’ergol qui s’épuisera en premier au rapport de mélange du moteur détermine la quantité utilisable. Avec plusieurs moteurs, le budget retient la valeur maximale mesurée pour un seul moteur afin d’éviter de compter plusieurs fois les réservoirs communs. Cette estimation est prudente pour les moteurs alimentés par des réservoirs indépendants.

Le contrôleur est conçu pour les vols balistiques à courte distance. Une apogée plus haute ou une cible plus éloignée exige davantage de marge pour freiner et corriger la trajectoire latérale. Lorsque la réserve est atteinte, la machine à états privilégie le freinage. Le CSV indique pourquoi le programme a coupé la poussée de montée avant l’apogée visée ou a sauté une correction.

## Feuille de route technique

Les versions v0.2.0 et v0.2.1 utilisent un PID. Les autres contrôleurs sont à l’étude.

| Version | Objectif | Validation |
| --- | --- | --- |
| **v0.2.0 · Atterrissage de précision** | Associer au PID vertical une correction du point de chute et une commande horizontale. | Atterrir sur le toit du VAB et enregistrer l’alignement et la descente finale. |
| **v0.2.1 · Approche progressive (actuelle)** | Assurer la continuité de la vitesse verticale, limiter l’accélération vers le bas et lisser le terme anticipé. | Comparer la durée des coupures de gaz, les vitesses au contact et l’écart à la cible. |
| **Prévu · Premier étage plus grand et LQR latéral** | Concevoir un premier étage capable d’emporter un futur étage supérieur. Régler et évaluer le PID sur ce véhicule, puis utiliser un régulateur linéaire quadratique (LQR) pour la position et la vitesse latérales en approche finale. Conserver le PID vertical et les limites des actionneurs pour la comparaison. | Comparer le temps de stabilisation, le dépassement et la poussée latérale demandée, sur le même véhicule et dans les mêmes scénarios. |
| **Prévu · MPC avec contraintes** | Utiliser une commande prédictive par modèle (MPC) pour coordonner la correction latérale et le freinage vertical sur un horizon glissant, avec des limites explicites de poussée disponible et d’inclinaison commandée. Revenir au contrôleur de référence si le solveur ne produit pas de commande utilisable à temps. | Tester les cas proches des limites et relever l’erreur de suivi, les violations de contraintes, le temps de calcul et les recours au contrôleur de repli. |
| **Prévu · Guidage inspiré de G-FOLD** | Planifier une trajectoire de référence pour la descente propulsée en cherchant à réduire la consommation d’ergols, puis la suivre avec une commande en boucle fermée. | Comparer la consommation et les résultats à l’atterrissage avec le même véhicule, le même état initial et la même commande de suivi. |

**Essais communs.** Dès les essais du nouvel étage, utiliser le même premier étage pour comparer les contrôleurs. Répéter les retours au pas de tir et les atterrissages sur le VAB à partir de conditions comparables. Relever l’écart à la cible, les vitesses verticale et horizontale au contact, la durée d’alignement, les variations de commande de poussée et la consommation d’ergols. Comparer séparément les résultats de la simulation hors ligne et de KSP.

**Mission à deux étages.** Développer et tester séparément la mise en orbite de l’étage supérieur. Lorsque celui-ci peut atteindre l’orbite cible de façon répétable et que la récupération du premier étage est reproductible, réunir la séparation, le transfert de commande et la récupération du premier étage dans une même mission KSP.

## Télémétrie et relecture

### Vecteurs dans le jeu

Avec `--draw-vectors`, la position et la vitesse sont actualisées à une fréquence cible de 60 Hz. La boucle de pilotage à 20 Hz fournit la direction et le point de chute. Le débit réel dépend de KSP et de kRPC.

| Couleur | Signification |
| --- | --- |
| Vert | Direction de la vitesse réelle. La longueur représente la distance parcourue en une seconde à la vitesse actuelle, avec un maximum de 250 m. |
| Bleu | Orientation commandée au pilote automatique. La ligne mesure 50 m. |
| Orange | Segment reliant la fusée au point de chute prévu sans poussée. Son extrémité est dessinée environ 1 m au-dessus du plan cible. |

L’interface efface les lignes créées pendant l’exécution lorsque le vol se termine.

![Vecteurs kRPC de vitesse, d’orientation commandée et de point de chute prévu au-dessus du VAB dans KSP](docs/images/vector.jpg)

*Vecteurs kRPC affichés pendant l’approche du VAB.*

### Principaux champs du CSV

| Champ | Signification |
| --- | --- |
| `ut_s`, `dt_s` | Temps universel de KSP et intervalle entre deux mesures successives, en secondes. |
| `phase`, `phase_reason`, `plan_status` | Phase active, motif de la décision de la machine à états et état du guidage. L’état du guidage pendant l’alignement à basse altitude est `align_above_target`. |
| `target_east_m`, `target_north_m` | Position horizontale réelle par rapport à la cible. La distance euclidienne à l’origine donne l’écart horizontal courant. |
| `target_leg_height_m`, `target_up_speed_mps` | Hauteur des pieds au-dessus du plan cible et vitesse verticale du centre de masse. Le sens positif est vers le haut. |
| `predicted_impact_east_m`, `predicted_impact_north_m` | Coordonnées est et nord du point de chute prévu sans poussée, par rapport à la cible. |
| `plan_braking_margin_m`, `plan_feasible` | Hauteur des pieds au-dessus du plan cible moins la distance de freinage estimée, et indication que la hauteur et les ergols disponibles suffisent au freinage estimé. |
| `main_propellant_mass_kg`, `available_resource_mass_kg` | Masse d’ergols utilisable par le moteur principal à son rapport de mélange, et masse totale des ressources à bord. |
| `actuator_throttle`, `actuator_horizontal_limited` | Commande des gaz comprise entre zéro et un, et indication d’une limitation de la poussée latérale. |
| `actuator_commanded_vertical_thrust_n`, `actuator_actual_vertical_thrust_n` | Poussée verticale commandée après limitation et poussée verticale mesurée. La mesure précède l’envoi de la commande inscrite sur la même ligne. |
| `body_position_x_m`, `body_position_y_m`, `body_position_z_m` | Position du centre de masse dans le repère solidaire de l’astre, utilisée pour la relecture 3D. |

Le terminal affiche deux résultats. Par défaut, un **atterrissage en douceur** exige une vitesse verticale d’au plus `2,5 m/s`, une vitesse horizontale d’au plus `2,0 m/s` et une inclinaison d’au plus `10°`. Un **atterrissage sur la cible** respecte la distance horizontale définie par `--landing-radius-m`. Le programme renvoie le code `0` si les deux conditions sont remplies, `2` si le vol se termine avec au moins une condition non remplie, et `1` si une erreur interrompt l’exécution.

### Générer une relecture HTML hors ligne

```powershell
uv run --locked -m landing.replay logs/return_to_pad.csv -o logs/return_to_pad.html
```

Sans `-o`, le rapport est écrit à côté du CSV, avec le même nom de base et l’extension `.html`. Le fichier intègre Plotly et s’ouvre hors ligne dans un navigateur. Déplacez le curseur temporel ou sélectionnez une mesure sur la trajectoire ou les courbes pour examiner ensemble la position, la phase de vol et la marge de freinage. Les anciens journaux ne contenant que l’altitude s’affichent sous forme de trajectoire verticale. Le fichier [`landing/replay.html`](landing/replay.html) est le modèle utilisé pour générer les rapports.

La présentation s’ouvre par défaut. Ajoutez `--analysis` pour ouvrir directement les courbes et la trajectoire 3D. Le bouton « 选择 CSV » charge plusieurs vols locaux. Le lecteur permet également de synchroniser une vidéo locale avec le journal et d’exporter le montage en MP4 dans un navigateur compatible.

![Relecture hors ligne avec trajectoire 3D, vitesse verticale, poussée et marge de freinage](docs/images/replay.jpg)

*Relecture du vol d’essai vers le VAB. Le curseur temporel synchronise la trajectoire 3D et les courbes de télémétrie.*

## Structure du code

```mermaid
flowchart TD
    Entry["__main__.py · Ligne de commande"] --> Runtime["runtime.py · Boucle de contrôle"]
    Backend["krpc_interface.py / simulator.py"] -->|Télémétrie| Runtime
    Runtime --> Guidance["guidance.py · Prévisions et guidage"]
    Guidance --> Model["model.py · Modèle physique"]
    Guidance --> State["state_machine.py · Choix de la phase"]
    State -->|Phase retenue| Runtime
    Runtime --> Controller["controller.py · Poussée demandée"]
    Controller --> Actuator["actuator.py · Limites et commandes"]
    Actuator -->|Gaz, attitude, jambes, RCS| Backend
    Runtime --> Recorder["recorder.py · Journal de vol"]
    Recorder --> CSV["CSV"]
    CSV --> Replay["replay.py + replay.html"]
```

| Fichier | Rôle |
| --- | --- |
| [`landing/__main__.py`](landing/__main__.py) | Valide les paramètres et sélectionne l’interface KSP ou le simulateur. |
| [`landing/runtime.py`](landing/runtime.py) | Coordonne les mesures, les prévisions, les changements de phase, les commandes et l’enregistrement. Résume le résultat au contact. |
| [`landing/types.py`](landing/types.py) | Définit les types communs pour la télémétrie, le guidage, les commandes, les retours d’exécution et les phases. |
| [`landing/model.py`](landing/model.py) | Gère les calculs vectoriels, les changements de repère, la gravité, la traînée et les estimations de la trajectoire sans poussée et de la distance de freinage. |
| [`landing/guidance.py`](landing/guidance.py) | Convertit les prévisions en vitesses cibles, en accélération anticipée de freinage et en budgets d’ergols. |
| [`landing/state_machine.py`](landing/state_machine.py) | Choisit la phase et décide quand corriger la trajectoire, s’aligner à basse altitude ou arrêter les moteurs. |
| [`landing/controller.py`](landing/controller.py) | Calcule la poussée nécessaire pendant la montée, les corrections et l’atterrissage. |
| [`landing/actuator.py`](landing/actuator.py) | Convertit la poussée demandée en consignes d’attitude et de gaz, et gère la séquence de lancement, les jambes et le RCS. |
| [`landing/krpc_interface.py`](landing/krpc_interface.py) | Lit la télémétrie et les ergols utilisables dans KSP, envoie les commandes et gère les vecteurs affichés. |
| [`landing/simulation/simulator.py`](landing/simulation/simulator.py) | Exécute la simulation hors ligne avec un terrain plat, une atmosphère simplifiée et un pas de temps fixe. |
| [`landing/recorder.py`](landing/recorder.py), [`landing/replay.py`](landing/replay.py) | Enregistrent les journaux CSV et génèrent les rapports de relecture interactifs. |
| [`tests/`](tests/) | Teste les vols hors ligne, le comportement de l’interface kRPC et les conversions de coordonnées de la relecture. |

## Dépannage

| Symptôme | Vérifications |
| --- | --- |
| Connexion kRPC refusée ou échec de la négociation | Chargez une sauvegarde, vérifiez que le serveur TCP/IP écoute et contrôlez `--address` et `--rpc-port`. Vérifiez la version du client Python dans [`requirements.txt`](requirements.txt) et assurez-vous que le module de jeu prend en charge le même protocole. |
| Aucun moteur détecté ou poussée insuffisante | Vérifiez le véhicule actif, les étiquettes des pièces, l’étape suivante de la séquence et le rapport poussée-poids. |
| Le journal affiche `landing_fuel_reserve` ou `skip_correction` | Comparez `main_propellant_mass_kg` à `landing_fuel_budget_kg` et vérifiez le point de chute prévu. Le premier motif indique que la réserve a été atteinte pendant la montée. Le second peut indiquer que le point prévu se trouve déjà dans le rayon cible, que les ergols sont insuffisants ou qu’aucune prévision n’est disponible. |
| Les gaz varient pendant l’atterrissage | Comparez `target_up_speed_mps`, `plan_target_vertical_speed_mps` et `actuator_throttle`. Le contrôleur ajuste les gaz en fonction de la vitesse de descente cible. |
| Télémétrie invalide ou temps de jeu arrêté | Vérifiez si le jeu est en pause, si l’accélération temporelle est active ou si le véhicule actif a changé. Consultez les champs CSV `error` et `invalid_reason`. |
| La relecture affiche une trajectoire verticale | Vérifiez que le CSV contient des positions 3D. Activez `--record-trajectory` pour les prochains vols dans KSP. |

## Développement et mise à jour des dépendances

```powershell
uv run --locked -m unittest discover -s tests -v
```

Le test facultatif d’export MP4 nécessite Chrome et génère son propre journal et sa propre vidéo.

```powershell
uv run --locked --with playwright --with imageio-ffmpeg tests/replay_export_smoke.py
```

Pour mettre à jour le client Python de kRPC, synchronisez la dépendance et vérifiez la version verrouillée.

```powershell
uv sync --upgrade-package krpc
uv tree --locked
uv export --locked --no-emit-project --no-header -o requirements.txt
```

Installez le module de jeu à partir de la version correspondante de kRPC. [Mise à jour des dépendances avec uv](https://docs.astral.sh/uv/concepts/projects/sync/#upgrading-locked-package-versions) · [Versions de kRPC](https://github.com/krpc/krpc/releases)

Lancez les commandes à la racine du dépôt pour regrouper les journaux et les relectures dans `logs/`. Conservez dans `landing/` les modèles, scripts, styles et dépendances de `vendor/` avec leurs licences.
