# Hydrogen Fuel-Cell Vehicle Control Unit (VCU): Simulation and Validation

**English summary.** A C++17 simulation of the Vehicle Control Unit of a vehicle converted from diesel to a hydrogen fuel cell + battery powertrain. The VCU talks over a simulated CAN bus to a BMS, a fuel-cell controller, a DC/DC converter and an inverter. It runs the start-up sequence (precharge, then the main contactor, then the fuel cell), energy management between the fuel cell and the battery, torque arbitration with power limits, and diagnostics with three levels of reaction: torque derating, limp mode on the battery, and a latched safe state. **22 automated tests** run with CTest. Builds use `-Wall -Wextra -Wpedantic -Wconversion -Wshadow -Werror`, and there are no external dependencies. Everything is simulated in software: no CAN hardware, vehicle or hydrogen system is involved, and all parameters are illustrative.

```bash
cmake -S . -B build && cmake --build build && ctest --test-dir build --output-on-failure
./build/vcu_sim results            # 11 scenarios -> results/summary.csv + traces
python scripts/plot_results.py results
```

**Measured results** (from `results/summary.csv`; synthetic 21.8 km cycle, 2.5 t vehicle):

| | Power follower | Thermostat |
|---|---|---|
| H2, corrected for the battery charge change | **1.57 kg/100 km** | **1.42 kg/100 km** (−9.8 %) |
| Average fuel-cell system efficiency | 49.9 % | 55.5 % |
| SOC range over the cycle | 59.0 – 60.8 % | 49.1 – 60.0 % |
| Battery energy throughput | 4.46 kWh | 6.02 kWh (+35 %) |

| Fault injected | VCU reaction | Measured |
|---|---|---|
| BMS stops transmitting at 200 s | SAFE_STATE (DTC U0111) | entered at 200.21 s, under the 0.3 s timeout |
| BMS rolling counter frozen at 150 s | SAFE_STATE (U0401) | 0.30 s after the fault |
| Precharge circuit open | SAFE_STATE (P0A0A), main contactor never closed | at 2.0 s |
| Accelerator pedal at 180 % (impossible value) | 2,001 frames rejected (U0400), then SAFE_STATE on timeout (U0100) | torque 0 after 50 ms; the invalid value never reached torque |
| Fuel-cell internal fault at 300 s | LIMP (P1F01): fuel cell off, torque limited to 40 % | trip completed on the battery (21.8 km, SOC 60 → 25 %) |
| Battery cooling failure | derating to 50 % at 50 °C (P0A7E), SAFE_STATE at 60 °C (P0A7F) | 545 s / 740 s |

The detailed documentation below is in French.

---

## Calculateur de véhicule (VCU) pour une chaîne de traction pile à combustible + batterie

**C++17 · bus CAN simulé · CMake · CTest · 22 tests automatisés**

Projet personnel de simulation d'un calculateur de supervision (VCU) pour un véhicule diesel converti en motorisation électrique hybride : pile à combustible à hydrogène + batterie. Le VCU coordonne les composants par le bus CAN, gère les flux d'énergie entre la pile et la batterie et supervise les conditions de fonctionnement.

> **Périmètre :** simulateur logiciel autonome. Aucune interface CAN, aucun véhicule, aucun système hydrogène réel. Les paramètres (masse, batterie, pile, rendements) sont **illustratifs** et non validés. Ne pas utiliser pour piloter un équipement réel.

## 1. Architecture

```text
 Conducteur (PI)                      Bus CAN virtuel (FIFO, 10 ms)
 0x100 pédales/clé ──►┐        ┌──────────────────────────────────────┐
                      ├──────► │  VCU : validation des trames          │
 BMS        0x200/201 ┤        │        machine d'états               │
 Pile (FC)  0x210 ────┤        │        gestion d'énergie (EMS)       │
 DC/DC      0x220 ────┤        │        arbitrage du couple           │
 Onduleur   0x230 ────┘        │        diagnostic + DTC              │
                               └──────────────┬───────────────────────┘
                     0x300 FC · 0x301 DC/DC · 0x310 onduleur · 0x320 contacteurs
                                              ▼
                 Modèles : batterie 96 cellules, pile + H2, DC/DC, moteur, véhicule
```

| Module | Rôle |
|---|---|
| `can.hpp / can.cpp` | Trames CAN, protocole de démonstration, encodage et décodage avec contrôle d'ID, de DLC et de plages physiques |
| `vcu.hpp / vcu.cpp` | Machine d'états, compteurs de vie, temporisations, EMS, arbitrage du couple, codes défaut |
| `plant.hpp / plant.cpp` | Modèles simplifiés : batterie (OCV, résistance interne, thermique), pile (démarrage, rampe, rendement, H2), DC/DC, onduleur/moteur, dynamique longitudinale, conducteur |
| `sim.hpp / sim.cpp` | Boucle fermée à 10 ms, cycle de conduite synthétique, métriques |
| `scenarios.hpp` | 11 scénarios nominaux et de défaut |
| `tests/test_main.cpp` | 22 tests sans dépendance externe |

## 2. Messages CAN (protocole défini pour ce projet)

| ID | Émetteur | Période | Contenu |
|---|---|---:|---|
| `0x100` | Pédalier | 10 ms | accélérateur %, frein %, clé, rapport |
| `0x200` | BMS | 100 ms | tension, courant, SOC, température, défauts |
| `0x201` | BMS | 100 ms | limites de puissance en décharge et en charge |
| `0x210` | Pile | 100 ms | état (OFF/STARTING/RUNNING/SHUTDOWN/FAULT), puissance, température, pression H2 |
| `0x220` | DC/DC | 50 ms | puissance transférée |
| `0x230` | Onduleur | 10 ms | régime, couple, tension du bus continu |
| `0x300–0x320` | VCU | 10 ms | consignes pile, DC/DC, couple, contacteurs |

Chaque trame porte un compteur de vie sur 4 bits. Le VCU rejette les trames étendues, les DLC incorrects, les ID inconnus et les valeurs hors plage. Un compteur figé ou sauté ne rafraîchit pas la donnée. Temporisation = 3 périodes manquées.

## 3. Machine d'états

```text
OFF ─clé ON, BMS + onduleur présents─► PRECHARGE ─bus continu ≥ 95 % Vpack─► CLOSE_MAIN ─100 ms─► READY
                                         │ > 2 s                                              │      │
                                         ▼                                                    ▼      ▼
                                     SAFE_STATE ◄──── défaut critique ──────────────────── LIMP  SHUTDOWN ─pile OFF─► OFF
                                         └──── cycle de clé ────► OFF
```

| Niveau de réaction | Déclencheurs | Action |
|---|---|---|
| Restriction | température batterie > 50 °C (P0A7E) ; accélérateur + frein (C0001) | couple limité à 50 % ; couple moteur annulé, le frein prime |
| Mode dégradé (LIMP) | défaut pile (P1F01), perte de la pile ou du DC/DC (U0120, U0121), pression H2 basse (P1F03), démarrage pile trop long (P1F02) | pile arrêtée, conduite sur batterie, couple limité à 40 % |
| État sûr (SAFE_STATE) | perte BMS, onduleur ou pédalier (U0111, U0115, U0100), compteur BMS figé (U0401), défaut batterie critique (P0A7F), tension cellule (P0A80), échec de précharge (P0A0A) | couple 0, onduleur désactivé, pile et DC/DC arrêtés, contacteurs ouverts ; verrouillé jusqu'au cycle de clé |

Séquence d'arrêt : couple ramené à 0 → arrêt de la pile (purge 4 s) → ouverture des contacteurs → OFF. Les contacteurs restent fermés tant que la pile n'est pas arrêtée (vérifié par test).

## 4. Gestion de l'énergie

Deux stratégies comparées sur le même cycle :

- **Suiveur de puissance** : la pile suit la demande filtrée (constante de 20 s), corrigée vers un SOC cible de 60 % (150 kW par unité de SOC), entre 3 et 30 kW, rampe montante limitée à 3 kW/s.
- **Thermostat** : la pile fonctionne à 12 kW (près de son meilleur rendement) quand le SOC passe sous 50 %, et s'arrête au-dessus de 70 %.

Le couple est aussi limité par les limites de puissance du BMS : en décharge, limite BMS + puissance pile − auxiliaires ; en récupération, limite de charge − puissance pile + auxiliaires.

**Résultat.** À SOC corrigé, le thermostat consomme 9,8 % d'hydrogène en moins, car la pile reste près de son meilleur rendement (55,5 % contre 49,9 %). En contrepartie, le SOC varie sur 11 points au lieu de 2, et la batterie échange 35 % d'énergie en plus, ce qui la fait vieillir plus vite. Le choix dépend donc du coût relatif de l'hydrogène et de l'usure de la batterie.

La correction de SOC convertit l'écart d'énergie batterie en hydrogène, au rendement moyen de la pile observé pendant l'essai (correction au premier ordre).

## 5. Tests (`ctest`)

| Groupe | Tests |
|---|---|
| Codec CAN | aller-retour encodage/décodage ; rejet ID étendu, DLC, ID inconnu ; rejet hors plage |
| Démarrage et arrêt | ordre précharge → contacteur principal → READY → pile ; contacteurs fermés jusqu'à l'arrêt de la pile ; échec de précharge |
| Communication | perte BMS → état sûr < 0,4 s ; état sûr verrouillé ; levée par cycle de clé ; compteur figé ; pédale hors plage jamais appliquée |
| Couple | annulation par le frein ; restriction à 50 % sous pédale pleine (et 250 Nm sans restriction) ; récupération bornée par la limite de charge |
| Pile | mode dégradé sur défaut ; H2 bas ; rampe de puissance respectée |
| Énergie | SOC entretenu (suiveur) ; SOC dans la bande (thermostat) ; suivi de vitesse < 3 km/h RMS |

Trois mutations volontaires (suppression de la restriction thermique, de l'annulation par le frein, de la détection de perte BMS) font échouer les tests correspondants.

## 6. Limites

- Modèles simplifiés : OCV linéaire, résistance unique, thermique à un nœud, rendement de pile illustratif, pas de dynamique électrochimique, pas d'équilibrage ni de vieillissement.
- Cycle de conduite synthétique (urbain + périurbain), pas un cycle normalisé (WLTP).
- Bus CAN idéal : pas d'arbitrage de priorité, de charge de bus ni de trames d'erreur.
- Les stratégies EMS ne sont pas optimisées (pas d'ECMS, ni de programmation dynamique).
- Aucune conformité revendiquée (ISO 26262, ISO 23273, AUTOSAR). Les codes défaut sont propres au projet.

## 7. Pistes

Implémentation de l'EMS sur cible (STM32 ou ESP32 avec contrôleur CAN réel), comparaison avec un ECMS, cycle WLTP, modèle de pile polarisation + auxiliaires, essais HIL.
