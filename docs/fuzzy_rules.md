# Fuzzy Rule Base — Documentation

## Design Philosophy

The rule base follows a **priority-based reactive strategy**:

1. **Critical zone (0–8 m):** Hard override — maximum evasion regardless of angle
2. **Close zone (10–55 m):** Moderate correction proportional to bearing
3. **Medium zone (45–85 m):** Minor adjustments, prefer goal-seeking
4. **Far zone (75–100 m):** Pure goal-seeking, FIS inactive

## Full Rule Table

| # | DistanciaObstaculo | AnguloRelativo   | CambioDireccion | Rationale                          |
|---|--------------------|------------------|-----------------|------------------------------------|
| 1 | Crítico            | IzquierdaLejana  | GiroIzqFuerte   | Hard left — obstacle far left      |
| 2 | Crítico            | IzquierdaCercana | GiroIzqFuerte   | Hard left — obstacle near left     |
| 3 | Crítico            | Frontal          | GiroDerFuerte   | Default right on head-on collision |
| 4 | Crítico            | DerechaCercana   | GiroDerFuerte   | Hard right — obstacle near right   |
| 5 | Crítico            | DerechaLejana    | GiroDerFuerte   | Hard right — obstacle far right    |
| 6 | Cercano            | IzquierdaLejana  | GiroIzqSuave    | Gentle left correction             |
| 7 | Cercano            | IzquierdaCercana | GiroIzqSuave    | Gentle left correction             |
| 8 | Cercano            | Frontal          | GiroDerSuave    | Gentle right on approach           |
| 9 | Cercano            | DerechaCercana   | GiroDerSuave    | Gentle right correction            |
|10 | Cercano            | DerechaLejana    | GiroDerSuave    | Gentle right correction            |
|11 | Medio              | IzquierdaLejana  | Mantener        | Far enough — hold course           |
|12 | Medio              | IzquierdaCercana | GiroIzqSuave    | Slight precautionary left          |
|13 | Medio              | Frontal          | Mantener        | Hold course                        |
|14 | Medio              | DerechaCercana   | GiroDerSuave    | Slight precautionary right         |
|15 | Medio              | DerechaLejana    | Mantener        | Far enough — hold course           |
|16 | Lejano             | (don't care)     | Mantener        | Free navigation zone               |

## Operator
All rules use **AND (min)** as the conjunction operator.  
Defuzzification method: **Centroid** (center of gravity).

## Tuning Notes
- Rules 3 and 8 default to right-side evasion on frontal approach.  
  This can be changed to left-side by swapping output MF indices 5→1 and 4→2.
- Rule 16 uses `AnguloRelativo = 0` (don't care) implemented as a single-input rule.
