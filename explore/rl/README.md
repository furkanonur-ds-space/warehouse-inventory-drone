# Learned exploration, second round

The drone starts with an empty map and has to find every rack face. A policy
picks where to go next. Everything else (flying, safety stops, deciding that
the rack layout is complete) is shared by all methods and is not learned.

| File | What it does |
|---|---|
| `ucus.py` | one exploration flight in PyBullet, the choice comes from outside |
| `ozellik.py` | the 22 features of an option, and the shared explorer |
| `yapi.py` | tests from the drone's own map whether the rack layout is complete |
| `parca.py` | travel time estimate and arrival look |
| `hizli.py`, `hizli_adim.py`, `isin.c` | faster range sensor and controller, C is built on first use |
| `egit.py` | PPO training with checkpoints, audits and early stop |
| `guclu.py` | the hand written formula, the strongest simple rival |
| `secim_test.py`, `son_kars.py` | checkpoint selection and the final comparison |
| `gz_kesif.py` | the same decisions flown in Gazebo through `../fly.py` |
| `policies/` | the three trained policies (seeds 0, 1, 2) |
| `results/` | every flight of the final comparison, and the training logs |

Names and comments inside the code are in Turkish.

## Reward

`R` is a rough normal exploration time for the warehouse.

- Every decision: `-(seconds it took) / R`
- A fall: `-1`
- Each rack face seen less than 95 %: `-1`
- For each face, `-10 x (0.98 - share seen)` when that is above zero

A face skipped completely therefore costs about 10.8, eleven normal flights.
Gamma is 1, so every second counts the same. The network starts as the simple
rule (lowest travel time) and learns a correction to it. Only the critic, which
is not used in flight, sees the true map.

## Results

PyBullet, 60 warehouses not used in training, 3 flights each. Change in
exploration time, geometric mean per warehouse. A fallen or incomplete flight
counts as 1500 s.

| | against the simple rule | against the formula |
|---|---|---|
| Formula | -29.8 % [-34.4, -24.9] | |
| Policy, three seeds | -37.9, -37.1, -37.2 % | -10.8 % [-14.0, -7.5] |

The rule fell in 1 of 180 flights. The formula and the policies did not fall
and missed no face.

Gazebo, project warehouse, 5 flights each, policy seed 0: policy 416 s, formula
480 s, rule 602 s. All 15 flights found 8 of 8 faces. Five flights do not prove
the difference between policy and formula.

An earlier Gazebo round, one flight each, gave policy 808 s, rule 692 s and
formula 501 s. It showed a fault in the shared code: after a stop in a narrow
aisle the last missing piece was hidden as "given up". The fix is in
`look_for_frontiers` in `ozellik.py`. The policies were not trained again.

## Limits

All warehouses come from one generator with straight parallel racks. The formula
weights were picked by hand. The completeness test assumes a rack depth of 1.1 m
and aisles of at least 0.5 m. Nothing here has flown on a real drone.

## Use

    python3 explore/rl/egit.py OUT_DIR            # train, resumes from OUT_DIR
    CIK=out.json S0=60000000 NT=3 python3 explore/rl/son_kars.py B   # compare
    python3 explore/rl/gz_kesif.py --rule explore/rl/policies/seed0.pt --out DIR
