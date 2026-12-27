# vlm_bt versus vlm_only

14 of 14 planned episodes finished. Seed 2, model claude-opus-5-6, vlm_only actions per VLM call: 1.
Values are mean (min-max). Total = motion (simulated s) + VLM (wall s) + motion planning (wall s). Cost is the list price printed by the CLI, not an amount billed.

Groups are small (see Episodes); differences between them are descriptive, not statistically tested.

## Per policy

| Group | Episodes | All 4 in box | Cubes in box | Total s | Motion s (sim) | VLM s (wall) | Motion planning s (wall) | VLM calls | Listed cost USD |
|---|---|---|---|---|---|---|---|---|---|
| vlm_bt | 7 | 7/7 | 28/28 | 42.4 (34.2-59.2) | 25.1 (24.2-26.5) | 17.0 (9.2-32.4) | 0.3 (0.2-0.4) | 2.3 (2.0-3.0) | 0.086 (0.052-0.160) |
| vlm_only | 7 | 7/7 | 28/28 | 120.9 (114.6-128.7) | 20.5 (19.7-22.0) | 99.9 (94.3-107.3) | 0.5 (0.3-0.8) | 26.0 (26.0-26.0) | 0.798 (0.770-0.831) |

## First runs versus later runs

A and C are the first runs at a box position, B and D the later ones. vlm_only has no memory between runs, so its rows show the scene-to-scene spread only.

| Group | Episodes | All 4 in box | Cubes in box | Total s | Motion s (sim) | VLM s (wall) | Motion planning s (wall) | VLM calls | Listed cost USD |
|---|---|---|---|---|---|---|---|---|---|
| vlm_bt, first (A, C) | 2 | 2/2 | 8/8 | 56.1 (53.0-59.2) | 25.8 (25.2-26.5) | 29.9 (27.4-32.4) | 0.4 (0.4-0.4) | 3.0 (3.0-3.0) | 0.155 (0.151-0.160) |
| vlm_bt, later (B, D) | 5 | 5/5 | 20/20 | 36.9 (34.2-39.6) | 24.8 (24.2-25.5) | 11.8 (9.2-14.8) | 0.3 (0.2-0.4) | 2.0 (2.0-2.0) | 0.059 (0.052-0.068) |
| vlm_only, first (A, C) | 2 | 2/2 | 8/8 | 119.1 (114.6-123.5) | 20.2 (20.0-20.4) | 98.5 (94.3-102.7) | 0.3 (0.3-0.4) | 26.0 (26.0-26.0) | 0.792 (0.791-0.793) |
| vlm_only, later (B, D) | 5 | 5/5 | 20/20 | 121.6 (117.1-128.7) | 20.6 (19.7-22.0) | 100.5 (95.5-107.3) | 0.5 (0.3-0.8) | 26.0 (26.0-26.0) | 0.800 (0.770-0.831) |

## Per phase

| Group | Episodes | All 4 in box | Cubes in box | Total s | Motion s (sim) | VLM s (wall) | Motion planning s (wall) | VLM calls | Listed cost USD |
|---|---|---|---|---|---|---|---|---|---|
| A vlm_bt | 1 | 1/1 | 4/4 | 59.2 | 26.5 | 32.4 | 0.4 | 3.0 | 0.160 |
| A vlm_only | 1 | 1/1 | 4/4 | 114.6 | 20.0 | 94.3 | 0.3 | 26.0 | 0.793 |
| B vlm_bt | 3 | 3/3 | 12/12 | 36.8 (34.2-39.6) | 24.7 (24.6-24.8) | 11.9 (9.2-14.8) | 0.3 (0.2-0.3) | 2.0 (2.0-2.0) | 0.056 (0.052-0.058) |
| B vlm_only | 3 | 3/3 | 12/12 | 121.8 (118.3-128.7) | 21.1 (20.3-22.0) | 100.2 (95.5-107.3) | 0.5 (0.3-0.8) | 26.0 (26.0-26.0) | 0.793 (0.770-0.807) |
| C vlm_bt | 1 | 1/1 | 4/4 | 53.0 | 25.2 | 27.4 | 0.4 | 3.0 | 0.151 |
| C vlm_only | 1 | 1/1 | 4/4 | 123.5 | 20.4 | 102.7 | 0.4 | 26.0 | 0.791 |
| D vlm_bt | 2 | 2/2 | 8/8 | 37.0 (35.4-38.6) | 24.9 (24.2-25.5) | 11.7 (10.7-12.7) | 0.4 (0.4-0.4) | 2.0 (2.0-2.0) | 0.063 (0.058-0.068) |
| D vlm_only | 2 | 2/2 | 8/8 | 121.4 (117.1-125.7) | 20.0 (19.7-20.3) | 101.0 (97.0-104.9) | 0.5 (0.5-0.6) | 26.0 (26.0-26.0) | 0.812 (0.794-0.831) |

## vlm_bt: the drop segment, planned versus replayed

One row counts single drops, not episodes. A drop is the motion from the carry pose to the box and back.

| Drop | Successful | Total s | Motion s (sim) | Planning s (wall) | Failures |
|---|---|---|---|---|---|
| planned | 2 | 2.00 (1.98-2.03) | 1.94 (1.94-1.95) | 0.06 (0.04-0.08) | none |
| replayed | 26 | 1.99 (1.97-2.03) | 1.99 (1.97-2.03) | 0.00 (0.00-0.00) | no_recording x2 |

## vlm_bt: tree and recording use

| Episode | New environment | Why | Tree tries | Planning calls s | Looks | Drops planned | Drops replayed |
|---|---|---|---|---|---|---|---|
| s00_A_vlm_bt | yes | no environment stored yet | 1 | 18.4 | 2 | 1 | 3 |
| s01_B_vlm_bt | no | - | - | - | 2 | 0 | 4 |
| s02_B_vlm_bt | no | - | - | - | 2 | 0 | 4 |
| s03_B_vlm_bt | no | - | - | - | 2 | 0 | 4 |
| s04_C_vlm_bt | yes | box moved 72 mm | 1 | 17.2 | 2 | 1 | 3 |
| s05_D_vlm_bt | no | - | - | - | 2 | 0 | 4 |
| s06_D_vlm_bt | no | - | - | - | 2 | 0 | 4 |

## Every episode

| Episode | In box | Policy said done | Total s | VLM calls | VLM retries | Skill failures | Failure |
|---|---|---|---|---|---|---|---|
| s00_A_vlm_bt | 4/4 | yes | 59.2 | 3 | 0 | no_recording x1 | - |
| s00_A_vlm_only | 4/4 | yes | 114.6 | 26 | 0 | none | - |
| s01_B_vlm_bt | 4/4 | yes | 36.7 | 2 | 0 | none | - |
| s01_B_vlm_only | 4/4 | yes | 118.3 | 26 | 0 | none | - |
| s02_B_vlm_bt | 4/4 | yes | 34.2 | 2 | 0 | none | - |
| s02_B_vlm_only | 4/4 | yes | 118.3 | 26 | 0 | none | - |
| s03_B_vlm_bt | 4/4 | yes | 39.6 | 2 | 0 | none | - |
| s03_B_vlm_only | 4/4 | yes | 128.7 | 26 | 0 | none | - |
| s04_C_vlm_bt | 4/4 | yes | 53.0 | 3 | 0 | no_recording x1 | - |
| s04_C_vlm_only | 4/4 | yes | 123.5 | 26 | 0 | none | - |
| s05_D_vlm_bt | 4/4 | yes | 38.6 | 2 | 0 | none | - |
| s05_D_vlm_only | 4/4 | yes | 125.7 | 26 | 0 | none | - |
| s06_D_vlm_bt | 4/4 | yes | 35.4 | 2 | 0 | none | - |
| s06_D_vlm_only | 4/4 | yes | 117.1 | 26 | 0 | none | - |

Attempts that broke off for infrastructure reasons and were run again (not counted above): 2.
- s05_D_vlm_only.infra1: success: You've hit your 5-hour limit · resets 11:20pm (UTC)
- s05_D_vlm_only.infra2: success: You've hit your 5-hour limit · resets 11:20pm (UTC)

![Time per episode](time.png)

![VLM calls and cost](vlm.png)
