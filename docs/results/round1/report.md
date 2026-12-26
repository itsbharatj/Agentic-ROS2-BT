# vlm_bt versus vlm_only

14 of 14 planned episodes finished. Seed 1, model claude-opus-5-6, vlm_only actions per VLM call: 1.
Values are mean (min-max). Total = motion (simulated s) + VLM (wall s) + motion planning (wall s). Cost is the list price printed by the CLI, not an amount billed.

Groups are small (see Episodes); differences between them are descriptive, not statistically tested.

## Per policy

| Group | Episodes | All 4 in box | Cubes in box | Total s | Motion s (sim) | VLM s (wall) | Motion planning s (wall) | VLM calls | Listed cost USD |
|---|---|---|---|---|---|---|---|---|---|
| vlm_bt | 7 | 6/7 | 27/28 | 50.9 (36.1-92.5) | 24.7 (24.2-25.4) | 25.8 (11.7-67.4) | 0.4 (0.3-1.0) | 3.0 (2.0-7.0) | 0.114 (0.060-0.248) |
| vlm_only | 7 | 7/7 | 28/28 | 126.8 (115.1-134.3) | 20.8 (19.7-21.4) | 105.6 (94.3-113.0) | 0.4 (0.3-0.5) | 26.1 (26.0-27.0) | 0.807 (0.788-0.836) |

## First runs versus later runs

A and C are the first runs at a box position, B and D the later ones. vlm_only has no memory between runs, so its rows show the scene-to-scene spread only.

| Group | Episodes | All 4 in box | Cubes in box | Total s | Motion s (sim) | VLM s (wall) | Motion planning s (wall) | VLM calls | Listed cost USD |
|---|---|---|---|---|---|---|---|---|---|
| vlm_bt, first (A, C) | 2 | 1/2 | 7/8 | 79.1 (65.6-92.5) | 24.8 (24.2-25.4) | 53.6 (39.9-67.4) | 0.7 (0.3-1.0) | 5.0 (3.0-7.0) | 0.205 (0.163-0.248) |
| vlm_bt, later (B, D) | 5 | 5/5 | 20/20 | 39.6 (36.1-46.9) | 24.7 (24.2-25.1) | 14.6 (11.7-22.1) | 0.3 (0.3-0.3) | 2.2 (2.0-3.0) | 0.077 (0.060-0.141) |
| vlm_only, first (A, C) | 2 | 2/2 | 8/8 | 128.4 (122.5-134.3) | 21.1 (20.9-21.4) | 106.9 (100.9-113.0) | 0.4 (0.3-0.4) | 26.0 (26.0-26.0) | 0.806 (0.801-0.811) |
| vlm_only, later (B, D) | 5 | 5/5 | 20/20 | 126.1 (115.1-132.4) | 20.7 (19.7-21.4) | 105.1 (94.3-111.2) | 0.4 (0.3-0.5) | 26.2 (26.0-27.0) | 0.807 (0.788-0.836) |

## Per phase

| Group | Episodes | All 4 in box | Cubes in box | Total s | Motion s (sim) | VLM s (wall) | Motion planning s (wall) | VLM calls | Listed cost USD |
|---|---|---|---|---|---|---|---|---|---|
| A vlm_bt | 1 | 1/1 | 4/4 | 65.6 | 25.4 | 39.9 | 0.3 | 3.0 | 0.163 |
| A vlm_only | 1 | 1/1 | 4/4 | 122.5 | 21.4 | 100.9 | 0.3 | 26.0 | 0.811 |
| B vlm_bt | 3 | 3/3 | 12/12 | 37.9 (36.1-40.1) | 24.7 (24.2-25.1) | 12.9 (11.7-14.8) | 0.3 (0.3-0.3) | 2.0 (2.0-2.0) | 0.061 (0.060-0.065) |
| B vlm_only | 3 | 3/3 | 12/12 | 124.1 (115.1-130.7) | 21.0 (20.4-21.4) | 102.8 (94.3-108.8) | 0.4 (0.3-0.4) | 26.0 (26.0-26.0) | 0.801 (0.788-0.815) |
| C vlm_bt | 1 | 0/1 | 3/4 | 92.5 | 24.2 | 67.4 | 1.0 | 7.0 | 0.248 |
| C vlm_only | 1 | 1/1 | 4/4 | 134.3 | 20.9 | 113.0 | 0.4 | 26.0 | 0.801 |
| D vlm_bt | 2 | 2/2 | 8/8 | 42.2 (37.6-46.9) | 24.7 (24.4-24.9) | 17.3 (12.4-22.1) | 0.3 (0.3-0.3) | 2.5 (2.0-3.0) | 0.101 (0.060-0.141) |
| D vlm_only | 2 | 2/2 | 8/8 | 129.2 (125.9-132.4) | 20.2 (19.7-20.7) | 108.6 (105.9-111.2) | 0.4 (0.3-0.5) | 26.5 (26.0-27.0) | 0.817 (0.798-0.836) |

## vlm_bt: the drop segment, planned versus replayed

One row counts single drops, not episodes. A drop is the motion from the carry pose to the box and back.

| Drop | Successful | Total s | Motion s (sim) | Planning s (wall) | Failures |
|---|---|---|---|---|---|
| planned | 3 | 1.99 (1.97-2.00) | 1.95 (1.94-1.97) | 0.04 (0.03-0.05) | none |
| replayed | 24 | 2.00 (1.99-2.02) | 2.00 (1.99-2.02) | 0.00 (0.00-0.00) | no_recording x3 |

## vlm_bt: tree and recording use

| Episode | New environment | Why | Tree tries | Planning calls s | Looks | Drops planned | Drops replayed |
|---|---|---|---|---|---|---|---|
| s00_A_vlm_bt | yes | no environment stored yet | 1 | 20.8 | 2 | 1 | 3 |
| s01_B_vlm_bt | no | - | - | - | 2 | 0 | 4 |
| s02_B_vlm_bt | no | - | - | - | 2 | 0 | 4 |
| s03_B_vlm_bt | no | - | - | - | 2 | 0 | 4 |
| s04_C_vlm_bt | yes | box moved 73 mm | 1 | 16.0 | 6 | 1 | 2 |
| s05_D_vlm_bt | yes | no environment stored yet | 1 | 14.9 | 2 | 1 | 3 |
| s06_D_vlm_bt | no | - | - | - | 2 | 0 | 4 |

## Every episode

| Episode | In box | Policy said done | Total s | VLM calls | VLM retries | Skill failures | Failure |
|---|---|---|---|---|---|---|---|
| s00_A_vlm_bt | 4/4 | yes | 65.6 | 3 | 0 | no_recording x1 | - |
| s00_A_vlm_only | 4/4 | yes | 122.5 | 26 | 0 | none | - |
| s01_B_vlm_bt | 4/4 | yes | 37.3 | 2 | 0 | none | - |
| s01_B_vlm_only | 4/4 | yes | 130.7 | 26 | 0 | none | - |
| s02_B_vlm_bt | 4/4 | yes | 36.1 | 2 | 0 | none | - |
| s02_B_vlm_only | 4/4 | yes | 115.1 | 26 | 0 | none | - |
| s03_B_vlm_bt | 4/4 | yes | 40.1 | 2 | 0 | none | - |
| s03_B_vlm_only | 4/4 | yes | 126.5 | 26 | 0 | none | - |
| s04_C_vlm_bt | 3/4 | no | 92.5 | 7 | 0 | aborted x2, no_recording x1, no_plan x10 | no_plan |
| s04_C_vlm_only | 4/4 | yes | 134.3 | 26 | 0 | none | - |
| s05_D_vlm_bt | 4/4 | yes | 46.9 | 3 | 0 | no_recording x1 | - |
| s05_D_vlm_only | 4/4 | yes | 132.4 | 27 | 0 | no_plan x1 | - |
| s06_D_vlm_bt | 4/4 | yes | 37.6 | 2 | 0 | none | - |
| s06_D_vlm_only | 4/4 | yes | 125.9 | 26 | 0 | none | - |

Attempts that broke off for infrastructure reasons and were run again (not counted above): 0.

![Time per episode](time.png)

![VLM calls and cost](vlm.png)
