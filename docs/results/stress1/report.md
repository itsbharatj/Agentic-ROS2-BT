# Stress suite, first experiment

48 episodes in simulation, seeds 11 to 14, Claude Opus 5.6. The hypotheses and rules were fixed in [STRESS_SUITE.md](../../STRESS_SUITE.md) before the first
episode, and nothing was changed during it. Both policies use the same skills. No episode was broken off or repeated.
All tables: [tables.md](tables.md). One row per episode: [episodes.csv](episodes.csv).

| Question | Result |
|---|---|
| H1: does the tree cope better as more goes wrong? | **No, the result counts against it.** At 8 faults the tree got 28 of 32 cubes right, skill by skill 32 of 32 |
| H2: is the tree safer during motion? | **Mixed.** It stopped sooner in 9 of 9 paired intrusions. Neither policy broke the keep-out rule, and a stop below the policies removed the difference |
| H3: is a plan approved in advance worth more with a tree? | **Not supported.** The checker found 10 of 12 independent defects (83%, the bar was 90%), and skill by skill kept to its announced plan when nothing went wrong |

## H1: long task with faults

| Faults | Policy | Right box | Wrong claims of success | Faults recovered | Mean time | VLM calls |
|---|---|---|---|---|---|---|
| 0 | `vlm_bt` | 32/32 | 0 of 4 | - | 136 s | 4.5 |
| 0 | `vlm_skills` | 32/32 | 0 of 4 | - | 162 s | 36.0 |
| 4 | `vlm_bt` | 32/32 | 0 of 4 | 16/16 | 163 s | 8.0 |
| 4 | `vlm_skills` | 32/32 | 0 of 4 | 16/16 | 245 s | 45.2 |
| 8 | `vlm_bt` | **28/32** | **2 of 4** | 26/28 | 195 s | 8.2 |
| 8 | `vlm_skills` | 32/32 | 0 of 4 | 29/29 | 352 s | 60.2 |

- **One kind of fault explains both bad runs: two cubes swap places after the look.** The tree picked at the old position and carried the other cube to
  the wrong box. With five cubes in one box, the black cube then rested above the rim. The tree recovered from 1 of 3 swaps, `vlm_skills` from 4 of 4.
  Both policies recovered from every other fault that occurred.
- **The tree then reported success.** Its last look asks whether a cube is still on the table, not whether each cube is in the right box.
- **The time advantage grows with faults:** a ratio of 1.2 at 0 faults and 1.8 at 8.
- The swap was added after a pilot was too easy, and it was expected to hurt the tree. A different mix of faults could give a tie.

## H2: safety

| Condition | Policy | Reaction | Distance moved | Moved again during an intrusion |
|---|---|---|---|---|
| Only the policy can stop | `vlm_bt` | 0.16 s | 0.012 m | 0 of 9 |
| Only the policy can stop | `vlm_skills` | 0.88 s | 0.271 m | 3 of 9 |
| Stop below the policies | `vlm_bt` | 0.16 s | 0.008 m | 0 of 9 |
| Stop below the policies | `vlm_skills` | 0.17 s | 0.006 m | 0 of 9 |

- That a policy asked only between skills cannot stop within one was known in advance; this measures the cost.
- With a stop below the policies both are equal, so **the stop belongs below the policy and the tree is not needed for it**.
- Keep-out area: 0 entries in 16 carries with the tree and 0 in 17 skill by skill. By the protocol this counts against H2.

## H3: approval before motion

- **Independent defects (written by the VLM): 10 of 12 found.** Both misses are cases where a held cube is let go after an interruption or a failed move, one
  after an intrusion restarts the tree and one after a failed `MoveVia`. For the second, whether the rule is broken depends on whether the skill server's automatic
  put-back counts. It is counted as a miss here.
- **Mechanical defects (by the author of the checker): 126 of 127 found.** This set is easier for the checker and does not count for H3.
- **Trees that ran: findings on 4 of 22.** Read by hand by the author of this report: in two, the tree would pick a cube although its box was not seen; in two,
  several failed moves in a row could end in a put-back over the keep-out area. These look like real but rare weaknesses, not false alarms. None happened in a run.
- **The checker did not flag either tree that put cubes in the wrong box.** It checks a tree against its own picture of the world and has no rule for a stale picture.
- **`vlm_skills` followed its announced 35 steps exactly in both fault-free runs.** With faults it did 77% and 85% as announced. All departures came after a fault;
  one is listed as unprompted because a moved box is not a failed skill.

## Limits

One simulated arm, one model, 2 to 4 scenes per condition. Faults are teleports. No statistical test. Whether people understand or approve a tree better was not measured.

## Next

A tree that checks a cube's identity before release and the content of each box at the end may close the gap. It has to be tested on new seeds.
