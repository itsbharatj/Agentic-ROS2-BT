# LIBERO basket tasks, first comparison

All ten `libero_object` tasks from LIBERO's initial states 0 and 1: 20 scenes, each run once by each policy, Claude Opus 5.6. Rules fixed in advance:
[LIBERO.md](../../LIBERO.md). One row per episode: [episodes.csv](episodes.csv). These numbers are **not** comparable with published LIBERO results.

| | `vlm_bt` | `vlm_only` |
|---|---|---|
| Clean success (target in, no wrong item) | 19 of 20 | 20 of 20 |
| LIBERO's own check | 19 of 20 | 20 of 20 |
| Wrong claims by the policy | 0 | 0 |
| Mean time | **34 s** | 53 s |
| of that, VLM | 23 s | 43 s |
| of that, arm (simulated time) | 11.2 s | 9.4 s |
| Mean VLM calls | **2.4** | 9.1 |
| Mean list price of the calls | **$0.11** | $0.31 |

- **Success: no difference shown.** One scene is below the 3 set in advance.
- **Time: `vlm_bt` was faster in 18 of 20 scenes.** It lost where it wrote a new tree (scene 1) and where it failed (scene 17). The arm itself moved longer.
- **Reuse:** 3 trees written for 20 scenes; the drop was replayed in 16.
- As in rounds 1 and 2, the policies differ in the level of their skills too, so the gain is not due to the tree alone.

## The one failure (scene 17, milk, `vlm_bt`)

- After the hand opened over the basket, the carton stayed stuck to one finger and travelled back with the arm. This looks like an artefact of the simulated
  contact. It happened in both tries.
- The replayed drop reported success, because it checks that the gripper opened and not that the item left.
- The final looks reported the milk as held, which was true. This project's code rejected that answer as impossible with an open hand, four
  times, and the run ended. The policy did not claim success.
- So the VLM saw the problem and the code around it had no way to act on it. Whether replaying made the sticking more likely is not known.

## Run

The first call ended after one episode because of the default `--max-episodes 1`; the second did the other 39. No episode was repeated, no code was changed, and there was no
infrastructure failure. 229 VLM calls.
