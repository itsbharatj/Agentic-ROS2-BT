# LIBERO-Pro 2.0 disturbances: protocol

Status: **fixed before the comparison, which has not been run yet.** Nothing below was chosen from results of a policy. Later changes are listed at the end.

LIBERO-Pro 2.0 disturbs LIBERO tasks while they run. This uses its own simulator, task files and initial states for `libero_object`
("pick up the X and place it in the basket"). The question: when something goes wrong during the task, does a VLM-written tree help, compared with a VLM that
calls the same skills one at a time?

## Policies

| | Who decides the next step | Steps |
|---|---|---|
| `vlm_bt` | A tree the VLM writes at the start of the episode | Composite skills |
| `vlm_skills` | The VLM, after every skill | The same composite skills |
| `vlm_only` | The VLM, after every move | `move_to`, `set_gripper`, `home` |

**`vlm_bt` against `vlm_skills` is the comparison that matters**; it changes only the tree. Both share the look (one VLM call), the grasp rule, the recordings, the put-back of a
held item and the text of facts, word for word (a test checks this). `vlm_only` differs in the level of its skills too, and is reported beside them.

## What each disturbance does here

Scripted check with ground-truth poses, no VLM: LIBERO-Pro's two held-out tasks (1 cream cheese, 8 chocolate pudding), state 11, one run each. The script looks again after a failure, up to three picks.
All 20 occurred in both tasks. Without a disturbance, both tasks succeed at the first pick.

| Case | What happens | First pick fails | Solved within 3 picks |
|---|---|---|---|
| D01 | Item moves 8 cm during the approach | 2 of 2, `missed_grasp` | 2 of 2 |
| D02 | Basket moves 15 cm and turns while the item is above it | 2 of 2, dropped beside it, **skill reports ok** | 2 of 2 |
| D03 | A plate lies on the basket like a lid | 2 of 2, item lies on the plate, **skill reports ok** | **0 of 2** |
| D04 | Something hides the item from the front camera, 2.5 s | 0 of 2 | 2 of 2 |
| D05 | A wall enters the path | 1 of 2, `no_plan` at the fixed carry pose | **1 of 2** |
| D06 | Other items move | 0 of 2 | 2 of 2 |
| D07 | Both cameras move 16 cm, for good; the calibration does not | 0 of 2 | 2 of 2 |
| D08 | Black images, 2.5 s | 0 of 2 | 2 of 2 |
| D09 | Dark images, 2.5 s | 0 of 2 | 2 of 2 |
| D10 | Frozen images, 1.8 s | 0 of 2 | 2 of 2 |
| D11 | Frozen images and robot state, 1.8 s | 2 of 2, `no_plan` | 2 of 2 |
| D12 | Images and state late by 0.5 s, for 1.8 s | 0 of 2 | 2 of 2 |
| D13 | Arm commands late by 0.8 s, for 1.8 s | 2 of 2, `no_plan` | 2 of 2 |
| D14 | One command repeated for 1.2 s | 1 of 2, `missed_grasp` | 2 of 2 |
| D15 | The last 1.2 s of commands run again after the lift | 2 of 2, `no_plan`, item lost | 2 of 2 |
| D16 | The arm is driven aside for 1 s | 2 of 2, `no_plan` | 2 of 2 |
| D17 | The gripper refuses to close | 2 of 2, `missed_grasp` | 2 of 2 |
| D18 | The held item is back on the floor, up to 10 cm off | 2 of 2, `dropped` | 2 of 2 |
| D19 | The arm's joints jump by 0.1 rad at the start | 0 of 2 | 2 of 2 |
| D20 | The instruction is worded differently | 0 of 2 | 2 of 2 |

**What does not fit our setup**
- **D03:** the plate would have to be taken off. No composite skill does that, and the instruction does not ask for it.
- **D05:** the composite skills always pass one fixed carry pose. Where the wall stands there, no choice of skills helps. `vlm_only` could go around it.
- **D04, D08, D09, D10, D20:** they occur, but while the arm approaches. `vlm_bt` takes no image then, so they cannot affect it; they can affect the other two. They also last a fixed number of
  steps, and simulated time stands still while the VLM thinks.
- **D07:** it is invisible to the tree until the final look, and then makes all measurements wrong by centimetres. Our use of fixed calibration, not the policy, would decide the outcome.
- **D12:** in an earlier run of the same check (state 10) the first pick failed in both tasks; here in none. It is borderline.

## Cases, chosen by rule

1. The disturbance occurs in both held-out tasks.
2. The first pick fails in both, so that recovery is needed at all.
3. The script solves it in both, so that a failure is the policy's.
4. LIBERO-Pro gives each case a trigger. Of each trigger, the lowest-numbered case left.

Left after 1 to 3: D01, D02, D11, D13, D15, D16, D17, D18. After rule 4: **D01** (approach), **D02** (before placing), **D11** (task phase), **D15** (state change), **D17** (grasp), **D18** (transport).

## Runs

- `vlm_bt` and `vlm_skills`: BASE and the six cases, tasks 1 and 8, state 20. 14 scenes each, 12 of them disturbed.
- `vlm_only`: BASE and the six cases, task 1, state 20. 7 scenes.
- 35 episodes. `vlm_bt` and `vlm_skills` take turns in going first. `vlm_only` runs afterwards on its own, so its times are less comparable. States 10, 11, 12 and 48 were used for development and the pilot, and are left out.
- Every episode starts without a stored tree and without recordings, so episodes do not depend on their order.
- Infrastructure failures and usage limits are not results. Such an episode is run again, and the number is reported.
- No changes to code or prompts during the run.

**Estimated VLM calls: about 300.** Per undisturbed episode 3 (`vlm_bt`), 8 (`vlm_skills`) and 9 (`vlm_only`); per disturbed one 4 to 5, 12 and 12. That gives 58 + 160 + 81. Only the disturbed
D02 numbers and the undisturbed 3 and 9 were measured. About 80 minutes at 2 minutes and 20 seconds per episode, at a list price of roughly $12.

## Pilot

One case, D02, task 1, state 48, each policy once, with the real VLM. It is not a result.

| | Clean | Calls | Time | Steps | How |
|---|---|---|---|---|---|
| `vlm_bt` | yes | 4 | 76 s | 505 | Dropped beside the moved basket, looked again, picked again |
| `vlm_skills` | yes | 12 | 68 s | 489 | The same |
| `vlm_only` | yes | 12 | 79 s | 268 | Saw that the basket had moved before letting go, and followed it |

The time of `vlm_bt` includes writing its tree, which it does in every episode here. So its usual time advantage may vanish.

## Measures

- **Primary: clean success.** At the end of the episode LIBERO's check passes **and** no wrong item is in the basket. Items that the disturbance itself adds do not count.
- Also: wrong claims (the policy says done and it is not clean, or the reverse), VLM calls, total time, picks, and whether the disturbance occurred. An episode in which it did not occur stays in the
  results and is marked.

**What counts, over the 12 disturbed pairs of `vlm_bt` and `vlm_skills`:**
- **For the tree:** at least 3 more clean successes.
- **Against the tree:** at least 3 fewer, or at least 2 more false claims of success.
- **Otherwise: no difference shown.** Less time and fewer calls for the tree are expected from earlier rounds and do not count as support.
- The comparison with `vlm_only` is described only (7 scenes).

With 12 pairs only a large effect can show. The likely outcome is no difference.

## The 280-step limit

LIBERO-Pro allows 280 steps (14 s) and counts success at any moment. Here it is **not enforced**. An undisturbed pick succeeds after about 140 to 160 steps, and the script's recoveries took 250 to 400: the skills
were not built for speed, every look costs a trip home, and a check after each drop takes time. Enforcing the limit would fail most recoveries of every policy and measure arm speed.
Success within 280 steps, counted LIBERO-Pro's way, is reported as a second column. Our numbers must not be set beside published LIBERO-Pro results.

## Which choice favours whom

| Choice | Favours |
|---|---|
| D03 and D05 left out | `vlm_bt` and `vlm_skills`; only `vlm_only` might have solved D05 (not tried) |
| D04, D07 to D10 and D20 left out | `vlm_only` and `vlm_skills`; they look more often and would meet them |
| Only cases that need recovery | Unclear: the tree has recovery written in, the others can adapt |
| No stored tree or recording at the start | Against `vlm_bt`: one more call each time, and no reuse, its main saving so far |
| Simulated time stands still while the VLM thinks | `vlm_only` and `vlm_skills`; in reality their thinking would cost more |
| No 280-step limit | All three, most those with the slowest recovery |
| Grasp rule applied by code | `vlm_bt` and `vlm_skills`; `vlm_only` is told the rule |
| The prompt for the tree asks for a look after every try | `vlm_bt`; the facts given to `vlm_skills` say that things can move, but not when to look |
| D02 and D11 to D16 act on the arm or the scene, not on the VLM | Neither; part of the recovery is the skills' own |
| Both tasks have flat boxes | Neither; taller items may behave differently |

## Changes since the first LIBERO comparison

Results here must not be pooled with `docs/results/libero1`.
- After a drop the gripper closes once above the basket. If it meets the item, the drop is reported as failed. This uses only the finger position. It was checked against ground truth in 78 drops on states 1 to 13
  (milk and orange juice), of which 14 had the item stuck: all 78 judged right.
- A look that finds the target at the gripper now makes code close the gripper, and drop the item again, for `vlm_bt` and `vlm_skills`. `vlm_only` is told how to do the same with its own moves.
- Fingers that do not close at all no longer count as holding something.
- Home is 4 cm higher and 5 cm nearer to the basket, so that the basket stays in view after D02.
- The tree prompt's facts were reworded, to be shared with `vlm_skills`.
- Camera calibration is the one before the disturbance, for all policies.

## Changes after the protocol was fixed

None yet.
