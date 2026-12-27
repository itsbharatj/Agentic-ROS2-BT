# LIBERO comparison: protocol

Fixed before the first comparison run.

- **Tasks:** all ten `libero_object` tasks ("pick up the X and place it in the basket"), LIBERO's initial states 0 and 1. 20 scenes, each run once by each
  policy, 40 episodes. The policies alternate in who goes first. State 49 was used for the pilot and is left out.
- **Policies:** `vlm_bt` and `vlm_only`, as in rounds 1 and 2. They differ in the tree **and** in the level of their skills.
- **Primary result:** clean success, meaning LIBERO's own success check passes **and** no wrong item is in the basket. LIBERO's check alone is reported too.
- **Also reported:** wrong claims by the policy, total time, VLM calls, drops replayed.
- **Reading it:** a difference of fewer than 3 scenes in clean success counts as no difference shown. Time and calls are compared scene by scene.
- **Stops for infrastructure or usage limits** are not policy failures; such an episode is run again and the number is reported.
- **Not LIBERO's standard protocol:** its 280-step limit is not enforced, success is checked at the end, images are 720 px, and the policies use calibrated
  cameras and scripted grasp skills. The numbers must not be set beside published LIBERO results.

No changes to code or prompts during the run.
