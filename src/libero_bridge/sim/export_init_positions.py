"""Write init_positions.json: target and basket positions in LIBERO's fixed initial states (run with LIBERO's Python).
Used by the experiment runner for scene records and by nothing that a policy sees."""
import json
import os
import sys

sys.path.insert(0, os.environ['LIBERO_ROOT'])
from libero_sim import Sim, load_init_states  # noqa: E402

sim, out = Sim(os.environ['LIBERO_ROOT']), []
for t in sim.list_tasks()['tasks']:
    sim.load(t['index'], 0)
    m, target = sim.env.sim.model, sim.truth()['target']
    adr = {k: 1 + m.get_joint_qpos_addr(f'{k}_1_joint0')[0] for k in (target, 'basket')}  # a state starts with the time
    states = load_init_states(sim.init_file(t['name']))
    out.append(dict(instruction=t['instruction'], states=[
        dict(target=s[adr[target]:][:2].round(4).tolist(), basket=s[adr['basket']:][:2].round(4).tolist()) for s in states]))
with open(sys.argv[1], 'w') as f:
    json.dump(dict(source="LIBERO libero_object init_files (*.pruned_init)", tasks=out), f)
