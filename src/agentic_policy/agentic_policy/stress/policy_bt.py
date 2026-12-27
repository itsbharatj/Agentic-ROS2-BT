"""vlm_bt in the stress suite: the VLM writes one tree at the start of the episode, the executor runs it. No replanning."""

from ..metrics import skills_from_events
from ..planner import MAX_PLAN_TRIES, PLAN_SYSTEM, Plan, PlanningFailed, lint, without_example
from ..vlm import VLMError, VLMUnavailable
from .look import Looker, describe
from .tasks import brief

PLAN_PROMPT = '''The image is the current overhead view of the cell.

{brief}

MEASURED JUST NOW, from this image
{measured}

You write a behavior tree that does the whole task. Nobody looks at the run or changes the tree while it runs. In the tree, \
LocateObjects takes a look and gives the current positions; do not write measured cube or box positions into the tree.

AVAILABLE NODES (JSON)
{nodes}

SYNTAX EXAMPLE, for a different job and with made-up node names (do not use these names):
<root BTCPP_format="4" main_tree_to_execute="Main">
  <BehaviorTree ID="Main">
    <Sequence>
      <OpenDoor speed="0.5"/>
      <RetryUntilSuccessful num_attempts="2"><ReadGauge value="{{gauge}}"/></RetryUntilSuccessful>
      <Fallback><IsLow value="{{gauge}}"/><Refill level="0.8"/></Fallback>
    </Sequence>
  </BehaviorTree>
</root>

DO THIS
1. Split the cycle for one cube into motion segments. For each say whether it is fixed (same joint motion every time while
   the boxes stay put) or variable, and why. Put the recording's name in "recording" for a segment the tree records and replays,
   and use the same name in the tree.
2. Write the tree. It must finish with SUCCESS once the task is finished, and it must not loop forever.'''


def make_plan(io, vlm, task, image, measured, gate=None):
    """-> (Plan, log). gate(xml) -> '' if approved, else the reason, which goes back to the VLM like any other error."""
    base = PLAN_PROMPT.format(brief=brief(task), measured=measured, nodes=without_example(io.describe()))
    prompt, log = base, []
    for attempt in range(1, MAX_PLAN_TRIES + 1):
        try:
            plan, _ = vlm.ask('plan', PLAN_SYSTEM, prompt, Plan, image)
        except VLMUnavailable:
            raise
        except VLMError as e:
            raise PlanningFailed(f'VLM error while planning: {e}') from e
        ok, server = io.validate(plan.tree_xml)
        errors = lint(plan) + ([] if ok else list(server) or ['the validator rejected the tree without a reason'])
        if not errors and gate:
            no = gate(plan.tree_xml)
            errors = [f'a person rejected this tree: {no}'] if no else []
        log.append(dict(attempt=attempt, errors=errors, tree_xml=plan.tree_xml))
        if not errors:
            return plan, log
        prompt = (f'{base}\n\nYour previous tree was rejected.\nPREVIOUS TREE\n{plan.tree_xml}\n\nERRORS\n- ' + '\n- '.join(errors) +
                  '\n\nReturn a corrected plan and the complete tree.')
    raise PlanningFailed(f"no accepted tree after {MAX_PLAN_TRIES} tries: {[x['errors'] for x in log]}")


def run(io, vlm, task, rec_dir, gate=None, timeout_s=1800.0, tree_xml=None):
    """tree_xml: run this tree instead of asking for one (tests and demonstrations only; it is marked in the result)."""
    out = dict(claimed_success=False, failure='', skills=[], events=[], new_environment=True, env_id=None, why='every episode plans afresh',
               plan_tries=[], segments=None, tree_xml=tree_xml, given_tree=tree_xml is not None)
    looker = Looker(io, vlm, task, rec_dir)
    first = looker.look()
    if looker.unavailable:
        raise looker.unavailable
    if not first[0]:
        return dict(out, failure=f"first look failed: {first[1]['error']}", looks=looker.log)
    if tree_xml is None:
        io.status('planning the tree')
        try:
            plan, tries = make_plan(io, vlm, task, io.image(), describe(first[1], task), gate)
        except PlanningFailed as e:
            return dict(out, failure=f'planning_failed: {e}', looks=looker.log)
        out.update(plan_tries=tries, tree_xml=plan.tree_xml, segments=[s.model_dump() for s in plan.segments])
    looker.primed = first
    io.serve_locate(looker.look)
    try:
        res = io.execute(out['tree_xml'], task.max_looks, timeout_s)
    finally:
        io.serve_locate(None)
    if looker.unavailable:
        raise looker.unavailable
    ok = bool(res['success'])
    failure = '' if ok else f"{res['failure_code'] or 'tree_failed'}: {res.get('message', '')}".rstrip(': ')
    return dict(out, claimed_success=ok, failure=failure, events=res['events'], skills=skills_from_events(res['events']), looks=looker.log)
