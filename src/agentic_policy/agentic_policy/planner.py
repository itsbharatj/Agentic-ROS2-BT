"""First run in a new environment: the VLM classifies the segments and writes the behavior tree."""
import json
import xml.etree.ElementTree as ET
from typing import List, Literal, Optional

from pydantic import Field

from .vlm import Strict, VLMError, VLMUnavailable

MAX_PLAN_TRIES = 3


class Segment(Strict):
    name: str
    kind: Literal['fixed', 'variable']
    reason: str = Field(description='why its motion is the same every time, or what makes it change')
    recording: Optional[str] = Field(description='recording name if the tree records and replays it, else null')


class Plan(Strict):
    segments: List[Segment] = Field(min_length=2)
    tree_xml: str = Field(description='complete BehaviorTree.CPP v4 XML document')


class PlanningFailed(RuntimeError):
    pass


PLAN_SYSTEM = ('You are the task planner of a robot arm. You write behavior trees in BehaviorTree.CPP v4 XML. '
               'You use only the nodes you are given, with exactly the ports listed for them.')

PLAN_PROMPT = '''The image is the current overhead view of the cell.

TASK: put every cube (up to 4: red, green, blue, yellow) from the table into the open box.

FACTS
- Cubes have 0.04 m sides and lie anywhere on the table, at any yaw. They are in different places on every run.
- The box is static during normal runs; its walls are 0.08 m high. A held cube reaches about 0.02 m below the fingertips.
- "Carry" always ends in one single fixed arm pose, whatever was grasped and wherever it was.
- "PlaceAt" starts and ends at that same carry pose. Planning a motion costs time. A recorded motion replays without planning.
- A recording belongs to this environment. If the box moves, the recording is removed and must be made again.
- Any step can fail: a grasp can miss, a cube can be dropped, a recording may not exist yet.
- The tree is stored and run again, unchanged, on later runs with new cube positions.

- One run may look at most {max_looks} times.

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
1. Split the cycle for one cube into motion segments. For each say whether it is fixed (same joint motion every run while
   the box stays put) or variable, and why.
2. Write the tree. It must finish with SUCCESS once a look finds no cubes left on the table; look again after working through
   the cubes found, so that failed ones are retried; one failed cube must not stop the others; it must not loop
   forever. Fixed segments that cost planning time should be replayed when a recording exists, and otherwise be planned
   once and recorded. Put the recording's name in "recording" for such a segment, and use the same name in the tree.'''


def without_example(nodes_json):
    """/bt/describe also returns a complete hand-written tree for this very task. The VLM must not see it:
    it would copy it, and the plan would no longer be its own."""
    d = json.loads(nodes_json)
    if isinstance(d, dict):
        d = {k: v for k, v in d.items() if 'example' not in k}
    text = json.dumps(d)
    if 'main_tree_to_execute' in text:
        raise PlanningFailed('the node description contains a ready-made tree')
    return text


def lint(plan):
    """Does the tree do what the plan says? Structure and ports are checked by /bt/validate, not here."""
    try:
        root = ET.fromstring(plan.tree_xml)
    except ET.ParseError as e:
        return [f'tree_xml does not parse: {e}']
    errors = []
    tags = {n.tag for n in root.iter()} | {n.get('ID') for n in root.iter()}
    if 'LocateObjects' not in tags:
        errors.append('the tree never looks at the scene (no LocateObjects)')
    for s in plan.segments:
        if not s.recording:
            continue
        if s.kind == 'variable':
            errors.append(f'segment "{s.name}" is variable but has a recording')
        uses = [n for n in root.iter() if s.recording in n.attrib.values()]
        if not any('record_as' in n.attrib for n in uses):
            errors.append(f'no node records "{s.recording}" (record_as)')
        if not any(n.tag == 'ReplaySegment' or n.get('ID') == 'ReplaySegment' for n in uses):
            errors.append(f'no ReplaySegment uses "{s.recording}"')
    return errors


def make_plan(vlm, image, nodes_json, validate, max_looks, plan_prompt=PLAN_PROMPT):
    """validate(xml) -> (ok, errors). Returns (Plan, tries). Raises PlanningFailed; there is no fallback tree."""
    base = plan_prompt.format(nodes=without_example(nodes_json), max_looks=max_looks)
    prompt, log = base, []
    for attempt in range(1, MAX_PLAN_TRIES + 1):
        try:
            plan, _ = vlm.ask('plan', PLAN_SYSTEM, prompt, Plan, image)
        except VLMUnavailable:
            raise
        except VLMError as e:
            raise PlanningFailed(f'VLM error while planning: {e}') from e
        errors = lint(plan)
        ok, server_errors = validate(plan.tree_xml)
        if not ok:
            errors += list(server_errors) or ['the validator rejected the tree without a reason']
        log.append(dict(attempt=attempt, errors=errors))
        if not errors:
            return plan, log
        prompt = (f'{base}\n\nYour previous tree was rejected.\nPREVIOUS TREE\n{plan.tree_xml}\n\nERRORS\n- ' +
                  '\n- '.join(errors) + '\n\nReturn a corrected plan and the complete tree.')
    raise PlanningFailed(f'no valid tree after {MAX_PLAN_TRIES} tries: {log}')
