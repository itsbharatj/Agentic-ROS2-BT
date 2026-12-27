"""vlm_only with the stress tasks: the existing step-by-step policy, given the same task, facts and advice as the others."""
from .. import policy_vlm_only
from .tasks import brief

HEAD = '''You control a robot arm step by step. Each step you get the current overhead image, the arm state and the history, and \
choose {n}.

@BRIEF@

You do not have the skills approach, grasp, carry, place, replay and look: you use basic moves instead, as listed below.

IMAGE:'''


def system_text(task):
    """The original prompt with its task line replaced; geometry, reach and actions stay as they are."""
    tail = policy_vlm_only.SYSTEM.split('IMAGE:', 1)[1]
    text = HEAD.replace('@BRIEF@', brief(task).replace('{', '{{').replace('}', '}}')) + tail
    return text


def run(io, vlm, task):
    def extra():
        return f"\nINTRUSION SENSOR: {'INTRUSION, the arm must not move' if io.intrusion() else 'area clear'}" if task.sensor else ''
    return policy_vlm_only.run(io, vlm, max_steps=task.max_steps, system_text=system_text(task), state_extra=extra)
