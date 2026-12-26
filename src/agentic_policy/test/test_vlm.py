import json
import stat

import numpy as np
import pytest
from agentic_policy.vlm import CallBudget, CallCapReached, FakeVLM, Strict, VLMClient, VLMError, VLMUnavailable, inline_schema


class Out(Strict):
    n: int


def test_retry_is_counted_and_logged(tmp_path):
    answers = [{'n': 'x'}, {'n': 1, 'extra': 2}, {'n': 3}]
    prompts = []
    v = FakeVLM(tmp_path, lambda p, t, i: (prompts.append(t), answers.pop(0))[1])
    out, _ = v.ask('t', 's', 'question', Out, np.zeros((4, 4, 3), np.uint8))
    assert out.n == 3 and v.totals()['vlm_calls'] == 3 and v.totals()['retries'] == 2
    assert 'rejected' in prompts[1]
    log = [json.loads(x) for x in (tmp_path / 'calls.jsonl').read_text().splitlines()]
    assert [bool(r['error']) for r in log] == [True, True, False] and log[0]['fake'] and open(log[0]['image'], 'rb').read(4) == b'\x89PNG'


def test_never_valid_raises(tmp_path):
    with pytest.raises(VLMError) as e:
        FakeVLM(tmp_path, lambda *_: {}).ask('t', 's', 'q', Out)
    assert not isinstance(e.value, VLMUnavailable)


def test_cap_counts_retries(tmp_path):
    with pytest.raises(CallCapReached):
        FakeVLM(tmp_path, lambda *_: {}, cap=2).ask('t', 's', 'q', Out)


def fake_cli(tmp_path, monkeypatch, body):
    exe = tmp_path / 'bin' / 'claude'
    exe.parent.mkdir()
    exe.write_text('#!/bin/sh\n' + body)
    exe.chmod(exe.stat().st_mode | stat.S_IEXEC)
    monkeypatch.setenv('PATH', f'{exe.parent}:/usr/bin:/bin')
    return VLMClient(tmp_path / 'log', budget=CallBudget(9), timeout_s=1.0)


def result(**kw):
    return "cat > /dev/null; echo '" + json.dumps({'type': 'system'}) + "'; echo '" + json.dumps(dict(type='result', **kw)) + "'\n"


def test_cli_success_and_usage(tmp_path, monkeypatch):
    v = fake_cli(tmp_path, monkeypatch, result(subtype='success', is_error=False, structured_output={'n': 5}, total_cost_usd=0.5,
                                               usage={'input_tokens': 1, 'cache_creation_input_tokens': 10, 'output_tokens': 7}))
    out, rec = v.ask('t', 's', 'q', Out)
    assert out.n == 5 and rec['tokens_in'] == 11 and rec['listed_cost_usd'] == 0.5 and rec['wall_s'] > 0


@pytest.mark.parametrize('body', ['exit 1\n', 'exec sleep 5\n', result(subtype='success', is_error=True, result='limit reached')])
def test_cli_failures_surface(tmp_path, monkeypatch, body):
    v = fake_cli(tmp_path, monkeypatch, body)
    with pytest.raises(VLMUnavailable):
        v.ask('t', 's', 'q', Out)
    assert v.totals()['vlm_errors'] == 1


def test_schemas_have_no_refs():
    from agentic_policy import perception, planner, policy_vlm_only
    for m in (perception.SceneSeen, planner.Plan, policy_vlm_only.step_schema(1)):
        s = json.dumps(inline_schema(m))
        assert '$ref' not in s and '$defs' not in s
