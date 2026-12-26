"""Headless `claude -p` client: schema-validated output, counted retries, hard call cap, full log.

A call that fails raises VLMError. Nothing here ever substitutes a made-up answer.
Authentication is whatever the installed CLI already uses; this module never looks at it.
"""
import base64
import json
import os
import subprocess
import tempfile
import time
from pathlib import Path

import cv2
from pydantic import BaseModel, ConfigDict, ValidationError

DEFAULT_MODEL = 'claude-opus-5-6'
DEFAULT_CAP = 150


class VLMError(RuntimeError):
    """The VLM gave no usable answer."""


class VLMUnavailable(VLMError):
    """No answer at all (CLI error, timeout, usage limit). Says nothing about the policy."""


class CallCapReached(VLMUnavailable):
    pass


class _BadOutput(Exception):
    """The model answered, but not with valid output. Worth asking again."""


class Strict(BaseModel):
    """Base for output schemas: unknown keys are errors."""
    model_config = ConfigDict(extra='forbid')


class CallBudget:
    def __init__(self, cap=DEFAULT_CAP):
        self.cap, self.used = cap, 0

    def take(self):
        if self.used >= self.cap:
            raise CallCapReached(f'VLM call cap of {self.cap} per process reached')
        self.used += 1


PROCESS_BUDGET = CallBudget()  # shared by every real client in this process


def inline_schema(model):
    """JSON schema of a pydantic model without $ref/$defs or titles."""
    raw = model.model_json_schema()
    defs = raw.pop('$defs', {})

    def walk(n, in_props=False):
        if isinstance(n, list):
            return [walk(i) for i in n]
        if not isinstance(n, dict):
            return n
        if '$ref' in n:
            return walk(defs[n['$ref'].split('/')[-1]])
        return {k: walk(v, k == 'properties') for k, v in n.items() if in_props or k != 'title'}
    return walk(raw)


class VLMClient:
    fake = False

    def __init__(self, log_dir, model=DEFAULT_MODEL, budget=None, max_tries=3, timeout_s=120.0):
        self.log_dir = Path(log_dir)
        (self.log_dir / 'images').mkdir(parents=True, exist_ok=True)
        self.model, self.max_tries, self.timeout_s = model, max_tries, timeout_s
        self.budget = budget or PROCESS_BUDGET
        self.attempt_id = None  # which try at the episode; copied into every record
        self.calls = []  # one record per attempt, including failed ones

    def ask(self, purpose, system, prompt, schema, image=None):
        """Return (validated schema instance, record of the successful attempt)."""
        img_path, png = None, None
        if image is not None:
            ok, buf = cv2.imencode('.png', image)
            if not ok:
                raise VLMError('could not encode image')
            png = buf.tobytes()
            img_path = self.log_dir / 'images' / f'{time.time_ns()}_{purpose}.png'
            img_path.write_bytes(png)
        json_schema = inline_schema(schema)
        text, error = prompt, ''
        for attempt in range(1, self.max_tries + 1):
            self.budget.take()
            rec = dict(t=time.time(), attempt_id=self.attempt_id, purpose=purpose, attempt=attempt, retry=attempt > 1, model=self.model,
                       fake=self.fake, system=system, prompt=text, image=str(img_path) if img_path else None,
                       output=None, error='', wall_s=0.0, api_ms=None, tokens_in=0, tokens_out=0,
                       listed_cost_usd=0.0)
            t0 = time.monotonic()
            try:
                raw = self._invoke(system, text, json_schema, png)
                rec['wall_s'] = time.monotonic() - t0
                self._read_usage(raw, rec)
                if raw.get('is_error') or raw.get('subtype') not in (None, 'success'):
                    # error_max_structured_output_retries means the model kept breaking the schema
                    msg = f"{raw.get('subtype')}: {str(raw.get('result') or raw.get('errors'))[:500]}"
                    if 'structured_output' in str(raw.get('subtype')):
                        raise _BadOutput(msg)
                    raise VLMUnavailable(msg)
                if raw.get('structured_output') is None:
                    raise _BadOutput(f"no structured output, text was: {str(raw.get('result'))[:300]}")
                rec['output'] = raw['structured_output']
                try:
                    value = schema.model_validate(raw['structured_output'])
                except ValidationError as e:
                    raise _BadOutput('; '.join(f"{'.'.join(map(str, i['loc']))}: {i['msg']}" for i in e.errors()[:8]))
                self._log(rec)
                return value, rec
            except _BadOutput as e:
                error = rec['error'] = f'bad output: {e}'
                self._log(rec)
                text = f'{prompt}\n\nYour previous answer was rejected ({e}). Answer again, fixing that.'
            except VLMError as e:
                rec['wall_s'] = rec['wall_s'] or time.monotonic() - t0
                rec['error'] = str(e)
                self._log(rec)
                raise
        raise VLMError(f'{purpose}: no valid output after {self.max_tries} tries; last: {error}')

    def _log(self, rec):
        self.calls.append(rec)
        with open(self.log_dir / 'calls.jsonl', 'a') as f:
            f.write(json.dumps(rec) + '\n')

    @staticmethod
    def _read_usage(raw, rec):
        u = raw.get('usage') or {}
        rec['tokens_in'] = sum(u.get(k) or 0 for k in
                               ('input_tokens', 'cache_creation_input_tokens', 'cache_read_input_tokens'))
        rec['tokens_out'] = u.get('output_tokens') or 0
        rec['listed_cost_usd'] = raw.get('total_cost_usd') or 0.0
        rec['api_ms'] = raw.get('duration_ms')
        rec['served_by'] = sorted(raw.get('modelUsage') or {})

    def _invoke(self, system, prompt, json_schema, png):
        content = []
        if png:
            content.append({'type': 'image', 'source': {'type': 'base64', 'media_type': 'image/png',
                                                        'data': base64.b64encode(png).decode()}})
        content.append({'type': 'text', 'text': prompt})
        line = json.dumps({'type': 'user', 'message': {'role': 'user', 'content': content}}) + '\n'
        cmd = ['claude', '-p', '--model', self.model, '--input-format', 'stream-json', '--output-format',
               'stream-json', '--verbose', '--tools', '', '--strict-mcp-config', '--no-session-persistence',
               '--system-prompt', system, '--json-schema', json.dumps(json_schema)]
        # Neutral working directory, so no project instructions leak into the prompt.
        cwd = Path(tempfile.gettempdir()) / f'agentic_vlm_cwd_{os.getuid()}'
        cwd.mkdir(exist_ok=True)
        try:
            p = subprocess.run(cmd, input=line, capture_output=True, text=True, timeout=self.timeout_s, cwd=cwd)
        except subprocess.TimeoutExpired:
            raise VLMUnavailable(f'claude CLI timed out after {self.timeout_s} s')
        except OSError as e:
            raise VLMUnavailable(f'cannot run claude CLI: {e}')
        return parse_result(p.stdout, p.returncode, p.stderr)

    def totals(self, since=0):
        c = self.calls[since:]
        return dict(vlm_calls=len(c), vlm_wall_s=sum(r['wall_s'] for r in c), retries=sum(r['retry'] for r in c),
                    vlm_errors=sum(bool(r['error']) for r in c), tokens_in=sum(r['tokens_in'] for r in c),
                    tokens_out=sum(r['tokens_out'] for r in c), listed_cost_usd=sum(r['listed_cost_usd'] for r in c))


def parse_result(stdout, returncode=0, stderr=''):
    result = None
    for line in stdout.splitlines():
        try:
            d = json.loads(line)
        except ValueError:
            continue
        if isinstance(d, dict) and d.get('type') == 'result':
            result = d
    if result is None:
        raise VLMUnavailable(f'claude CLI gave no result (exit {returncode}): {stderr[-300:]}')
    return result


class FakeVLM(VLMClient):
    """TESTS ONLY. `responder(purpose, prompt, image_bytes)` returns output, or raises. Log records say fake=true."""
    fake = True

    def __init__(self, log_dir, responder, cap=1000, **kw):
        super().__init__(log_dir, model='fake', budget=CallBudget(cap), **kw)
        self.responder = responder

    def ask(self, purpose, system, prompt, schema, image=None):
        self._purpose, self.last_image = purpose, image
        return super().ask(purpose, system, prompt, schema, image)

    def _invoke(self, system, prompt, json_schema, png):
        out = self.responder(self._purpose, prompt, png)
        if isinstance(out, dict) and out.get('_raw'):
            return out
        return {'subtype': 'success', 'structured_output': out,
                'usage': {'input_tokens': 10, 'output_tokens': 5}, 'total_cost_usd': 0.0}
