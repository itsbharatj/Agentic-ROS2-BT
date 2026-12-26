import sys
from pathlib import Path

import pytest

SRC = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(Path(__file__).parent), str(SRC / 'agentic_web'), str(SRC / 'agentic_policy'), str(SRC / 'agentic_policy' / 'test')]


@pytest.fixture(scope='session')
def fake_runs(tmp_path_factory):
    """runs/FAKE_fixture_run made by agentic_policy itself with its test VLM and a toy world. Do not modify it in a test."""
    import make_fake_run
    root = tmp_path_factory.mktemp('runs')
    make_fake_run.make(root / 'FAKE_fixture_run')
    return root


@pytest.fixture
def api(fake_runs):
    from agentic_web.api import Api
    from agentic_web.store import Store
    return Api(Store(fake_runs))
