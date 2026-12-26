from agentic_policy.library import Library, signature

BOX = dict(x=0.30, y=0.27, yaw=0.0)


def lib(tmp_path):
    return Library(tmp_path / 'lib', tmp_path / 'rec')


def test_reuse_and_move(tmp_path):
    a = lib(tmp_path)
    (tmp_path / 'rec' / 'drop.json').write_text('{}')  # stale file from someone else
    e1 = a.activate(a.add(signature(BOX), '<t/>', {}))
    assert a.recordings() == {}
    (tmp_path / 'rec' / 'drop.json').write_text('{"times":[0,2.5]}')
    a.finish_run(True)
    b = lib(tmp_path)  # new process
    assert b.find(signature(dict(BOX, x=0.31))) == e1 and b.tree(e1) == '<t/>'
    assert b.env(e1)['recordings']['drop']['duration_s'] == 2.5
    assert b.find(signature(dict(BOX, x=0.32))) is None
    assert b.find(signature(BOX, ['mug'])) is None
    e2 = b.activate(b.add(signature(dict(BOX, x=0.36)), '<u/>', {}))
    assert b.recordings() == {} and e2 != e1
    b.activate(b.find(signature(BOX)))
    assert 'drop' in b.recordings()


def test_bad_trees_are_retired(tmp_path):
    a = lib(tmp_path)
    sig = signature(BOX)
    a.activate(a.add(sig, '<t/>', {}))
    a.finish_run(False)
    assert a.find(sig) is None and a.active is None
    a.activate(a.add(sig, '<t/>', {}))
    a.finish_run(True), a.finish_run(False), a.finish_run(False, counts=False)
    assert a.find(sig)
    a.finish_run(False)
    assert a.find(sig) is None
