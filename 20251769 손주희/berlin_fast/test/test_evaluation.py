import json

from tools.evaluate import timing_start
from tools.sessions import result_reason, session_stats
from tools.summarize import summarize


def lap(index, session=None, seconds=17.5):
    return dict(lap=index, time=seconds, total=0, partial=False, session=session)


def score(laps):
    return dict(seed=1, laps=laps, laps_completed=len(laps), best_lap=17.5,
                collisions={'total': 0}, collision_events=[], teleports=[])


def test_first_crossing_clock():
    log = '[scorer-2] [INFO] [123.75] [scorer]: crossed the line — timing started'
    assert timing_start({}, '') is None
    assert timing_start({}, log) == 123.75
    assert timing_start({'timing_started_epoch': None}, log) is None
    assert timing_start({'timing_started_epoch': 123.5}, log) == 123.5


def test_sessions_cannot_be_combined(tmp_path):
    laps = [lap(i, 1 if i <= 4 else 2) for i in range(1, 11)]
    data = dict(score(laps), sessions=[{'id': 1}, {'id': 2}], session_max_laps=10)
    assert result_reason(data) is None
    data['finished'] = 'time limit 180 s'
    assert result_reason(data) == 'time limit 180 s'
    (tmp_path / 'race_result_1.json').write_text(json.dumps(data))
    (tmp_path / 'manager.log').write_text('')
    summary = summarize(tmp_path)
    assert summary['clean_streak'] == 6
    assert not summary['goal_met']


def test_only_official_whole_clean_laps_count():
    laps = [lap(i, 2) for i in range(1, 14)]
    laps[0]['session'] = None
    laps[1]['partial'] = True
    laps[2]['total'] = 1
    data = dict(score(laps), sessions=[{'id': 1}, {'id': 2}])
    assert [s['laps'] for s in session_stats(data)] == [0, 10]
    assert result_reason(data) == 'clean session completed'
    data['collisions']['total'] = 1
    assert result_reason(data) == 'first collision'


def test_legacy_cutoff_and_partial_laps():
    data = score([lap(i, seconds=18.) for i in range(1, 11)])
    assert result_reason(data) is None
    data['laps'][0]['time'] = 17.999
    assert result_reason(data) == 'clean session completed'
    data['laps'][3]['partial'] = True
    assert [s['laps'] for s in session_stats(data)] == [3, 6]
    assert result_reason(data) is None


def test_legacy_streak_does_not_restart_global_clock():
    data = score([lap(i) for i in range(1, 12)])
    data['laps'][0]['total'] = 1
    assert session_stats(data)[0]['laps'] == 10
    assert not session_stats(data)[0]['complete']
