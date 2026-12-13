"""Join race-manager lap scores with the placement active during each lap."""

import argparse
import json
from pathlib import Path
import re


if __package__:
    from .sessions import session_stats, sessions
else:
    from sessions import session_stats, sessions


def summarize(directory):
    logs = list(directory.glob('race_result_*.json'))
    if not logs:
        logs = list((directory / 'race_result').glob('race_result_*.json'))
    if len(logs) != 1:
        raise ValueError(f'{directory}: expected one scorer JSON, found {len(logs)}')
    score = json.loads(logs[0].read_text())
    placements = {
        int(lap): int(count)
        for lap, count in re.findall(r'lap (\d+) \[[^\n]*?\]: (\d+) obstacles?\b',
                                      (directory / 'manager.log').read_text())
    }
    stats = session_stats(score)
    clean_laps = []
    for sid, laps in sessions(score):
        for lap in laps:
            # Manual moves may keep or reshuffle a layout without a lap increment.
            placed = None if score['teleports'] else placements.get(lap['lap'] - 1)
            clean_laps.append(dict(lap, placed=placed, session=sid))
    five = [lap for lap in clean_laps if lap['placed'] == 5]
    return {
        'scorer': str(logs[0]),
        'seed': score['seed'],
        'clean_streak': max((s['laps'] for s in stats), default=0),
        'session_source': 'official' if 'sessions' in score else 'inferred',
        'sessions': stats,
        'goal_met': any(s['complete'] for s in stats),
        'finished': score.get('finished'),
        'best_lap': score['best_lap'],
        'best_five': min(five, key=lambda lap: lap['time'], default=None),
        'lap_obstacle_counts': [lap['placed'] for lap in clean_laps],
        'first_collision': next(iter(score['collision_events']), None),
        'teleports': score['teleports'],
    }


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directories', type=Path, nargs='+')
    for directory in parser.parse_args().directories:
        print(json.dumps(summarize(directory)))
