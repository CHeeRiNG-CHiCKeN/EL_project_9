"""Scoring rules shared by the live evaluator and offline summaries."""

from decimal import Decimal


def sessions(score):
    """Keep official session membership. Infer only contiguous clean legacy runs."""
    groups = []
    if 'sessions' in score:
        for session in score['sessions']:
            laps = [lap for lap in score['laps'] if lap.get('session') == session['id']
                    and not lap['partial'] and not lap['total']]
            groups.append((session['id'], laps))
        return groups

    current = None
    for lap in score['laps']:
        if lap['partial'] or lap['total']:
            current = None
            continue
        if current is None or len(current) == 10:
            current = []
            groups.append((len(groups) + 1, current))
        current.append(lap)
    return groups


def session_stats(score):
    goal = score.get('session_max_laps', 10)
    limit = Decimal(str(score.get('time_limit_s', 180)))
    # Legacy logs have no epoch per lap. Count preceding laps against the
    # same budget even when a collision or partial lap splits the streak.
    elapsed = {}
    cumulative = Decimal(0)
    for lap in score['laps']:
        cumulative += Decimal(str(lap['time']))
        elapsed[lap['lap']] = cumulative
    stats = []
    for sid, laps in sessions(score):
        times = [Decimal(str(lap['time'])) for lap in laps]
        total = sum(times, Decimal(0))
        stats.append(dict(id=sid, laps=len(times), seconds=float(total),
                          average=round(float(total / len(times)), 4) if times else None,
                          best=float(min(times)) if times else None,
                          complete=len(times) >= goal and
                          ('sessions' in score or elapsed[laps[goal - 1]['lap']] < limit)))
    return stats


def result_reason(score):
    if score['collisions']['total']:
        return 'first collision'
    if score.get('finished'):
        return str(score['finished'])
    if any(row['complete'] for row in session_stats(score)):
        return 'clean session completed'
    return None
