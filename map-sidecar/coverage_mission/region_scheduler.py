"""Time-aware regional fairness and measured-gain feedback; no target truth."""
import math


class RegionScheduler:
    def __init__(self):
        self.regions = {}

    def state(self, key):
        key = tuple(map(int, key))
        return self.regions.setdefault(key, dict(attempts=0, lastAttempt=0.,
            efficiency=1., lowGainStreak=0, cooldownUntil=0., observedArea=0.))

    def urgency(self, key, elapsed):
        s = self.state(key)
        waiting = max(0., elapsed-s['lastAttempt'])
        age = 1.+min(waiting, 600.)/60.
        visits = 1.+.65*s['attempts']
        reliability = .25+.75*math.sqrt(s['efficiency'])
        cooldown = .2 if elapsed < s['cooldownUntil'] else 1.
        return age*reliability*cooldown/visits

    def priority(self, key, area, elapsed):
        # Square root prevents a large facade from indefinitely excluding
        # smaller, old, unvisited regions from the candidate shortlist.
        return math.sqrt(max(0., area))*self.urgency(key, elapsed)

    def begin(self, key, elapsed):
        s = self.state(key)
        s['attempts'] += 1
        s['lastAttempt'] = float(elapsed)

    def complete(self, key, actual_area, expected_area, elapsed, completed=True):
        s = self.state(key)
        s['observedArea'] += max(0., float(actual_area))
        if not completed or expected_area < 1.:
            return
        ratio = min(1., max(0., actual_area)/expected_area)
        s['efficiency'] = .5*s['efficiency']+.5*ratio
        low_gain = actual_area < max(3., .03*expected_area)
        s['lowGainStreak'] = s['lowGainStreak']+1 if low_gain else 0
        if low_gain:
            s['cooldownUntil'] = float(elapsed)+min(180., 30.*2**min(3, s['lowGainStreak']-1))
        else:
            s['cooldownUntil'] = 0.

    def public(self, elapsed):
        return [dict(region=list(k), **v, urgency=round(self.urgency(k, elapsed), 4))
                for k, v in sorted(self.regions.items()) if v['attempts']]
