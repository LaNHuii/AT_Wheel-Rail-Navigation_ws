"""Deduplicate independent mission and BMS events. Never clear a human request."""
class ReturnEvents:
    def __init__(self):
        self.levels = {'mission_complete': False, 'battery_low': False}

    def update(self, source, active):
        if source not in self.levels or type(active) is not bool:
            raise ValueError('invalid event source or value')
        rising = active and not self.levels[source]
        self.levels[source] = active
        return rising
