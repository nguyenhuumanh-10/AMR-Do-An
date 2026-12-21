"""Session inventory bookkeeping. No motion or ROS dependencies."""


class MissionProgress:
    def __init__(self, required_deliveries=None):
        self.required_deliveries = None
        self.delivered = 0
        self.slots_recorded = set()
        if required_deliveries is not None:
            self.freeze(required_deliveries)

    def freeze(self, count):
        """Commit the surveyed inventory exactly once, including an empty one."""
        if self.required_deliveries is not None or self.delivered:
            raise ValueError('Inventory already frozen')
        if type(count) is not int or count < 0:
            raise ValueError('Inventory count must be a nonnegative integer')
        self.required_deliveries = count

    @property
    def complete(self):
        return (self.required_deliveries is not None and
                self.delivered == self.required_deliveries)

    @property
    def return_destination(self):
        if not self.delivered:
            raise ValueError('No delivery has finished')
        return 'HOME' if self.complete else 'NEXT_SOURCE'

    def record_successful_drop(self, slot):
        if not isinstance(slot, str) or not slot:
            raise ValueError('Missing storage slot')
        if self.required_deliveries is None or self.complete:
            raise ValueError('No pending surveyed delivery')
        if slot in self.slots_recorded:
            raise ValueError('Duplicate slot in mission')
        self.slots_recorded.add(slot)
        self.delivered += 1
        return self.return_destination
