"""Warehouse slot selection, no ROS dependency."""
GOODS = ('hang_a', 'hang_b')
SLOT_ORDER = {'hang_a': ('A11', 'A21'), 'hang_b': ('B11', 'B21')}

def choose_slot(goods, occupied):
    if goods not in SLOT_ORDER:
        raise ValueError(
            'Unknown goods: ' + str(goods)
        )

    for slot in SLOT_ORDER[goods]:
        if not occupied.get(slot, False):
            return slot

    return None
