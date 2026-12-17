"""The mission's state machine, without any ROS code so it can be tested alone.

IDLE -> LISTENING -> OBJECT_DETECTION -> NAVIGATION -> GRASPING -> SUCCESS
Any step can end in FAILURE. SUCCESS and FAILURE go back to LISTENING.
"""

# state -> {event: (next state, orders to send as (node, order))}
TRANSITIONS = {
    'IDLE': {'ready': ('LISTENING', [])},
    'LISTENING': {'command': ('OBJECT_DETECTION', [('nav', 'search')])},
    'OBJECT_DETECTION': {'found': ('NAVIGATION', [('nav', 'go')])},
    'NAVIGATION': {'nav_done': ('GRASPING', [('arm', 'grasp')]),
                   'nav_failed': ('FAILURE', [])},
    'GRASPING': {'arm_done': ('SUCCESS', []),
                 'arm_failed': ('FAILURE', [('arm', 'home')])},
    'SUCCESS': {'reset': ('LISTENING', [])},
    'FAILURE': {'reset': ('LISTENING', [])},
}

TIMEOUTS = {'OBJECT_DETECTION': 40.0, 'NAVIGATION': 150.0, 'GRASPING': 90.0}   # seconds
RESET_AFTER = 5.0


class Mission:
    def __init__(self):
        self.state = 'IDLE'
        self.since = 0.0

    def event(self, name, now):
        """Handle an event. Events that make no sense in this state are ignored."""
        if name not in TRANSITIONS[self.state]:
            return []
        self.state, orders = TRANSITIONS[self.state][name]
        self.since = now
        return orders

    def tick(self, now):
        """Call regularly: handles time limits."""
        waited = now - self.since
        if self.state in TIMEOUTS and waited > TIMEOUTS[self.state]:
            orders = [('nav', 'stop')]
            if self.state == 'GRASPING':
                orders.append(('arm', 'home'))
            self.state, self.since = 'FAILURE', now
            return orders
        if self.state in ('SUCCESS', 'FAILURE') and waited > RESET_AFTER:
            return self.event('reset', now)
        return []
