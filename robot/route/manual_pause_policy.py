"""Only classified controller stops may be acknowledged by an operator.
A pause never authorizes motion; resuming still needs fresh stopped feedback,
healthy sensors, owner checks, a checked plan, and a fresh neutral handshake.
"""
SOFT_STOPS=frozenset(('raw_overspeed','yaw_overspeed','no_progress','yaw_no_progress'))

def is_soft_stop(reason):return reason in SOFT_STOPS

# Recorded stop feedback takes about 3.5s including the 0.5s settled hold.
# This is a stop-confirmation deadline, never additional motion time.
STOP_CONFIRM_TIMEOUT=5.0
