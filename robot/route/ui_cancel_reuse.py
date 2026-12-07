"""Permit a new user goal only after an ordinary cancellation has stopped."""
import math
def cancelled_session_reusable(reason,cancelled,armed,speed,odom_age,active_status,gate):
    return (reason=='cancelled' and cancelled and armed is False and
            math.isfinite(speed) and speed<=.015 and 0<=odom_age<.25 and
            active_status in (None,4,5,6) and
            gate.get('mode')=='closed' and gate.get('state')=='cancelled')
