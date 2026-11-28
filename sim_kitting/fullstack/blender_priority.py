"""Release GPU time between render frames while an operator order is running."""

import time


def interactive_checkpoint(enabled):
    """Throttle lock checks and pause between frames while an operator owns the GPU."""
    if not enabled:
        return lambda: None
    from .interactive_budget import live_orders_active

    next_check = 0.0

    def wait():
        nonlocal next_check
        if time.monotonic() < next_check:
            return
        while live_orders_active():
            time.sleep(0.3)
        next_check = time.monotonic() + 0.3

    return wait
