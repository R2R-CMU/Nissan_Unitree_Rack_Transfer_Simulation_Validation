"""Give interactive orders priority over our offline video encoders on the shared GPU."""
import atexit
import fcntl
from pathlib import Path


def marker_dir():
    return Path.home()/'.cache/reel-to-real/interactive-orders'


def enter_live_order(run):
    directory=marker_dir()
    directory.mkdir(parents=True, exist_ok=True)
    marker=directory/(run+'.live')
    handle=marker.open('a')
    fcntl.flock(handle, fcntl.LOCK_EX)
    def release():
        if handle.closed:return
        marker.unlink(missing_ok=True)
        handle.close()
    atexit.register(release)
    return release


def live_orders_active():
    for marker in marker_dir().glob('*.live'):
        try:
            with marker.open('r') as handle:
                try:fcntl.flock(handle, fcntl.LOCK_SH|fcntl.LOCK_NB)
                except BlockingIOError:return True
        except FileNotFoundError:
            continue
    return False
