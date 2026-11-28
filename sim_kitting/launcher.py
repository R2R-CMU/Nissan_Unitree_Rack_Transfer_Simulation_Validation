"""Open the local operator station, or bring its existing tab back."""

import argparse
import json
import os
import sys
from pathlib import Path
from threading import Thread
import time
from urllib.request import urlopen
import webbrowser


def is_console(url):
    try:
        with urlopen(url + "/api/health", timeout=0.7) as resp:
            state = json.load(resp)
        return (
            isinstance(state, dict)
            and state.get("application") == "r2r-kitting-console"
        )
    except (OSError, ValueError):
        return False


def launch():
    settings=Path.home()/'.local/state/r2r-kitting/whole-body-worker.json'
    if settings.is_file():
        stored=json.loads(settings.read_text())
        for key in ('R2R_WARP_SSH','R2R_WARP_PROJECT','R2R_WARP_PYTHON','R2R_NATIVE_PYTHON','R2R_WARP_SONIC','R2R_BLENDER_PYTHON','R2R_GPU_BLENDER_PYTHON','R2R_RENDER_DEVICE','R2R_WORKCELL_STEP_MS','R2R_WORKCELL_PACE','R2R_TEAM_STATION'):
            if stored.get(key):
                os.environ.setdefault(key,stored[key])
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port", type=int, default=8765)
    p.add_argument("--no-browser", action="store_true")
    args, rest = p.parse_known_args()
    url = f"http://127.0.0.1:{args.port}"
    page = "/bench#operator" if any(x in rest for x in ("--workcell","--transport","--grasp-profile")) else "/whole-body"
    if is_console(url):
        if rest:
            p.error(
                "This port already hosts a simulator. Choose a different --port to start with different settings."
            )
        print(f"Operator console is ready at {url}{page}", flush=True)
        if not args.no_browser:
            webbrowser.open(url + page)
        return
    if sys.platform.startswith("linux") and not os.environ.get("DISPLAY"):
        os.environ.setdefault("MUJOCO_GL", "egl")
    if not args.no_browser:

        def open_when_ready():
            for _ in range(80):
                if is_console(url):
                    webbrowser.open(url + page)
                    return
                time.sleep(0.25)

        Thread(target=open_when_ready, daemon=True).start()
    if os.environ.get('R2R_TEAM_STATION') and args.port in (8765,8770) and page=='/whole-body':
        from .fullstack.local_station import serve_local
        return serve_local(args.port,os.environ['R2R_TEAM_STATION'])
    sys.argv = [sys.argv[0], "--port", str(args.port), *rest]
    from .operator_ui.server import main

    main()


if __name__ == "__main__":
    launch()
