#!/usr/bin/env python3
"""Exercise start, pause, resume, stop, E-stop and published state over the operator API."""
from __future__ import annotations
import argparse
import json
from pathlib import Path
import selectors
import signal
import subprocess
import sys
import tempfile
import time
from urllib.error import HTTPError
from urllib.request import Request, urlopen

HERE=Path(__file__).resolve().parent
ROOT=HERE.parent.parent


def get(url,path="/api/state"):
    with urlopen(url+path,timeout=6) as response:
        return json.load(response)


def command(url, action, **args):
    body=json.dumps({"action":action,**args}).encode()
    req=Request(url+"/api/command",data=body,headers={"Content-Type":"application/json"},method="POST")
    started=time.perf_counter()
    with urlopen(req, timeout=12) as response:
        data=json.load(response)
    return data, time.perf_counter()-started


def check(url, count):
    rows=[]
    for i in range(count):
        command(url,"clear_queue")
        command(url,"add",part=("air_duct","a_pillar_trim","sill_trim")[i%3],seed=173+i,
                source_slot=i%3,target_slot=(i+1)%3)
        for action,expected,internal in [
                ("start","running","running"), ("pause","paused","paused"),
                ("resume","running","running"),
                ("estop" if i%2 else "stop","estop" if i%2 else "stopped","estopped" if i%2 else "stopped")]:
            if action in ("pause","estop","stop"):
                deadline=time.monotonic()+1.
                while get(url)["sim_time"] < .15 and time.monotonic()<deadline:time.sleep(.015)
            entered=time.perf_counter()
            reply,elapsed=command(url,action)
            # Observe independent GET; never use the command response alone to infer displayed state.
            until=time.perf_counter()+2.2
            while True:
                state=get(url)
                if state.get("status")==expected or time.perf_counter()>=until:break
                time.sleep(.015)
            wall=time.perf_counter()-entered
            engine=state.get("simulation",{})
            rows.append({"trial":i+1,"action":action,"expected":expected,"display_state":state.get("status"),
                         "expected_engine":internal,"engine_state":engine.get("status"),
                         "phase":state.get("phase"),"simulation_s":state.get("sim_time"),
                         "ack_wall_s":elapsed,"published_wall_s":wall,
                         "ack_state_matches":reply.get("status")==expected,
                         "correct_within_2s":state.get("status")==expected and engine.get("status")==internal and wall<=2})
        if i%2:
            try:
                command(url,"resume")
                protected=False
            except HTTPError:
                protected=get(url).get("status")=="estop"
            rows[-1]["resume_blocked_by_latch"]=protected
            command(url,"reset_estop")
    return rows


def terminal_states(url):
    rows=[]
    for fault,external,internal in [(None,"complete","completed"),("drop","attention","needs_operator")]:
        command(url,"clear_queue")
        command(url,"add",part="air_duct",seed=9,source_slot=1,target_slot=0,fault=fault)
        command(url,"start")
        deadline=time.monotonic()+60
        samples=[]
        previous=time.monotonic()
        while time.monotonic()<deadline:
            state=get(url)
            t=time.monotonic()
            engine=state["simulation"]
            samples.append((state["status"],engine["status"]))
            if engine["status"] in ("completed","needs_operator","stopped"):
                break
            previous=t
            time.sleep(.07)
        maximum_age=t-previous
        rows.append({"fault":fault,"display_state":samples[-1][0],"engine_state":samples[-1][1],
                     "prior_poll_to_publication_wall_s":maximum_age,
                     "simulated_s":state["sim_time"],"polls":len(samples),"poll_interval_s":.07,
                     "correct_within_2s":samples[-1]==(external,internal) and maximum_age<=2})
    return rows


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--workcell",choices=("bench","industrial"),default="industrial")
    ap.add_argument("--count",type=int,default=12)
    ap.add_argument("--output",type=Path,default=HERE/"results"/"http.json")
    args=ap.parse_args()
    if args.count<2:ap.error("count must include both ordinary and emergency stops")
    with tempfile.TemporaryDirectory(prefix="r2r-eval-console-") as temporary:
        # Isolated state and loopback-only ephemeral port avoid interfering with a user's operator session.
        proc=subprocess.Popen([sys.executable,"-u","-m","sim_kitting.operator_ui.server","--port","0",
                               "--workcell",args.workcell,"--speed","1","--no-render","--state-dir",temporary],
                               cwd=ROOT,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
        try:
            with selectors.DefaultSelector() as poll:
                poll.register(proc.stdout,selectors.EVENT_READ)
                start=time.monotonic()
                output=[]
                while time.monotonic()-start<90:
                    if not poll.select(timeout=1):continue
                    line=proc.stdout.readline()
                    if not line and proc.poll() is not None:break
                    output.append(line.rstrip())
                    if "http://127.0.0.1:" in line:
                        base="http://127.0.0.1:"+line.split("http://127.0.0.1:",1)[1].split("/")[0]
                        break
                else:
                    raise RuntimeError("Isolated server did not become ready")
                if not any("http://127.0.0.1:" in h for h in output):
                    raise RuntimeError("Server startup failed: "+" | ".join(output[-6:]))
            rows=check(base,args.count)
            terminal=terminal_states(base)
        finally:
            proc.send_signal(signal.SIGINT) if proc.poll() is None else None
            try:proc.wait(4)
            except subprocess.TimeoutExpired:proc.kill();proc.wait()
    data={"workcell":args.workcell,"method":"Loopback POST acknowledgement followed by a fresh GET; server --speed 1 --no-render. Timings include local networking. Browser paint is outside this clock.",
          "n":len(rows),"correct_within_2s":sum(r["correct_within_2s"] for r in rows),
          "max_published_wall_s":max(r['published_wall_s'] for r in rows),"samples":rows,
          "autonomous_endpoints":terminal}
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(data,indent=2,allow_nan=False)+"\n")
    print({k:v for k,v in data.items() if k!="samples"})

if __name__=="__main__":main()
