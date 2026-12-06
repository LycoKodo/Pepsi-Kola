"""What a vertical tracking wheel that stops turning does to a closeSide-like route (loader <-> goal 2 cycles).
Runs the real LemLib in tb_live with --vert-stuck windows and prints, at each visit to the loader and to goal 2,
the pose error and how far the real robot is from where the clean run put it. make -C tools/sim first."""
import subprocess, json, csv, math, sys, os, tempfile
HERE=os.path.dirname(os.path.abspath(__file__))
TB=os.path.join(HERE,"build","live","tb_live")
BASE=[TB,"--route",os.path.join(HERE,"routes","closeside_cycle.txt"),"--odom-offsets","-0.42:-3.78","--set","VERT_OFFSET=-0.42","--set","HORIZ_OFFSET=-3.78"]
def run(name, stuck):
    args=BASE+["--csv",os.path.join(tempfile.gettempdir(),name+".csv"),"--summary-json"]
    for s in stuck: args+=["--vert-stuck",s]
    js=json.loads(subprocess.run(args,capture_output=True,text=True,check=True).stdout)
    rows=list(csv.DictReader(open(os.path.join(tempfile.gettempdir(),name+".csv"))))
    ends={}
    for st in js["step_list"]:
        # last tick at or before the step's end
        t=st["end_ms"]; r=min(rows,key=lambda r:abs(int(r["t_ms"])-t))
        ends[st["n"]]=(float(r["true_x"]),float(r["true_y"]),float(r["pose_x"]),float(r["pose_y"]),st["end_ms"]-st["start_ms"],st.get("timed_out",False))
    return js,ends
turns=[2]+[10+8*c for c in range(4)]
drivein=[11+8*c for c in range(4)]
backoff=[9+8*c for c in range(4)]
loader=[3]+drivein
goal=[7+8*c for c in range(4)]
S={
 "clean":[],
 "A turns only (lift down through each turn)":[f"s{n}:0:-1" for n in turns],
 "B first 300 ms of each drive in to the loader":[f"s{n}:0:300" for n in drivein],
 "C turns + first 300 ms of the drive in":[f"s{n}:0:-1" for n in turns]+[f"s{n}:0:300" for n in drivein],
 "D C + back-up off goal 2 from 250 ms on":[f"s{n}:0:-1" for n in turns]+[f"s{n}:0:300" for n in drivein]+[f"s{n}:250:-1" for n in backoff],
 "E same as D, wheel dragging (reads half)":[f"s{n}:0:-1:0.5" for n in turns]+[f"s{n}:0:300:0.5" for n in drivein]+[f"s{n}:250:-1:0.5" for n in backoff],
 "F pin 5 leg only: back-up from 600 ms, turn, whole drive in":["s1:600:-1","s2:0:-1","s3:0:-1"],
 "G one 100 ms jam at cruise in one drive in (step 11 at 500 ms)":["s11:500:100"],
 "H one jam through one whole turn (step 10)":["s10:0:-1"],
}
_,clean=run("clean",[])
for name,stuck in S.items():
    js,e=run("r",stuck)
    print(f"\n== {name}   (route {js['duration_ms']/1000:.1f} s, timeouts {js['timeouts']})")
    print("   at the loader: pose error (in) | real robot vs the clean run (in)")
    for k,n in enumerate(loader):
        tx,ty,px,py,ms,to=e[n]; cx,cy=clean[n][0],clean[n][1]
        print(f"     visit {k+1}: pose-truth ({px-tx:+6.2f},{py-ty:+6.2f}) = {math.hypot(px-tx,py-ty):5.2f} | real ({tx-cx:+6.2f},{ty-cy:+6.2f}) = {math.hypot(tx-cx,ty-cy):5.2f}{'  TIMED OUT' if to else ''}")
    print("   at goal 2:")
    for k,n in enumerate(goal):
        tx,ty,px,py,ms,to=e[n]; cx,cy=clean[n][0],clean[n][1]
        print(f"     visit {k+1}: pose-truth ({px-tx:+6.2f},{py-ty:+6.2f}) = {math.hypot(px-tx,py-ty):5.2f} | real ({tx-cx:+6.2f},{ty-cy:+6.2f}) = {math.hypot(tx-cx,ty-cy):5.2f}{'  TIMED OUT' if to else ''}")
