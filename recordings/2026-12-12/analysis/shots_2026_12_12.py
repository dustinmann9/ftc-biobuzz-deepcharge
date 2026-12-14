import re, csv, sys
R="/Users/dustin/AndroidStudioProjects/ftc-biobuzz-deepcharge/recordings/2026-12-12/"
S=sys.argv[1]
# ---------- parse transcript ----------
matches=[]; cur=None
for line in open(S+"/shots-2026-12-12-transcript.txt"):
    line=line.rstrip("\n")
    m=re.match(r"^(Q\d+|P\d+)\s*\(([^)]*)\)\s*(?:--\s*(.*))?$",line.strip())
    if m: cur={"match":m.group(1),"tag":m.group(2),"note":m.group(3) or "","raw":""}; matches.append(cur); continue
    if cur and line.strip(): cur["raw"]+=line
def parse_phase(s):
    s=s.replace("."," ")
    groups=[]; g=[]; i=0
    while i<len(s):
        c=s[i]
        if c in "hm": g.append({"r":c,"note":""}); i+=1
        elif c=="(":
            j=s.index(")",i); note=s[i+1:j].strip()
            tgt=g if g else (groups[-1] if groups else None)
            if tgt: tgt[-1]["note"]=note
            i=j+1
        elif c.isspace():
            if g: groups.append(g); g=[]
            i+=1
        else: i+=1
    if g: groups.append(g)
    return groups
for m in matches:
    a,t=m["raw"].split("|")
    m["auto"]=parse_phase(a); m["teleop"]=parse_phase(t)
# ---------- logs ----------
L=[l.rstrip() for f in ["robotControllerLog-1150-to-1353.txt","robotControllerLog-1353-to-1510.txt"] for l in open(R+f,errors="replace") if "DeepCharge" in l]
autow={"Q4":("12:27:44","12:29:30"),"Q11":("13:45:39","13:46:55"),"Q17":("14:22:29","14:24:24"),"Q24":("15:07:23","15:08:44")}
telew={"Q4":[("12:29:37","12:31:39")],"Q11":[("13:46:55","13:49:04")],"Q17":[("14:24:24","14:26:32")],"Q24":[("15:08:45","15:09:38.5"),("15:09:38.5","15:10:51")]}
def inwin(l,a,b): return a<=l[6:18]<=b
def autovolleys(m):
    a,b=autow[m]; vols=[]; v=None
    for l in L:
        if not inwin(l,a,b): continue
        msg=re.sub(r".*DeepCharge: ","",l)
        s=re.match(r"auto shot: (.*?) -> (\d+) in: (\d+) RPM.*hood (\d+) deg",msg)
        if s:
            where=s.group(1)
            place="start wall (preloads)" if where.startswith("x ") else ("scoring-side shooting spot (load 1)" if "load 1" in where else "flower 2 (load 2)")
            v={"time":l[6:18],"place":place,"pose":where,"dist":int(s.group(2)),"rpm":int(s.group(3)),"hood":int(s.group(4)),"balls":[]}; vols.append(v)
        s=re.match(r"auto shot \d+: flywheel (\d+)",msg)
        if s and v: v["balls"].append(int(s.group(1)))
    return vols
def snaps(a,b):
    out=[]
    for l in L:
        if inwin(l,a,b) and "snap dm_teleop" in l:
            d=dict(kv.split("=",1) for kv in l.split() if "=" in kv)
            d["time"]=l[6:18]; out.append(d)
    return out
def presses(m):
    res=[]
    for k,(a,b) in enumerate(telew[m]):
        sn=snaps(a,b); st=None
        for l in L:
            if not inwin(l,a,b): continue
            mm=re.search(r"RUN t=(\d+): shoot (start|end)",l)
            if not mm: continue
            t=int(mm.group(1))
            if mm.group(2)=="start": st=(t,l[6:18])
            elif st:
                inside=[s for s in sn if st[0]-500<=int(s["t"])<=t]
                before=[s for s in sn if int(s["t"])<st[0]]
                res.append({"run":k+1,"t0":st[0],"t1":t,"start":st[1],"dur":(t-st[0])/1000,
                            "snap":inside[0] if inside else (before[-1] if before else None)}); st=None
    return res
# which presses make up each TeleOp group (indexes into presses(); None = can't tell)
MAP={"Q4":[[0],[1],[2],[3],[4],[5],[6],[7]],
     "Q24":[[1],[2,3],[4,5,6],[8,9]]}   # 0 and 7 are 0.2-0.3 s taps with the flywheel at 0
def teleopwindows(m):
    ps=presses(m); out=[]
    for idxs in MAP.get(m,[]):
        sel=[ps[i] for i in idxs]
        out.append({"start":sel[0]["start"],"dur":(sel[-1]["t1"]-sel[0]["t0"])/1000,"snap":sel[0]["snap"]})
    return out, ps
rows=[]
def f(x,d=0):
    try: return f"{float(x):.{d}f}"
    except: return ""
for m in matches:
    mid=m["match"]
    vols=autovolleys(mid) if mid in autow else []
    for gi,g in enumerate(m["auto"]):
        v=vols[gi] if gi<len(vols) else None
        for si,s in enumerate(g):
            rows.append({"match":mid,"phase":"auto","group":gi+1,"shot":si+1,"result":s["r"] or "","note":s["note"],
              "log_time":v["time"] if v else "","place":v["place"] if v else "","logged_pose":v["pose"] if v else "",
              "distance_in":v["dist"] if v else "","target_rpm":v["rpm"] if v else "","hood_deg":v["hood"] if v else "",
              "logged_balls":len(v["balls"]) if v else "","flywheel_at_hit":(v["balls"][si] if v and si<len(v["balls"]) else "")})
    tw,ps=teleopwindows(mid) if mid in telew else ([],[])
    m["ps"]=ps
    real=[g for g in m["teleop"] if g[0]["r"]]
    # pair groups to windows in order (Q24: the note marks the restart)
    for gi,g in enumerate(m["teleop"]):
        w=tw[gi] if gi<len(tw) else None
        for si,s in enumerate(g):
            sn=w["snap"] if w else None
            rows.append({"match":mid,"phase":"teleop","group":gi+1,"shot":si+1,"result":s["r"] or "","note":s["note"],
              "log_time":w["start"] if w else "","press_s":f(w["dur"],1) if w else "",
              "x":f(sn["x"],1) if sn else "","y":f(sn["y"],1) if sn else "","heading":f(sn["heading_deg"]) if sn else "",
              "target_cell":sn.get("target_cell","") if sn else "","distance_in":f(sn.get("track_distance"),1) if sn else "",
              "target_rpm":f(sn.get("target_rpm")) if sn else "","flywheel_rpm":f(sn.get("shooter_rpm_avg")) if sn else "",
              "hood_deg":f(sn.get("target_hood_deg")) if sn else "","rpm_trim":f(sn.get("rpm_trim")) if sn else "",
              "hood_trim":f(sn.get("hood_trim_deg")) if sn else "","light":sn.get("light_shot","") if sn else "",
              "aim_err":f(sn.get("track_aim_error_deg"),1) if sn else "","battery":f(sn.get("battery_v"),2) if sn else ""})
    m["tw"]=tw
# report
for m in matches:
    print(f"\n### {m['match']} ({m['tag']}) {m['note']}")
    print(" auto  :", "  ".join("".join(x['r'] or '' for x in g)+("("+g[-1]['note']+")" if g[-1]['note'] else "") for g in m["auto"]))
    print(" teleop:", "  ".join("".join(x['r'] or '' for x in g)+("("+g[-1]['note']+")" if g[-1]['note'] else "") for g in m["teleop"]))
    if m.get("ps"):
        print(" presses:",len(m["ps"]),"; groups:",len(m["teleop"]),"; mapped" if m["match"] in MAP else "; NOT mapped")
        for w in m["ps"]:
            s=w["snap"] or {}
            print(f"   {w['t0']//1000:>4}s run{w['run']} {w['start']} {w['dur']:.1f}s  x={f(s.get('x'))} y={f(s.get('y'))} cell={s.get('target_cell')} dist={f(s.get('track_distance'),1)} tgt={f(s.get('target_rpm'))} fw={f(s.get('shooter_rpm_avg'))} hood={f(s.get('target_hood_deg'))} trim={f(s.get('rpm_trim'))}/{f(s.get('hood_trim_deg'))} light={s.get('light_shot')} aimerr={f(s.get('track_aim_error_deg'),1)} snap@{s.get('t')}")
keys=["match","phase","group","shot","result","note","log_time","place","logged_pose","press_s","x","y","heading","target_cell","distance_in","target_rpm","flywheel_rpm","flywheel_at_hit","logged_balls","hood_deg","rpm_trim","hood_trim","light","aim_err","battery"]
with open(S+"/shots-2026-12-12.csv","w",newline="") as fh:
    w=csv.DictWriter(fh,fieldnames=keys); w.writeheader()
    for r in rows: w.writerow({k:r.get(k,"") for k in keys})
print("\nrows",len(rows))
