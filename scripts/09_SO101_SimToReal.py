"""STEP09 offline. Python 3.10+, standard library. No device access."""
import argparse, csv, hashlib, json, tempfile
from decimal import Decimal
from pathlib import Path

U=10**9
AX=[f"ID{i}_deg" for i in range(1,6)]+["ID6_pt"]
def check(ok,msg):
    if not ok: raise ValueError(msg)

def num(x):
    d=Decimal(str(x))
    check(d.is_finite(),f"Nonfinite value {x}")
    return d

def ticks(x):
    return int(round(num(x)*U))

def val(x):
    return x/U

def read(path):
    with path.open(encoding="utf-8-sig",newline="") as f:
        rows=list(csv.DictReader(f))
    check(rows,f"Empty {path}")
    return rows

def dump(path,obj):
    path.write_text(json.dumps(obj,indent=2,allow_nan=False)+"\n")

def table(path,header,rows):
    with path.open("w",newline="") as f:
        w=csv.writer(f)
        w.writerow(header)
        w.writerows(rows)

def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def feedback(src,out,args,k,q):
    import math
    fp=args.feedback.resolve()
    if fp.is_dir():fp=fp/"feedback.json"
    fb=json.loads(fp.read_text())
    mode=fb["control"]
    check(mode in ("simultaneous","sequential"),"Unknown control")
    name="simultaneous.jsonl" if mode=="simultaneous" else "sequential.json"
    def matches(p):
        return (p/"calibration.json").is_file() and (p/name).is_file() and sha(p/name)==fb["sha256"]
    if args.previous:
        prev=args.previous.resolve()
    else:
        prev=next((p for p in fp.parents if matches(p)),None)
    check(prev and matches(prev),"Specify --previous with the matching original trial directory (SHA256)")
    meta=json.loads((prev/"calibration.json").read_text())
    check(meta["trial"]<args.trial,"Use a NEW trial number greater than feedback trial")
    for f in (name,"timeline.csv","converted_trajectory.csv"):
        check(sha(prev/f)==meta["output_sha256"][f],f"Changed source: {f}")
    for f in ("step05/keyframes.csv","step06/keyframe_gaps.csv","step07/lookup.csv"):
        check(sha(src/f)==meta["source_sha256"][f],f"Different source: {f}")
    old=read(prev/"converted_trajectory.csv")
    tl=read(prev/"timeline.csv")
    check(len(old)==len(q),"Different frame count")
    prior=[[ticks(r["from_start_"+x]) for x in AX] for r in old]
    original=[[a-b for a,b in zip(row,q[0])] for row in q]
    seq=mode=="sequential"
    data=(prev/name).read_text()
    raw=json.loads(data) if seq else [json.loads(x) for x in data.splitlines()]
    trace=[]; ends={}; total=[0]*6
    for row in tl:
        i=int(row["frame"])
        check(row["phase"]==k[i]["phase"],"Phase mismatch")
        stop=int(row["seq_end_exclusive" if seq else "jsonl_line"])
        check(len(trace)<=stop<=len(raw),"Invalid timeline")
        while len(trace)<stop:
            obj=raw[len(trace)]
            d=([ticks(obj["angle"]) if j==obj["id"] else 0 for j in range(1,7)]
               if seq else [ticks(obj[str(j)]) for j in range(1,7)])
            total=[x+y for x,y in zip(total,d)]
            trace.append((i,d,total))
        if row["part"]==row["parts"]:
            check(total==prior[i],"Plan/trajectory mismatch")
            ends[i]=stop
    check(len(trace)==len(raw) and len(ends)==len(q),"Incomplete timeline")
    def vec(a):
        check(len(a)==6,"Six positions required")
        return list(map(ticks,a))
    def sub(a,b):return [x-y for x,y in zip(a,b)]
    def floats(a):return list(map(val,a))
    start,=[e for e in fb["events"] if e["event"]=="start"]
    base=vec(start["baseline"]); actual0=vec(start["actual"])
    reference=None
    obs=src/"step08/measurements.csv"
    if obs.exists():
        first=read(obs)[0]
        reference=[ticks(first["before_"+x]) for x in AX[:5]]+[q[0][5]]
    points=[actual0]; pending=None; rows=[]; errors={}
    for e in fb["events"]:
        if e["event"] not in ("before","after"):continue
        n=len(points)
        check(e["command"]==n and n<=len(trace),"Command sequence mismatch")
        i,d,t=trace[n-1]
        target=[x+y for x,y in zip(base,t)]
        if e["event"]=="before":
            check(pending is None and vec(e["delta"])==d and
                  max(map(abs,sub(target,vec(e["target"]))))<=2,"Recorded command mismatch")
            pending=vec(e["actual"])
            continue
        check(pending is not None,"Missing before")
        a=vec(e["actual"])
        tracking=sub(target,a)
        motion=sub(d,sub(a,pending))
        relative=sub(t,sub(a,actual0))
        errors.setdefault(k[i]["phase"],[]).append(tracking)
        rows.append([n,i,k[i]["phase"],e["time_ns"],*floats(target),*floats(a),
                     *floats(tracking),*floats(motion),*floats(relative)])
        points.append(a); pending=None
    def stats(vals):
        def metric(col):
            v=floats(col)
            return dict(rmse=math.sqrt(sum(x*x for x in v)/len(v)),
                        mean_abs=sum(map(abs,v))/len(v),peak_abs=max(map(abs,v)))
        return {x:metric(c) for x,c in zip(AX,zip(*vals))}
    complete=fb["status"]=="completed" and len(rows)==len(trace) and pending is None
    info=dict(source_trial=meta["trial"],control=mode,feedback_sha256=sha(fp),plan_sha256=fb["sha256"],
              status=fb["status"],complete=complete,commands=len(trace),measured=len(rows),axes=AX,
              hold=floats(base),actual_start=floats(actual0),support_shift=floats(sub(actual0,base)),
              reference=floats(reference) if reference else None,
              start_minus_reference=floats(sub(actual0,reference)) if reference else None,
              initial_ID6_minus_plan_pt=val(actual0[5]-q[0][5]),
              tracking=stats([v for group in errors.values() for v in group]),
              by_phase={p:stats(group) for p,group in errors.items()},
              note="Reference ID1-5 from STEP08, ID6 from STEP07. Errors = planned minus measured. No force or slip sensing.")
    dump(out/"feedback_analysis.json",info)
    table(out/"feedback_errors.csv",["command","frame","phase","time_ns"]+
          [p+x for p in ("target_","after_","tracking_error_","step_error_","relative_error_") for x in AX],rows)
    print("FEEDBACK",mode,len(rows),"/",len(trace),"initial offset",info["start_minus_reference"])
    if not args.apply_feedback:return
    check(complete,"Partial feedback: use --feedback alone for analysis")
    ids={int(s) for s in args.ids.split(",")}
    check(ids and ids<=set(range(1,7)),"--ids must be comma-separated IDs 1..6")
    rate=num(args.rate)
    check(0<rate<=1,"--rate must be in (0,1]")
    offset=[0]*6; changes=[]
    for i,desired in enumerate(original):
        observed=sub(points[ends[i]],actual0)
        err=sub(desired,observed)
        for j in range(6):
            if j+1 in ids and i and desired[j]!=original[i-1][j]:
                offset[j]=prior[i][j]-desired[j]+int(round(rate*err[j]))
        q[i]=[x+y for x,y in zip(q[i],offset)]
        check(0<=q[i][5]<=100*U,f"ID6 corrected position out of range at frame {i}")
        changes.append([i,k[i]["phase"],*floats(desired),*floats(observed),*floats(err),*floats(offset)])
    table(out/"correction.csv",["frame","phase"]+[p+x for p in
          ("original_relative_","measured_relative_","error_","offset_") for x in AX],changes)
    dump(out/"correction_report.json",dict(ids=sorted(ids),rate=float(rate),source_trial=meta["trial"],
         feedback_sha256=info["feedback_sha256"],peak_correction=[max(map(abs,c)) for c in zip(*(r[-6:] for r in changes))],
         method="Selected axes only: previous relative target + rate*(original relative target - measured relative displacement). Hold offset during stationary segments. Unselected axes revert to original. No initial pose correction.",
         hardware_verified=False))
    print("CORRECTED OFFLINE ONLY",sorted(ids),"rate",rate)

def generate(src,out,args):
    files=[src/p for p in ("step05/keyframes.csv","step06/keyframe_gaps.csv","step07/lookup.csv")]
    k,g,lut=map(read,files)
    check(len(k)==len(g),"STEP05/06 length mismatch")
    caps=[int(num(x)*U) for x in [args.max_deg]*5+[args.max_gripper]]
    check(min(caps)>0,"Maximum must be positive (resolution 1e-9)")
    curves={}
    for key in ("opening_point","closing_point"):
        pts=[(num(r["tip_gap_mm"]),num(r[key])) for r in lut if r[key].strip()]
        check(len(pts)>=2 and all(x<z for (x,_),(z,_) in zip(pts,pts[1:])),key)
        curves[key]=pts
    def convert(x,key):
        pts=curves[key]
        for (a,b),(c,d) in zip(pts,pts[1:]):
            if a<=x<=c:return ticks(b+(d-b)*(x-a)/(c-a))
        raise ValueError(f"STEP07 {key}: {x} mm outside measured range; no extrapolation")
    gaps=[num(r["sim_tip_gap_mm"]) for r in g]
    key=next(("opening_point" if x>gaps[0] else "closing_point" for x in gaps if x!=gaps[0]),"opening_point")
    q=[]; times=[]; directions=[]
    for i,(r,s) in enumerate(zip(k,g)):
        t=num(r["time_s"])
        check(t==num(s["time_s"]) and r["phase"]==s["phase"] and
              (r["source_frame"]==s["source_frame"] or num(r["source_frame"])==num(s["source_frame"])) and (not i or t>times[-1]),f"STEP05/06 mismatch at {i}")
        if i and gaps[i]!=gaps[i-1]:
            key="opening_point" if gaps[i]>gaps[i-1] else "closing_point"
        q.append([ticks(r[f"ID{j}_ctrl_deg"]) for j in range(1,6)]+[convert(gaps[i],key)])
        times.append(t); directions.append(key)
    if args.feedback:feedback(src,out,args,k,q)
    seq=[]; timeline=[]; rel=[]; peaks=[0]*6
    with (out/"simultaneous.jsonl").open("w") as stream:
        for i,r in enumerate(k):
            rel.append([x-y for x,y in zip(q[i],q[0])])
            delta=[x-y for x,y in zip(q[i],q[max(0,i-1)])]
            n=max(1,max((abs(x)+c-1)//c for x,c in zip(delta,caps)))
            for m in range(1,n+1):
                d=[x*m//n-x*(m-1)//n for x in delta]
                line={str(j):val(x) for j,x in enumerate(d,1)}
                stream.write(json.dumps(line,allow_nan=False)+"\n")
                begin=len(seq)
                for j,x in enumerate(d):
                    peaks[j]=max(peaks[j],abs(x))
                    if x:seq.append(dict(id=j+1,angle=val(x)))
                t0=times[max(0,i-1)]
                timeline.append([len(timeline)+1,i,r["source_frame"],r["phase"],m,n,
                                 str(t0+(times[i]-t0)*m/n),begin,len(seq)])
    dump(out/"sequential.json",seq)
    table(out/"timeline.csv",["jsonl_line","frame","source_frame","phase","part","parts","time_s",
                              "seq_start_zero_based","seq_end_exclusive"],timeline)
    table(out/"converted_trajectory.csv",["frame","source_frame","phase","time_s","tip_gap_mm","curve",
          *AX,*["from_start_"+a for a in AX]],
          ([i,r["source_frame"],r["phase"],times[i],gaps[i],directions[i],*map(val,q[i]),*map(val,rel[i])]
           for i,r in enumerate(k)))
    # Re-read both formats. Verify command order, every substep and every source endpoint.
    cmds=json.loads((out/"sequential.json").read_text())
    lines=(out/"simultaneous.jsonl").read_text().splitlines()
    check(len(lines)==len(timeline),"Line count")
    total=[0]*6
    for row,line in zip(timeline,lines):
        obj=json.loads(line)
        d=[ticks(obj[str(j)]) for j in range(1,7)]
        check(all(abs(x)<=c for x,c in zip(d,caps)),"Limit exceeded")
        check([(a["id"],ticks(a["angle"])) for a in cmds[row[-2]:row[-1]]]==
              [(j,x) for j,x in enumerate(d,1) if x],"JSON/JSONL mismatch")
        total=[a+b for a,b in zip(total,d)]
        if row[4]==row[5]:check(total==rel[row[1]],f"Endpoint mismatch {row[1]}")
    report=dict(trial=args.trial,frames=len(k),jsonl_lines=len(lines),json_commands=len(cmds),
                max_abs_per_command=list(map(val,peaks)),verified_all_frames=True,
                source_travel=[val(sum(abs(a[j]-b[j]) for a,b in zip(q,q[1:]))) for j in range(6)],
                hardware_verified=False)
    obs=src/"step08/measurements.csv"
    if obs.exists():
        files.append(obs)
        rows=read(obs)
        values=[[ticks(r[p+a]) for a in AX] for r in rows for p in ("before_","after_")]
        low=list(map(min,zip(*values))); high=list(map(max,zip(*values)))
        base=values[0][:5]+[q[0][5]]
        excess=[[max(0,l-b-x,b+x-h) for l,h,b,x in zip(low,high,base,v)] for v in rel]
        report["step08_comparison_only"]=dict(projected_start=list(map(val,base)),
            outside_frames=sum(any(e) for e in excess),max_excess=list(map(val,map(max,zip(*excess)))))
        table(out/"outside_observed.csv",["frame",*AX],([i,*map(val,e)] for i,e in enumerate(excess)))
    dump(out/"calibration.json",dict(trial=args.trial,max_deg=val(caps[0]),max_gripper=val(caps[5]),
         initial_gripper_pt=val(q[0][5]),initial_gap_mm=float(gaps[0]),gain_1_to_5=[1]*5,
         semantics="Relative to previous planned target. Frame 0 is baseline. No positioning command.",
         id6="STEP06 tip gap mapped through STEP07 by direction; unchanged gap retains previous point.",
         order="Frame order, then substep, then ID1..6 for simultaneous ties. Zero deltas omitted in JSON.",
         timing="Source timeline in timeline.csv. Players must handle timing separately.",
         source_sha256={str(p.relative_to(src)):sha(p) for p in files},
         output_sha256={p.name:sha(p) for p in out.iterdir()}))
    dump(out/"calibration_report.json",report)
    print(json.dumps(report,indent=2))
    print("FRAME0 ID6",val(q[0][5]),"pt",gaps[0],"mm")

def main():
    root=Path(__file__).resolve().parents[1]
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--trial",type=int,default=1)
    ap.add_argument("--max-deg",default="5")
    ap.add_argument("--max-gripper",default="5")
    ap.add_argument("--source",type=Path,default=root/"examples")
    ap.add_argument("--replace",action="store_true",help="Replace only the selected generated trial after verification")
    ap.add_argument("--feedback",type=Path,help="feedback.json or containing directory; analysis only by default")
    ap.add_argument("--previous",type=Path,help="Previous trial with commands, calibration and timeline")
    ap.add_argument("--apply-feedback",action="store_true",help="Apply relative endpoint error correction")
    ap.add_argument("--ids",help="Explicit correction axes, e.g. 2,3,4")
    ap.add_argument("--rate",help="Explicit correction fraction, 0 < rate <= 1")
    args=ap.parse_args()
    check(not args.previous or args.feedback,"--previous needs --feedback")
    check(not args.apply_feedback or (args.feedback and args.ids and args.rate),"Correction requires --feedback --ids --rate")
    check(args.apply_feedback or not (args.ids or args.rate),"Use --apply-feedback for --ids/--rate")
    check(args.trial>0,"Positive trial required")
    out=root/"results"/"step09"/f"trial{args.trial:03d}"
    if args.feedback:check(out.resolve() not in args.feedback.resolve().parents and out.resolve()!=args.feedback.resolve(),"Do not overwrite feedback")
    out.parent.mkdir(parents=True,exist_ok=True)
    check(not out.is_symlink() and (not out.exists() or (out.is_dir() and args.replace)),f"Already exists: {out}; use --replace")
    with tempfile.TemporaryDirectory(dir=out.parent) as tmp:
        new=Path(tmp)/"new"; new.mkdir(mode=0o755)
        generate(args.source,new,args)
        old=Path(tmp)/"old"
        if out.exists():out.rename(old)
        try:new.rename(out)
        except BaseException:
            if old.exists():old.rename(out)
            raise
    print("STEP09 OFFLINE COMPLETE",out)
if __name__=="__main__":main()
