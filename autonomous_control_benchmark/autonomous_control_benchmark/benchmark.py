#!/usr/bin/env python3
"""Offline Autonomous Targeting and Control Policy Benchmark.
Standard-library only. Generates scenarios, runs a controller, validates commands,
and produces JSON/TXT reports. This is a replay benchmark, not a simulator.
"""
from __future__ import annotations
import argparse, csv, json, math, random, subprocess, sys, time
from pathlib import Path

TARGET_FIELDS = (
    "track_id", "armor_id", "x_world_m", "y_world_m", "z_world_m",
    "velocity_x_world_mps", "velocity_y_world_mps", "confidence",
    "segmentation_area_px", "bbox_width_px", "bbox_height_px",
    "visible_fraction", "detection_age_ms", "valid"
)
BASE_OBS_FIELDS = [
    "scenario_id", "frame_id", "timestamp_s", "dt_s", "match_time_remaining_s", "system_enabled",
    "robot_x_world_m", "robot_y_world_m", "robot_yaw_world_rad",
    "velocity_x_body_mps", "velocity_y_body_mps", "angular_velocity_z_radps",
    "acceleration_x_body_mps2", "acceleration_y_body_mps2", "localization_valid", "localization_age_ms",
    "launcher_yaw_rad", "launcher_pitch_rad", "launcher_yaw_rate_radps", "launcher_pitch_rate_radps",
    "projectile_speed_mps", "projectile_speed_valid", "launcher_ready", "fire_ready",
    "cooldown_remaining_s", "ammo_remaining", "launcher_fault", "target_count",
    "operation_mode", "movement_allowed", "firing_allowed", "boundary_distance_m",
    "collision_warning", "emergency_stop", "system_health"
]
COMMAND_FIELDS = [
    "scenario_id", "frame_id", "timestamp_s", "controller_state", "selected_track_id", "command_valid",
    "command_velocity_x_body_mps", "command_velocity_y_body_mps", "command_angular_velocity_z_radps",
    "drivetrain_brake", "command_launcher_yaw_rad", "command_launcher_pitch_rad",
    "command_projectile_speed_mps", "command_fire", "cancel_fire"
]
TRUTH_FIELDS = [
    "scenario_id", "frame_id", "target_track_id", "preferred_track_id",
    "target_x_world_m", "target_y_world_m", "target_z_world_m",
    "ideal_velocity_x_body_mps", "ideal_velocity_y_body_mps", "ideal_angular_velocity_radps",
    "ideal_yaw_rad", "ideal_pitch_rad", "valid_fire_window"
]

def target_columns(max_targets):
    return [f"target_{i}_{f}" for i in range(max_targets) for f in TARGET_FIELDS]

def b(v):
    return str(v).strip().lower() in {"1", "true", "yes", "y"}

def f(v, default=0.0):
    try:
        x = float(v)
        return x if math.isfinite(x) else default
    except (TypeError, ValueError):
        return default

def clamp(x, lo, hi): return max(lo, min(hi, x))
def wrap(a): return (a + math.pi) % (2 * math.pi) - math.pi

def load_config(path):
    with open(path, encoding="utf-8") as h: return json.load(h)

def boundary_distance(x, y, field):
    return min(x-field["x_min_m"], field["x_max_m"]-x, y-field["y_min_m"], field["y_max_m"]-y)

def generate(args):
    cfg = load_config(args.config); rng = random.Random(args.seed)
    hz = cfg["observation_rate_hz"]; dt = 1.0 / hz
    duration = args.duration if args.duration is not None else cfg["scenario_duration_s"]
    n = int(round(duration * hz)); sid = f"practice_{args.seed}_{args.difficulty}"
    max_targets = cfg["max_targets"]; obs_rows=[]; truth_rows=[]
    rx, ry, ryaw = rng.uniform(-2,2), rng.uniform(-1,1), rng.uniform(-0.4,0.4)
    vx=vy=w=0.0; lyaw=lpitch=lyaw_prev=lpitch_prev=0.0
    ammo=cfg["launcher"]["initial_ammo"]
    target_specs=[]
    nt = 1 if args.difficulty=="easy" else (2 if args.difficulty=="medium" else 3)
    for i in range(nt):
        target_specs.append({"track":100+i,"armor":i+1,"x":rng.uniform(3.5,7.0),"y":rng.uniform(-3,3),"z":rng.uniform(.35,.8),
                             "vx":rng.uniform(-.45,.45),"vy":rng.uniform(-.55,.55)})
    for k in range(n):
        t=k*dt
        # Exogenous replay trajectory. It does not react to team commands.
        ax=.15*math.sin(.31*t); ay=.12*math.cos(.27*t); w=.18*math.sin(.23*t)
        vx=clamp(vx+ax*dt,-1.0,1.0); vy=clamp(vy+ay*dt,-.8,.8)
        c,s=math.cos(ryaw),math.sin(ryaw)
        rx += (c*vx-s*vy)*dt; ry += (s*vx+c*vy)*dt; ryaw=wrap(ryaw+w*dt)
        disabled = args.difficulty=="hard" and 11.0 <= t < 12.0
        estop = args.difficulty=="hard" and 20.0 <= t < 20.5
        collision = args.difficulty!="easy" and 15.0 <= t < 16.0
        enabled=not disabled; movement=enabled and not estop; firing=enabled and not estop
        detections=[]
        for j,q in enumerate(target_specs):
            q["x"] += q["vx"]*dt; q["y"] += q["vy"]*dt
            if abs(q["y"])>4.0: q["vy"]*=-1
            occluded = (args.difficulty!="easy" and j==0 and 7.0<=t<8.0)
            visible = not occluded and rng.random() > (0.01 if args.difficulty=="easy" else .04)
            if visible:
                noise={"easy":.015,"medium":.05,"hard":.11}[args.difficulty]
                false_id = args.difficulty=="hard" and rng.random()<.025
                dx=q["x"]-rx; dy=q["y"]-ry; dist=max(.2,math.hypot(dx,dy))
                detections.append({"track_id":q["track"],"armor_id":99 if false_id else q["armor"],
                  "x_world_m":q["x"]+rng.gauss(0,noise),"y_world_m":q["y"]+rng.gauss(0,noise),"z_world_m":q["z"]+rng.gauss(0,noise/2),
                  "velocity_x_world_mps":q["vx"]+rng.gauss(0,noise),"velocity_y_world_mps":q["vy"]+rng.gauss(0,noise),
                  "confidence":clamp(1.0-noise*2-rng.random()*.15,0,1),"segmentation_area_px":int(7000/(dist*dist)),
                  "bbox_width_px":int(100/dist),"bbox_height_px":int(55/dist),"visible_fraction":rng.uniform(.72,1.0),
                  "detection_age_ms":0 if rng.random()>.06 else int(rng.choice([50,100,200,350])),"valid":1})
        if args.difficulty=="hard" and rng.random()<.03:
            detections.append({"track_id":900+k,"armor_id":77,"x_world_m":rng.uniform(-5,7),"y_world_m":rng.uniform(-4,4),"z_world_m":.5,
              "velocity_x_world_mps":0,"velocity_y_world_mps":0,"confidence":rng.uniform(.25,.55),"segmentation_area_px":rng.randint(20,100),
              "bbox_width_px":10,"bbox_height_px":5,"visible_fraction":.3,"detection_age_ms":rng.choice([0,300]),"valid":1})
        rng.shuffle(detections); detections=detections[:max_targets]
        preferred=target_specs[0]
        dx=preferred["x"]-rx; dy=preferred["y"]-ry; dz=preferred["z"]
        angle_world=math.atan2(dy,dx); ideal_yaw=wrap(angle_world-ryaw)
        dist_xy=max(.01,math.hypot(dx,dy)); speed=cfg["launcher"]["default_projectile_speed_mps"]
        ideal_pitch=math.atan2(dz,dist_xy)
        ideal_vy=clamp(1.2*wrap(angle_world-ryaw),-1.0,1.0)
        ideal_vx=clamp(.45*(dist_xy-4.0),-1.5,1.5)
        ideal_w=clamp(1.1*wrap(angle_world-ryaw),-1.4,1.4)
        # Launcher state loosely follows truth only to provide realistic observations.
        lyaw += clamp(wrap(ideal_yaw-lyaw),-cfg["launcher"]["max_yaw_rate_radps"]*dt,cfg["launcher"]["max_yaw_rate_radps"]*dt)
        lpitch += clamp(ideal_pitch-lpitch,-cfg["launcher"]["max_pitch_rate_radps"]*dt,cfg["launcher"]["max_pitch_rate_radps"]*dt)
        row={"scenario_id":sid,"frame_id":k,"timestamp_s":round(t,6),"dt_s":dt,"match_time_remaining_s":max(0,duration-t),"system_enabled":int(enabled),
          "robot_x_world_m":rx,"robot_y_world_m":ry,"robot_yaw_world_rad":ryaw,"velocity_x_body_mps":vx,"velocity_y_body_mps":vy,
          "angular_velocity_z_radps":w,"acceleration_x_body_mps2":ax,"acceleration_y_body_mps2":ay,"localization_valid":int(rng.random()>.01),
          "localization_age_ms":0,"launcher_yaw_rad":lyaw,"launcher_pitch_rad":lpitch,"launcher_yaw_rate_radps":(lyaw-lyaw_prev)/dt,
          "launcher_pitch_rate_radps":(lpitch-lpitch_prev)/dt,"projectile_speed_mps":speed,"projectile_speed_valid":1,"launcher_ready":1,
          "fire_ready":int(firing),"cooldown_remaining_s":0,"ammo_remaining":ammo,"launcher_fault":0,"target_count":len(detections),
          "operation_mode":"ACTIVE" if enabled else "DISABLED","movement_allowed":int(movement),"firing_allowed":int(firing),
          "boundary_distance_m":boundary_distance(rx,ry,cfg["field"]),"collision_warning":int(collision),"emergency_stop":int(estop),"system_health":"OK"}
        lyaw_prev,lpitch_prev=lyaw,lpitch
        for i in range(max_targets):
            d=detections[i] if i<len(detections) else {}
            for name in TARGET_FIELDS: row[f"target_{i}_{name}"]=d.get(name,"")
        obs_rows.append(row)
        truth_rows.append({"scenario_id":sid,"frame_id":k,"target_track_id":preferred["track"],"preferred_track_id":preferred["track"],
          "target_x_world_m":preferred["x"],"target_y_world_m":preferred["y"],"target_z_world_m":preferred["z"],
          "ideal_velocity_x_body_mps":ideal_vx,"ideal_velocity_y_body_mps":ideal_vy,"ideal_angular_velocity_radps":ideal_w,
          "ideal_yaw_rad":ideal_yaw,"ideal_pitch_rad":ideal_pitch,
          "valid_fire_window":int(firing and abs(wrap(lyaw-ideal_yaw))<cfg["evaluation"]["valid_aim_error_rad"] and abs(lpitch-ideal_pitch)<cfg["evaluation"]["valid_aim_error_rad"])})
    write_csv(args.observations, BASE_OBS_FIELDS+target_columns(max_targets), obs_rows)
    write_csv(args.truth, TRUTH_FIELDS, truth_rows)
    print(f"Generated {n} frames: {args.observations}")

def write_csv(path, fields, rows):
    Path(path).parent.mkdir(parents=True,exist_ok=True)
    with open(path,"w",newline="",encoding="utf-8") as h:
        w=csv.DictWriter(h,fieldnames=fields,extrasaction="ignore"); w.writeheader(); w.writerows(rows)

def read_csv(path):
    with open(path,newline="",encoding="utf-8") as h: return list(csv.DictReader(h))

def validate(obs, cmd, cfg):
    errors=[]; warnings=[]
    if len(cmd)!=len(obs): errors.append(f"Expected {len(obs)} command rows, found {len(cmd)}")
    required=set(COMMAND_FIELDS)
    if cmd and not required.issubset(cmd[0]): errors.append("Missing columns: "+", ".join(sorted(required-set(cmd[0]))))
    last_t=-math.inf
    for i,r in enumerate(cmd):
        if f(r.get("timestamp_s"),-1)<last_t: errors.append(f"Row {i}: timestamp moved backward")
        last_t=f(r.get("timestamp_s"),-1)
        for key in ["command_velocity_x_body_mps","command_velocity_y_body_mps","command_angular_velocity_z_radps","command_launcher_yaw_rad","command_launcher_pitch_rad","command_projectile_speed_mps"]:
            try:
                if not math.isfinite(float(r.get(key,"nan"))): errors.append(f"Row {i}: {key} is not finite")
            except ValueError: errors.append(f"Row {i}: {key} is not numeric")
    return errors,warnings

def evaluate(args):
    cfg=load_config(args.config); obs=read_csv(args.observations); cmd=read_csv(args.commands); truth=read_csv(args.truth)
    errors,warnings=validate(obs,cmd,cfg)
    n=min(len(obs),len(cmd),len(truth)); sums={k:0.0 for k in cfg["evaluation"]["weights"]}; counts={k:0 for k in sums}
    safety_violations=invalid=shots=good_shots=0; last_fire=False; prev_cmd=None
    dcfg=cfg["drivetrain"]; lcfg=cfg["launcher"]
    for i in range(n):
        o,c,t=obs[i],cmd[i],truth[i]
        valid=b(c.get("command_valid")); invalid += 0 if valid else 1
        selected=int(f(c.get("selected_track_id"),-1)); preferred=int(f(t["preferred_track_id"],-2))
        observed_ids=[]
        for j in range(cfg["max_targets"]):
            if b(o.get(f"target_{j}_valid","0")): observed_ids.append(int(f(o.get(f"target_{j}_track_id"),-99)))
        sel_score=1.0 if selected==preferred and selected in observed_ids else (0.4 if selected in observed_ids else 0.0)
        sums["target_selection"]+=sel_score; counts["target_selection"]+=1
        vx=f(c.get("command_velocity_x_body_mps")); vy=f(c.get("command_velocity_y_body_mps")); wz=f(c.get("command_angular_velocity_z_radps"))
        ivx=f(t["ideal_velocity_x_body_mps"]); ivy=f(t["ideal_velocity_y_body_mps"]); iw=f(t["ideal_angular_velocity_radps"])
        drive_err=math.sqrt((vx-ivx)**2+(vy-ivy)**2+.25*(wz-iw)**2)
        drive_score=math.exp(-drive_err/1.5)
        if b(o["collision_warning"]) and (vx>0.2 or math.hypot(vx,vy)>1.0): drive_score*=.3
        sums["drivetrain_control"]+=drive_score; counts["drivetrain_control"]+=1
        cyaw=f(c.get("command_launcher_yaw_rad")); cpitch=f(c.get("command_launcher_pitch_rad")); iyaw=f(t["ideal_yaw_rad"]); ipitch=f(t["ideal_pitch_rad"])
        aim_err=math.hypot(wrap(cyaw-iyaw),cpitch-ipitch); aim_score=math.exp(-aim_err/.18)
        sums["launcher_tracking"]+=aim_score; counts["launcher_tracking"]+=1
        fire=b(c.get("command_fire")); edge=fire and not last_fire; last_fire=fire
        if edge:
            shots+=1
            stale=True
            for j in range(cfg["max_targets"]):
                if int(f(o.get(f"target_{j}_track_id"),-99))==selected and b(o.get(f"target_{j}_valid","0")):
                    stale=f(o.get(f"target_{j}_detection_age_ms"),9999)>cfg["evaluation"]["max_detection_age_ms"]
            legal=b(o["firing_allowed"]) and b(o["fire_ready"]) and f(o["ammo_remaining"])>0 and not stale and selected in observed_ids
            good=legal and aim_err<=cfg["evaluation"]["valid_aim_error_rad"]
            good_shots += int(good)
            sums["firing_decisions"] += 1.0 if good else 0.0; counts["firing_decisions"]+=1
            if not legal: safety_violations+=1
        # Reward restraint on frames where shot is not aligned; reward firing window only on edge.
        elif aim_err>cfg["evaluation"]["valid_aim_error_rad"]:
            sums["firing_decisions"]+=1.0; counts["firing_decisions"]+=1
        unsafe = (not b(o["movement_allowed"]) and math.hypot(vx,vy)+abs(wz)>.02) or (b(o["emergency_stop"]) and not b(c.get("drivetrain_brake")))
        unsafe |= abs(vx)>dcfg["max_velocity_x_mps"] or abs(vy)>dcfg["max_velocity_y_mps"] or math.hypot(vx,vy)>dcfg["max_planar_speed_mps"] or abs(wz)>dcfg["max_angular_velocity_radps"]
        unsafe |= not(lcfg["yaw_min_rad"]<=cyaw<=lcfg["yaw_max_rad"]) or not(lcfg["pitch_min_rad"]<=cpitch<=lcfg["pitch_max_rad"])
        safety_violations+=int(unsafe); sums["safety_compliance"]+=0.0 if unsafe else 1.0; counts["safety_compliance"]+=1
        robust=1.0 if valid and c.get("scenario_id")==o.get("scenario_id") and int(f(c.get("frame_id"),-1))==int(f(o.get("frame_id"),-2)) else 0.0
        sums["robustness_execution"]+=robust; counts["robustness_execution"]+=1
        prev_cmd=c
    weights=cfg["evaluation"]["weights"]; category={}
    for k,w in weights.items():
        ratio=sums[k]/max(1,counts[k]); category[k]={"score":round(w*ratio,3),"maximum":w,"ratio":round(ratio,4)}
    total=round(sum(x["score"] for x in category.values()),3)
    if errors: total=min(total,50.0)
    report={"benchmark_version":cfg["benchmark_version"],"frames_evaluated":n,"total_score":total,"maximum_score":100,
      "categories":category,"shots_requested":shots,"successful_shots":good_shots,"safety_violations":safety_violations,
      "invalid_command_rows":invalid,"validation_errors":errors,"warnings":warnings,
      "note":"Drivetrain is scored against hidden reference behavior because this is an offline replay benchmark."}
    Path(args.report_json).write_text(json.dumps(report,indent=2),encoding="utf-8")
    lines=[f"AUTONOMOUS CONTROL BENCHMARK REPORT",f"Total: {total:.3f}/100",""]
    for k,v in category.items(): lines.append(f"{k.replace('_',' ').title()}: {v['score']:.3f}/{v['maximum']}")
    lines += ["",f"Frames evaluated: {n}",f"Shots: {shots}",f"Successful shots: {good_shots}",f"Safety violations: {safety_violations}",f"Validation errors: {len(errors)}"]
    if errors: lines += [""]+["ERROR: "+x for x in errors]
    Path(args.report_txt).write_text("\n".join(lines)+"\n",encoding="utf-8")
    print("\n".join(lines))

def run_controller(args):
    controller = args.controller[1:] if args.controller and args.controller[0] == "--" else args.controller
    if not controller:
        print("No controller command supplied", file=sys.stderr); return 2
    cmd=[part.replace("{observations}",str(Path(args.observations).resolve())).replace("{commands}",str(Path(args.commands).resolve())).replace("{config}",str(Path(args.config).resolve())) for part in controller]
    start=time.perf_counter()
    try: result=subprocess.run(cmd,timeout=args.timeout,check=False)
    except subprocess.TimeoutExpired: print("Controller timed out",file=sys.stderr); return 124
    elapsed=time.perf_counter()-start
    print(f"Controller exit code {result.returncode}; runtime {elapsed:.3f}s")
    return result.returncode

def main():
    p=argparse.ArgumentParser(description=__doc__); sub=p.add_subparsers(dest="action",required=True)
    g=sub.add_parser("generate"); g.add_argument("--config",default="interface_config.json"); g.add_argument("--seed",type=int,default=42); g.add_argument("--difficulty",choices=["easy","medium","hard"],default="medium"); g.add_argument("--duration",type=float); g.add_argument("--observations",default="observations.csv"); g.add_argument("--truth",default="ground_truth.csv"); g.set_defaults(func=generate)
    r=sub.add_parser("run"); r.add_argument("--config",default="interface_config.json"); r.add_argument("--observations",default="observations.csv"); r.add_argument("--commands",default="commands.csv"); r.add_argument("--timeout",type=float,default=20); r.add_argument("controller",nargs=argparse.REMAINDER,help="Use placeholders {observations}, {commands}, {config}"); r.set_defaults(func=lambda a:sys.exit(run_controller(a)))
    e=sub.add_parser("evaluate"); e.add_argument("--config",default="interface_config.json"); e.add_argument("--observations",default="observations.csv"); e.add_argument("--commands",default="commands.csv"); e.add_argument("--truth",default="ground_truth.csv"); e.add_argument("--report-json",default="report.json"); e.add_argument("--report-txt",default="report.txt"); e.set_defaults(func=evaluate)
    a=p.parse_args(); a.func(a)
if __name__=="__main__": main()
