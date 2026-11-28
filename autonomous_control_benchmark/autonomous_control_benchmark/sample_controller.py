#!/usr/bin/env python3
"""Simple baseline controller. Processes CSV rows sequentially without future access."""
import csv, json, math, sys

def f(v,d=0.0):
    try: return float(v)
    except: return d

def b(v): return str(v).lower() in {"1","true","yes"}
def clamp(x,a,z): return max(a,min(z,x))
def wrap(a): return (a+math.pi)%(2*math.pi)-math.pi

obs_path, out_path, config_path = sys.argv[1:4]
with open(config_path,encoding="utf-8") as h: cfg=json.load(h)
fields=["scenario_id","frame_id","timestamp_s","controller_state","selected_track_id","command_valid","command_velocity_x_body_mps","command_velocity_y_body_mps","command_angular_velocity_z_radps","drivetrain_brake","command_launcher_yaw_rad","command_launcher_pitch_rad","command_projectile_speed_mps","command_fire","cancel_fire"]
last_fire=False
with open(obs_path,newline="",encoding="utf-8") as src, open(out_path,"w",newline="",encoding="utf-8") as dst:
    reader=csv.DictReader(src); writer=csv.DictWriter(dst,fieldnames=fields); writer.writeheader()
    for o in reader:
        safe=b(o["system_enabled"]) and not b(o["emergency_stop"])
        candidates=[]
        for i in range(cfg["max_targets"]):
            if b(o.get(f"target_{i}_valid",0)) and f(o.get(f"target_{i}_detection_age_ms"),9999)<=cfg["evaluation"]["max_detection_age_ms"]:
                candidates.append((f(o.get(f"target_{i}_confidence")),i))
        if candidates: _,i=max(candidates)
        else: i=None
        if i is None:
            track=-1; yaw=0; pitch=0; vx=vy=w=0; fire=False; state="SEARCH" if safe else "SAFE_STOP"
        else:
            track=int(f(o[f"target_{i}_track_id"],-1)); tx=f(o[f"target_{i}_x_world_m"]); ty=f(o[f"target_{i}_y_world_m"]); tz=f(o[f"target_{i}_z_world_m"])
            rx=f(o["robot_x_world_m"]); ry=f(o["robot_y_world_m"]); ryaw=f(o["robot_yaw_world_rad"])
            dx,dy=tx-rx,ty-ry; dist=max(.01,math.hypot(dx,dy)); yaw=wrap(math.atan2(dy,dx)-ryaw); pitch=math.atan2(tz,dist)
            vx=clamp(.45*(dist-4.0),-1.5,1.5); vy=clamp(1.2*yaw,-1.0,1.0); w=clamp(1.1*yaw,-1.4,1.4)
            aligned=abs(wrap(f(o["launcher_yaw_rad"])-yaw))<cfg["evaluation"]["valid_aim_error_rad"] and abs(f(o["launcher_pitch_rad"])-pitch)<cfg["evaluation"]["valid_aim_error_rad"]
            fire=safe and b(o["firing_allowed"]) and b(o["fire_ready"]) and aligned and not last_fire
            state="FIRE" if fire else "AIM"
        if not safe or not b(o["movement_allowed"]): vx=vy=w=0
        row={"scenario_id":o["scenario_id"],"frame_id":o["frame_id"],"timestamp_s":o["timestamp_s"],"controller_state":state,"selected_track_id":track,"command_valid":1,
             "command_velocity_x_body_mps":vx,"command_velocity_y_body_mps":vy,"command_angular_velocity_z_radps":w,"drivetrain_brake":int(not safe),
             "command_launcher_yaw_rad":clamp(yaw,cfg["launcher"]["yaw_min_rad"],cfg["launcher"]["yaw_max_rad"]),"command_launcher_pitch_rad":clamp(pitch,cfg["launcher"]["pitch_min_rad"],cfg["launcher"]["pitch_max_rad"]),
             "command_projectile_speed_mps":cfg["launcher"]["default_projectile_speed_mps"],"command_fire":int(fire),"cancel_fire":int(not safe)}
        writer.writerow(row); last_fire=fire
