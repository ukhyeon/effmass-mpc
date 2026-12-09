# Design memo (public repo, 2026-12)
# Role: optional cost breakdown of the executed MPC plan at chosen steps of a lockstep run (sim_diag.py --diag-t).
# In/out: the plan of a feasible step -> <out>_diag.npz (cost terms per sphere and horizon point).
# Why: explains why the optimizer chose a plan without touching the solver; off by default.
"""diag_hook.py - stall (2026-11-24): cost breakdown of the EXECUTED MPC plan at chosen steps of a lockstep sim (sim_diag.py, made by
make_sim.py; goal1/scripts is not changed). Called after the solve of a feasible step with the plan rp2 builds (hq / hqd / ac = the
command + the shifted action sequence, integrated over TRAJ_DT; jerk = finite difference of ac). Nothing of the solver is changed:
  - kinematics: mpc.rollout_fn.compute_kinematics (the batch-1 auxiliary rollout; not the optimizer's hooked rollout)
  - GPU MPC library terms of that rollout, as ArmBase / ArmReacher.cost_fn: bound (joint limits), stop, self collision, scene collision
    (primitive world: cart, keep-out box, floor), goal pose (total, position only, rotation only: vec_weight of the goal cost set to
    zero for the other part and restored), rest = cost_fn total - those (cspace, zero acc / jerk / vel, ...)
  - human terms with the MPC's own warp kernel (MeffChannel._compute_warp) into separate buffers of batch 1: per sphere cost (zone w*ck
    + field, max over shapes), field part, eta, distance, segment; speed-cap cost (MeffChannel.speed_cost)
  - goal error at the measured state (as rp2's switch test): position m, orientation rad, which test fails
  - per robot link: field and zone summed over the horizon; closest human segment / link / distance / eta at h = 0
  - plan direction: ee displacement over the horizon (base frame); scene obstacle clearance (box distance - sphere radius, min over
    spheres and horizon) per scene plate
Every value is the sum over the horizon (as the MPPI cost of one trajectory). Saved as <out>_diag.npz (one row per diag step) at exit."""
import atexit, json
import numpy as np
import torch

ROWS = []; OUT = [None]; INFO = {}


def init(out, scene_json):
    OUT[0] = out
    INFO["plates"] = json.load(open(scene_json)).get("plates", [])
    atexit.register(save)


def save():
    if not ROWS or OUT[0] is None:
        return
    keys = sorted(set().union(*[r.keys() for r in ROWS]))
    np.savez(OUT[0] + "_diag.npz", **{k: np.array([r.get(k, np.nan) for r in ROWS]) for k in keys if not isinstance(ROWS[0].get(k, 0), (dict, list, str))},
             json=np.array(json.dumps([{k: v for k, v in r.items() if isinstance(v, (dict, list, str))} for r in ROWS])))
    print("[diag] %d rows -> %s_diag.npz" % (len(ROWS), OUT[0]), flush=True)


def box_clear(c, r, plate):   # sphere surface distance to an axis-aligned box (plate pose = centre + identity quaternion, dims = sizes)
    p = np.asarray(plate["pose"][:3], float); h = 0.5 * np.asarray(plate["dims"], float); q = np.abs(c - p) - h
    out = np.linalg.norm(np.maximum(q, 0.0), axis=-1) + np.minimum(np.max(q, axis=-1), 0.0)
    return out - r


@torch.no_grad()
def step(G, k, hq, hqd, ac):
    mpc, MEFF, RI, gb, cur, TRAJ = G["mpc"], G["MEFF"], G["RI"], G["gb"], G["cur"], G["TRAJ_DT"]
    from curobo.types.state import JointState
    rf = mpc.rollout_fn; H = hq.shape[0]
    jk = torch.zeros_like(ac); jk[1:] = (ac[1:] - ac[:-1]) / TRAJ[1:, None]
    js = JointState(position=hq.reshape(1, H, -1).contiguous(), velocity=hqd.reshape(1, H, -1).contiguous(), acceleration=ac.reshape(1, H, -1).contiguous(),
                    jerk=jk.reshape(1, H, -1).contiguous(), joint_names=list(mpc.joint_names))
    rf.update_params(gb)   # the batch-1 auxiliary rollout gets the solver's goal (it is only used for kinematics in rp2)
    st = rf.compute_kinematics(js); row = dict(step=int(k), t=float(G["VT"].t))
    o_rf = mpc.solver.optimizers[0].rollout_fn   # weights of the optimizer's rollout for comparison (read only)
    row["w_goal_aux"] = [float(x) for x in torch.as_tensor(rf.goal_cost.weight).reshape(-1)] + [float(x) for x in rf.goal_cost.vec_weight.reshape(-1)]
    row["w_goal_opt"] = [float(x) for x in torch.as_tensor(o_rf.goal_cost.weight).reshape(-1)] + [float(x) for x in o_rf.goal_cost.vec_weight.reshape(-1)]
    # GPU MPC library base terms (ArmBase.cost_fn order)
    gbuf = rf._goal_buffer; names = []
    if rf.bound_cost.enabled:
        names.append(("bound", rf.bound_cost.forward(st.state_seq, gbuf.retract_state, gbuf.batch_retract_state_idx)))
    if rf.cost_cfg.stop_cfg is not None and rf.stop_cost.enabled:
        names.append(("stop", rf.stop_cost.forward(st.state_seq.velocity)))
    if rf.cost_cfg.self_collision_cfg is not None and rf.robot_self_collision_cost.enabled:
        names.append(("self_collision", rf.robot_self_collision_cost.forward(st.robot_spheres)))
    if rf.cost_cfg.primitive_collision_cfg is not None and rf.primitive_collision_cost.enabled:
        names.append(("scene_collision", rf.primitive_collision_cost.forward(st.robot_spheres, env_query_idx=gbuf.batch_world_idx)))
    for n, c in names:
        row["c_" + n] = float(c.sum())
    gc = rf.goal_cost; w0 = gc.vec_weight.clone()
    row["c_goal"] = float(gc.forward(st.ee_pos_seq, st.ee_quat_seq, gbuf).sum())
    gc.vec_weight[0:3] = 0.0; row["c_goal_pos"] = float(gc.forward(st.ee_pos_seq, st.ee_quat_seq, gbuf).sum()); gc.vec_weight.copy_(w0)
    gc.vec_weight[3:6] = 0.0; row["c_goal_rot"] = float(gc.forward(st.ee_pos_seq, st.ee_quat_seq, gbuf).sum()); gc.vec_weight.copy_(w0)
    tot = float(rf.cost_fn(st).sum()); row["c_curobo_total"] = tot
    row["c_rest"] = tot - row["c_goal"] - sum(row["c_" + n] for n, _ in names)
    row["goal_buffer_pos"] = [float(x) for x in gbuf.goal_pose.position.reshape(-1)[:3]]; row["goal_pos"] = [float(x) for x in gb.goal_pose.position.reshape(-1)[:3]]
    # human terms with the MPC kernel, batch 1
    if MEFF is not None:
        S_ = MEFF.S; dev = hq.device; z = lambda *s, dt=torch.float32: torch.zeros(s, dtype=dt, device=dev)
        d = dict(dist=z(1, H, S_), shape=z(1, H, S_, dt=torch.int32), seg=z(1, H, S_, dt=torch.int32), u=z(1, H, S_, 3), mh=z(1, H, S_), mr=z(1, H, S_), mu=z(1, H, S_),
                 cost=z(1, H, S_), eta=z(1, H, S_), kc=z(1, H, S_, dt=torch.int32), fb=z(1, H, S_, dt=torch.int32), vcost=z(1, H), fld=z(1, H, S_))
        if MEFF.hx:
            d["dist"][:, :, MEFF.hx] = 1.0e10
        c = dict(B=1, H=H, Hf=H, h_idx=torch.arange(H, device=dev))
        sph = st.robot_spheres.contiguous(); MEFF._compute_warp(sph, d, c)
        if MEFF.speed_cap:
            MEFF.speed_cost(sph, d, c)
        torch.cuda.synchronize()
        cost = d["cost"][0].cpu().numpy(); fld = d["fld"][0].cpu().numpy(); zone = cost - fld; L = np.asarray(RI.sphere_link)
        row["c_human_zone"] = float(zone.sum()); row["c_human_field"] = float(fld.sum()); row["c_speed_cap"] = float(d["vcost"].sum())
        per = {}
        for s in range(S_):
            n = str(L[s]).replace("fr3v2_1_", ""); e = per.setdefault(n, [0.0, 0.0]); e[0] += float(fld[:, s].sum()); e[1] += float(zone[:, s].sum())
        row["field_by_link"] = {n: round(v[0], 3) for n, v in sorted(per.items(), key=lambda kv: -kv[1][0])}
        row["zone_by_link"] = {n: round(v[1], 3) for n, v in sorted(per.items(), key=lambda kv: -kv[1][1]) if v[1] > 0}
        dd = d["dist"][0, 0].cpu().numpy(); s0 = int(np.argmin(dd))
        row["near_dist"] = float(dd[s0]); row["near_link"] = str(L[s0]).replace("fr3v2_1_", ""); row["near_seg"] = int(d["seg"][0, 0, s0]); row["near_eta"] = float(d["eta"][0, 0, s0])
    # goal error at the measured state (rp2 switch test: 1 cm, 0.05 rad)
    kin = rf.compute_kinematics(cur); ee = kin.ee_pos_seq.reshape(-1, 3)[0]; qq = kin.ee_quat_seq.reshape(-1, 4)[0]
    pe = float(torch.linalg.norm(ee - gb.goal_pose.position.reshape(-1, 3)[0])); qe = float(2 * torch.acos(torch.dot(qq, gb.goal_pose.quaternion.reshape(-1, 4)[0]).abs().clamp(0, 1)))
    row.update(pos_err=pe, rot_err=qe, pos_ok=float(pe <= 0.01), rot_ok=float(qe <= 0.05))
    # plan direction and scene clearance
    eps = st.ee_pos_seq.reshape(H, 3).cpu().numpy(); row["plan_dx"], row["plan_dy"], row["plan_dz"] = [float(x) for x in eps[-1] - eps[0]]
    row["ee_x"], row["ee_y"], row["ee_z"] = [float(x) for x in eps[0]]
    sp = st.robot_spheres.reshape(H, -1, 4).cpu().numpy(); ok = sp[0, :, 3] > 0
    for pl in INFO["plates"]:
        cl = box_clear(sp[:, ok, :3], sp[:, ok, 3], pl); row["clear_" + pl["name"]] = float(cl.min()); row["clear0_" + pl["name"]] = float(cl[0].min())
    ROWS.append(row)
