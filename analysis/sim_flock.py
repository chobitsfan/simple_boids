"""2D (horizontal) closed-loop sim of a flock: one scripted leader and N wingmen, each
running the real BoidsNode with its own response, four cameras and the ArduCopter yaw chain.

Cameras: four per drone at 0/90/180/270 deg, +-40 deg each (10 deg blind wedges at
+-45 and +-135), each publishing its own detections at 21 Hz (staggered, empty arrays
too), 0.04 s image delay, 1 cm noise, range --range. Every drone carries markers on all
sides, so a drone inside a camera's view and range is detected.
Wingman: the FC turns each body-frame command into a world velocity at receipt; per body
axis a first-order lag + delay; gusts (OU velocity disturbance); fc_vel 20 Hz, 0.06 s.
Yaw: relative heading steps -> autoyaw slew (ATC_RATE_WPY_MAX) -> accel-limited shaper.
Ids: leader 2, wingmen 3, 4, ...

usage: sim_flock.py [--node FILE] [--wingmen N] [--range M] [--seeds K] [attr=value ...]
  Runs each scenario with the node as given and with the overrides (node attributes,
  e.g. yaw_gain=0 to hold heading), and prints per run:
  closest approach between any two drones, share of time a wingman sees no neighbor,
  share of (wingman, neighbor) time unseen and inside a blind wedge, watchdog stops,
  and heading turned.
"""
import sys, numpy as np, rclpy
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import TwistStamped
from replay import node_class, node_timer

class Clock:
    t = 0.0
    def now(self):
        c = self
        class N: nanoseconds = int(c.t * 1e9)
        return N()

def wrap(a): return (a + np.pi) % (2 * np.pi) - np.pi
def R(p): c, s = np.cos(p), np.sin(p); return np.array([[c, -s], [s, c]])
CAM = np.radians([0.0, 90.0, 180.0, 270.0]); HALF = np.radians(40.0)

def seen_by(rel_body, rng_max):
    """camera index that sees a body-frame offset, or -1"""
    if np.linalg.norm(rel_body) > rng_max: return -1
    b = np.arctan2(rel_body[1], rel_body[0])
    for k, a in enumerate(CAM):
        if abs(wrap(b - a)) < HALF: return k
    return -1

def in_wedge(rel_body):
    b = np.degrees(np.arctan2(rel_body[1], rel_body[0]))
    return abs((b % 90.0) - 45.0) < 5.0

class Leader:
    """velocity schedule [(t_start, vx, vy)], smoothed by a first-order lag (human pilot)"""
    def __init__(self, sched, tau=0.7):
        self.sched, self.tau, self.p, self.v = sched, tau, np.zeros(2), np.zeros(2)
    def step(self, t, dt):
        tgt = np.zeros(2)
        for ts, vx, vy in self.sched:
            if t >= ts: tgt = np.array([vx, vy])
        self.v += (tgt - self.v) / self.tau * dt; self.p = self.p + self.v * dt

SCEN = {
    'hover': [(0.0, 0.0, 0.0)],
    # forward, 90 deg left, stop, slide right, back, stop
    'tour': [(3, 0.7, 0), (13, 0, 0.7), (23, 0, 0), (27, 0, -0.5), (35, -0.6, 0), (43, 0, 0)],
    # forward and diagonal legs with a 1.0 m/s dash and hard stops
    'dash': [(3, 1.0, 0), (9, 0, 0), (12, 0.5, 0.5), (20, 0, 0), (23, -0.7, 0.3), (31, 0, 0)],
}

class Wing:
    def __init__(self, cls, params, p0, psi0, tau, delay, seed):
        self.node = n = cls(); n.rdy = True
        [setattr(n, k, v) for k, v in params.items()]
        self.p, self.v, self.gv = np.array(p0, float), np.zeros(2), np.zeros(2)
        self.psi = self.psi_t = self.tau_y = psi0; self.rt = self.off = self.r_act = 0.0
        self.tau, self.delay = np.asarray(tau), delay
        self.q, self.vcmd = [], np.zeros(2)     # pending commands (t_arrive, body vel, yaw)
        self.rng = np.random.default_rng(seed)
        self.H = []                             # (t, p, v+gust, psi, r_act) history
        self.period, self.tick = node_timer(n); self.next_s = 0.0; self.next_f = 0.0
        self.next_m = [k / (21.0 * 4) + self.rng.uniform(0, 0.01) for k in range(4)]
        self.stops = 0; self.turn = 0.0

def run(cls, params, scen, nw=2, rng_max=3.0, T=50.0, dt=0.005, gust=0.15, seed=0,
        tau=(0.68, 0.46), delay=0.17, slew=np.radians(30), acc_y=np.radians(306)):
    clk = Clock(); rng = np.random.default_rng(seed)
    L = Leader(SCEN[scen])
    starts = [((-2.0, 0.8), 0.0), ((-1.8, -1.4), 0.0), ((0.3, 2.1), 0.0), ((0.2, -2.2), 0.0)]
    W = []
    for j in range(nw):
        (x, y), _ = starts[j]
        w = Wing(cls, params, (x, y), np.radians(rng.uniform(-30, 30)), tau, delay, seed * 10 + j)
        w.node.get_clock = lambda: clk
        w.node.publish = (lambda w: lambda v, yaw=0.0: w.q.append((clk.t + w.delay, np.array(v[:2]), yaw)))(w)
        W.append(w)
    ids = [2] + [3 + j for j in range(nw)]
    pos_hist = []                    # (leader p, [wingman p, psi]) for delayed images
    ni = int(0.04 / dt); nf = int(0.06 / dt)
    dmin, pair = 1e9, None; blind = np.zeros(nw); unseen = np.zeros((nw, nw + 1)); wedge = np.zeros((nw, nw + 1)); N = 0
    for i in range(int(T / dt)):
        t = i * dt; clk.t = t
        L.step(t, dt)
        pos_hist.append((L.p.copy(), [(w.p.copy(), w.psi) for w in W]))
        allp = [L.p] + [w.p for w in W]
        for j, w in enumerate(W):
            n = w.node
            # FC receives commands
            while w.q and w.q[0][0] <= t:
                _, vb, yaw = w.q.pop(0); w.vcmd = R(w.psi) @ vb; w.off = yaw
            # yaw chain
            st = np.clip(w.off, -slew * dt, slew * dt); w.off -= st; w.tau_y += st
            e = wrap(w.tau_y - w.psi_t)
            rd = np.sign(e) * min(np.sqrt(2 * acc_y * abs(e)), slew)
            w.rt += np.clip(rd - w.rt, -acc_y * dt, acc_y * dt); w.psi_t += w.rt * dt
            w.r_act = (w.psi_t - w.psi) / 0.05; w.psi += w.r_act * dt; w.turn += abs(w.r_act) * dt
            # body-axis lag + gusts
            vb = R(-w.psi) @ w.v; tb = R(-w.psi) @ w.vcmd
            vb += (tb - vb) / w.tau * dt; w.v = R(w.psi) @ vb
            if gust: w.gv = w.gv + (-w.gv / 2.0 + gust * w.rng.normal(0, 1, 2) / np.sqrt(dt)) * dt
            w.p = w.p + (w.v + w.gv) * dt
            w.H.append((w.v + w.gv, w.r_act))
            # fc_vel
            if t >= w.next_f:
                w.next_f += 0.05; vv, ra = w.H[max(0, len(w.H) - 1 - nf)]
                vbm = R(-w.psi) @ vv
                m = TwistStamped(); m.twist.linear.x, m.twist.linear.y = map(float, vbm); m.twist.angular.z = float(ra)
                n.on_fc_vel(m)
            # cameras (image delayed by 0.04 s)
            for k in range(4):
                if t < w.next_m[k]: continue
                w.next_m[k] += 1 / 21.0
                lp, wl = pos_hist[max(0, i - ni)]; me, mpsi = wl[j]
                others = [(2, lp)] + [(3 + jj, wl[jj][0]) for jj in range(nw) if jj != j]
                ma = MarkerArray()
                for oid, op in others:
                    rel = R(-mpsi) @ (op - me) + w.rng.normal(0, 0.01, 2)
                    if seen_by(rel, rng_max) == k:
                        mm = Marker(); mm.id = oid; mm.action = Marker.ADD
                        mm.pose.position.x, mm.pose.position.y = map(float, rel); ma.markers.append(mm)
                n.on_neighbors(ma)
            if t >= w.next_s:
                w.next_s += w.period; had = n.t_det is not None; w.tick()
                if had and n.t_det is None: w.stops += 1
        # truth metrics
        N += 1
        for a in range(len(allp)):
            for b in range(a + 1, len(allp)):
                d = np.linalg.norm(allp[a] - allp[b])
                if d < dmin: dmin, pair, tmin = d, (ids[a], ids[b]), t
        for j, w in enumerate(W):
            vis_any = False
            for kk, op in enumerate(allp):
                if kk == j + 1: continue
                rel = R(-w.psi) @ (op - w.p); v = seen_by(rel, rng_max) >= 0
                vis_any |= v; col = kk if kk < j + 1 else kk - 1
                unseen[j, col] += not v; wedge[j, col] += in_wedge(rel)
        for j, w in enumerate(W):
            blind[j] += not any(seen_by(R(-w.psi) @ (op - w.p), rng_max) >= 0
                                for kk, op in enumerate(allp) if kk != j + 1)
    for w in W: w.node.destroy_node()
    return dict(dmin=dmin, pair=pair, tmin=tmin, blind=blind / N, unseen=unseen.mean() / N, wedge=wedge.mean() / N,
                stops=sum(w.stops for w in W), turn=np.degrees([w.turn for w in W]))

def report(name, cls, p, nw, rng_max, seeds):
    for sc in SCEN:
        rs = [run(cls, p, sc, nw=nw, rng_max=rng_max, seed=s) for s in range(seeds)]
        dm = min(r['dmin'] for r in rs); pr = min(rs, key=lambda r: r['dmin'])['pair']
        print('%-14s %-6s closest %.2f m (ids %d-%d) | wingman blind %4.1f%% | pair unseen %4.1f%%, in wedge %4.1f%% | watchdog stops %d | turned %3.0f deg/wingman' % (
            name, sc, dm, *pr, 100 * np.mean([r['blind'].mean() for r in rs]), 100 * np.mean([r['unseen'] for r in rs]),
            100 * np.mean([r['wedge'] for r in rs]), sum(r['stops'] for r in rs), np.mean([r['turn'].mean() for r in rs])))

if __name__ == '__main__':
    args = sys.argv[1:]; node_file = None; nw = 2; rng_max = 3.0; seeds = 3; over = {}
    while args:
        a = args.pop(0)
        if a == '--node': node_file = args.pop(0)
        elif a == '--wingmen': nw = int(args.pop(0))
        elif a == '--range': rng_max = float(args.pop(0))
        elif a == '--seeds': seeds = int(args.pop(0))
        else: k, v = a.split('='); over[k] = float(v)
    rclpy.init(); cls = node_class(node_file)
    print('%d wingmen, camera range %.1f m, %d seeds (gusts, random initial headings +-30 deg)' % (nw, rng_max, seeds))
    report('node as is', cls, {}, nw, rng_max, seeds)
    if over: report(' '.join('%s=%g' % kv for kv in over.items()), cls, over, nw, rng_max, seeds)
    rclpy.shutdown()
