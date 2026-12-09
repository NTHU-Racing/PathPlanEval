"""ROS 2 side of the ros2_node adapter. Runs under the ROS Python (started by planners/ros2_node.py with the
workspace sourced), launches the planner node under simulated time and drives it in lockstep:

    per cycle:  /tf (map -> car)  +  cones topic   (stamped with sim time t)
                wait until the node has processed them (reliable ack + get_parameters barrier)
                /clock -> t + period                (the node's 100 ms timer fires exactly once)
                wait for the path topic stamped t + period  (or the "cycle done" topic + timeout -> no path)

Protocol: one JSON object per line on stdin, one JSON reply per line on the original stdout.
    {"op": "reset", "map": "..."}                       -> {"ok": true}
    {"op": "plan", "x", "y", "yaw", "cones": [[x, y, type], ...], "expect_boundary": bool | null}
        -> {"ok": true, "path": [[x, y]...] | null, "boundary": [[x, y, type]...] | null, "markers": bool, "ms": f}
    {"op": "quit"}
Errors -> {"ok": false, "error": "..."}. Everything else (node output, logs) goes to stderr / the log file.

Message types are the TH11 / fsd_common_msgs ones (ConeArray in, PathNodeArray out, ConeArray boundary).
For a node with other messages, change make_cones() / parse_path() / parse_boundary() below.
"""
from __future__ import annotations

import ctypes
import json
import math
import os
import signal
import subprocess
import sys
import time

# keep the protocol channel clean: anything printing to fd 1 (rcl logging, C++ libs) goes to stderr
_PROTO = os.fdopen(os.dup(1), "w", buffering=1)
os.dup2(2, 1)

import rclpy                                                    # noqa: E402
from rclpy.duration import Duration                             # noqa: E402
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy  # noqa: E402
from builtin_interfaces.msg import Time                         # noqa: E402
from rosgraph_msgs.msg import Clock                             # noqa: E402
from tf2_msgs.msg import TFMessage                              # noqa: E402
from geometry_msgs.msg import TransformStamped                  # noqa: E402
from std_msgs.msg import Bool, Empty                            # noqa: E402
from visualization_msgs.msg import MarkerArray                  # noqa: E402
from fsd_common_msgs.msg import Cone, ConeArray, PathNodeArray  # noqa: E402
from rcl_interfaces.srv import GetParameters                    # noqa: E402

T0_NS = 1_000_000_000_000           # sim time starts at 1000 s (never 0: 0 means "no clock yet" in ROS)


def _stamp(ns: int) -> Time:
    return Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)


def _ns(t: Time) -> int:
    return t.sec * 1_000_000_000 + t.nanosec


def make_cones(cones, ns, frame):
    m = ConeArray()
    m.header.stamp = _stamp(ns)
    m.header.frame_id = frame
    for x, y, typ in cones:
        c = Cone()
        c.x, c.y, c.confidence, c.type = float(x), float(y), 1.0, int(typ)
        m.cones.append(c)
    return m


def parse_path(msg):
    return [[n.x, n.y] for n in msg.nodes]


def parse_boundary(msg):
    return [[c.x, c.y, int(c.type)] for c in msg.cones]


def _die_with_parent():
    ctypes.CDLL("libc.so.6").prctl(1, signal.SIGKILL)            # PR_SET_PDEATHSIG


class Bridge:
    def __init__(self, cfg: dict):
        self.cfg = cfg
        self.period_ns = int(round(cfg.get("period", 0.1) * 1e9))
        self.timeout = float(cfg.get("timeout", 3.0))
        self.settle = float(cfg.get("settle", 0.003))
        self.map_frame = cfg.get("map_frame", "map")
        self.car_frame = cfg.get("car_frame", "car_base")
        tp = cfg["topics"]

        rclpy.init()
        self.node = rclpy.create_node("pp_eval_bridge")
        rel = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        self.pub_clock = self.node.create_publisher(Clock, "/clock", rel)
        self.pub_tf = self.node.create_publisher(TFMessage, "/tf", QoSProfile(depth=100))
        self.pub_cones = self.node.create_publisher(ConeArray, tp["cones"], rel)
        self.pub_reset = self.node.create_publisher(Empty, tp["reset"], rel) if tp.get("reset") else None
        self.paths, self.bounds, self.markers, self.done = {}, {}, set(), set()
        self.node.create_subscription(PathNodeArray, tp["path"], self._on_path, 100)
        if tp.get("boundary"):
            self.node.create_subscription(ConeArray, tp["boundary"], self._on_boundary, 100)
        if tp.get("markers"):
            self.node.create_subscription(MarkerArray, tp["markers"], self._on_markers, 100)
        if tp.get("cycle_done"):
            # a topic the node publishes at the start of every cycle (TH11: /finish); lets an empty cycle end early
            self.node.create_subscription(Bool, tp["cycle_done"], self._on_done,
                                          QoSProfile(depth=100, durability=DurabilityPolicy.VOLATILE))
        # barrier: a parameter-service call is served by the node's executor after every subscription message
        # already in its readers (rclcpp runs ready subscriptions before services), so its reply proves the
        # cone callback has run
        self.barrier = (self.node.create_client(GetParameters, f"/{cfg['node_name']}/get_parameters")
                        if cfg.get("node_name") else None)
        self.now_ns = T0_NS
        self._clock(self.now_ns)
        self.proc = self._launch()
        self._wait_ready()

    # --- node process -------------------------------------------------------------------------------
    def _launch(self):
        cfg = self.cfg
        exe = cfg.get("executable_path")
        if not exe:
            from ament_index_python.packages import get_package_prefix
            exe = os.path.join(get_package_prefix(cfg["package"]), "lib", cfg["package"], cfg["executable"])
        cmd = [exe, "--ros-args", "-p", "use_sim_time:=true"]
        if cfg.get("node_name"):
            cmd += ["-r", f"__node:={cfg['node_name']}"]
        if cfg.get("params_file"):
            cmd += ["--params-file", cfg["params_file"]]
        for k, v in (cfg.get("params") or {}).items():
            cmd += ["-p", f"{k}:={v}"]
        cmd += cfg.get("extra_args") or []
        log = open(cfg.get("log_file") or os.devnull, "a")
        print("launch:", " ".join(cmd), file=sys.stderr, flush=True)
        return subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=log, stderr=log, preexec_fn=_die_with_parent)

    def _spin(self, t=0.0):
        rclpy.spin_once(self.node, timeout_sec=t)

    def _wait_ready(self):
        tp = self.cfg["topics"]
        end = time.monotonic() + float(self.cfg.get("startup_timeout", 20.0))
        while time.monotonic() < end:
            if self.proc.poll() is not None:
                raise RuntimeError(f"node exited at startup with code {self.proc.returncode} "
                                   f"(log: {self.cfg.get('log_file')})")
            ok = (self.pub_cones.get_subscription_count() > 0 and self.pub_clock.get_subscription_count() > 0
                  and self.pub_tf.get_subscription_count() > 0
                  and self.node.count_publishers(tp["path"]) > 0
                  and (self.barrier is None or self.barrier.service_is_ready()))
            if ok:
                time.sleep(0.2)                                    # let discovery finish on both sides
                return
            self._clock(self.now_ns)
            self._spin(0.05)
        raise RuntimeError("node did not come up (no subscriber on the cones topic / no path publisher)")

    # --- callbacks ---------------------------------------------------------------------------------
    def _on_path(self, m):
        self.paths[_ns(m.header.stamp)] = (time.perf_counter(), parse_path(m))

    def _on_boundary(self, m):
        self.bounds[_ns(m.header.stamp)] = parse_boundary(m)

    def _on_markers(self, m):
        for mk in m.markers:
            if mk.action == mk.ADD:
                self.markers.add(_ns(mk.header.stamp))

    def _on_done(self, m):
        self.done.add(self.now_ns)                                  # arrives after our tick, before the path

    # --- ops ---------------------------------------------------------------------------------------
    def _clock(self, ns):
        self.pub_clock.publish(Clock(clock=_stamp(ns)))

    def _barrier(self):
        if self.barrier is None:
            return None
        fut = self.barrier.call_async(GetParameters.Request(names=[]))
        end = time.monotonic() + self.timeout
        while not fut.done():
            self._spin(0.001)
            if time.monotonic() > end:
                return "node did not answer the get_parameters barrier"
        return None

    def reset(self, _map):
        if self.pub_reset:
            self.pub_reset.publish(Empty())
            if not self.pub_reset.wait_for_all_acked(Duration(seconds=self.timeout)):
                return {"ok": False, "error": "node did not acknowledge the reset message"}
            err = self._barrier()
            if err:
                return {"ok": False, "error": err}
            time.sleep(self.settle)
        self.paths.clear(); self.bounds.clear(); self.markers.clear(); self.done.clear()
        return {"ok": True}

    def plan(self, x, y, yaw, cones, expect_boundary=None):
        if self.proc.poll() is not None:
            return {"ok": False, "error": f"node exited with code {self.proc.returncode}"}
        t = self.now_ns
        tf = TransformStamped()
        tf.header.stamp = _stamp(t)
        tf.header.frame_id = self.map_frame
        tf.child_frame_id = self.car_frame
        tf.transform.translation.x, tf.transform.translation.y = float(x), float(y)
        tf.transform.rotation.z, tf.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.pub_tf.publish(TFMessage(transforms=[tf]))
        self.pub_cones.publish(make_cones(cones, t, self.map_frame))
        to = Duration(seconds=self.timeout)
        # reliable acks: both messages are in the node's readers (needs the fast heartbeat profile,
        # fastdds_lockstep.xml; with Fast DDS defaults an ack takes up to 3 s)
        for pub, what in ((self.pub_tf, "tf"), (self.pub_cones, "cones")):
            if not pub.wait_for_all_acked(to):
                return {"ok": False, "error": f"node did not acknowledge the {what} message within {self.timeout} s"}
        err = self._barrier()
        if err:
            return {"ok": False, "error": err}
        time.sleep(self.settle)                                     # tf2's listener thread (not on the executor)

        tick = t + self.period_ns
        self.now_ns = tick
        t_start = time.perf_counter()
        self._clock(tick)
        end = time.monotonic() + self.timeout
        done_at = None
        while tick not in self.paths:
            self._spin(0.002)
            now = time.monotonic()
            if tick in self.done and done_at is None:
                done_at = now
            if done_at is not None and now - done_at > min(self.timeout, 1.0):
                break                                               # cycle ran, no path published
            if now > end:
                if self.proc.poll() is not None:
                    return {"ok": False, "error": f"node exited with code {self.proc.returncode}"}
                break
        got = self.paths.pop(tick, None)
        if got is None:
            out = {"ok": True, "path": None, "ms": (time.perf_counter() - t_start) * 1e3,
                   "cycle_ran": tick in self.done}
        else:
            # boundary / markers are published before the path in the same cycle; give them a moment
            # expect_boundary=True: the node always publishes one in this case, so wait for it (it can arrive
            # after the path: no ordering across topics); None: unknown, short grace period
            end = time.monotonic() + (self.timeout if expect_boundary else 0.0 if expect_boundary is False else 0.05)
            while tick not in self.bounds and time.monotonic() < end:
                self._spin(0.001)
            self._spin(0.0)
            out = {"ok": True, "path": got[1], "boundary": self.bounds.get(tick),
                   "markers": tick in self.markers, "ms": (got[0] - t_start) * 1e3}
        for d in (self.paths, self.bounds):
            for k in [k for k in d if k <= tick]:
                d.pop(k, None)
        self.markers = {k for k in self.markers if k > tick}
        self.done = {k for k in self.done if k > tick}
        return out

    def close(self):
        if self.proc.poll() is None:
            self.proc.send_signal(signal.SIGINT)
            try:
                self.proc.wait(3)
            except subprocess.TimeoutExpired:
                self.proc.kill()
        self.node.destroy_node()
        rclpy.try_shutdown()


def main():
    # No PR_SET_PDEATHSIG here: it fires when the *thread* that spawned us exits (e.g. a UI request thread),
    # not the process. The bridge exits on stdin EOF instead, which happens when the parent process dies.
    cfg = json.loads(sys.argv[1])
    try:
        br = Bridge(cfg)
    except Exception as e:
        _PROTO.write(json.dumps({"ok": False, "error": f"{type(e).__name__}: {e}"}) + "\n")
        return 1
    _PROTO.write(json.dumps({"ok": True, "ready": True}) + "\n")
    try:
        for line in sys.stdin:
            req = json.loads(line)
            op = req.get("op")
            try:
                if op == "plan":
                    rep = br.plan(req["x"], req["y"], req["yaw"], req["cones"], req.get("expect_boundary"))
                elif op == "reset":
                    rep = br.reset(req.get("map", ""))
                elif op == "quit":
                    break
                else:
                    rep = {"ok": False, "error": f"unknown op {op}"}
            except Exception as e:
                rep = {"ok": False, "error": f"{type(e).__name__}: {e}"}
            _PROTO.write(json.dumps(rep) + "\n")
    finally:
        br.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
