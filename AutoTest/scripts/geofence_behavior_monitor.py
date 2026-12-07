#!/usr/bin/env python3
"""三機 SITL 地理圍籬行為檢查，在 Agent 容器內執行。

@file geofence_behavior_monitor.py
@brief 圍籬生效、越界拒絕、圍籬內移動、飛行中縮小圍籬、清除與降落的步驟與判定
@author Taiphoon Agent Team
@date 2026-12-07

前置：三機已起飛並懸停於 6 m 以上。圍籬以三機目前位置的外接矩形向外 10 m 建立，
不依賴固定座標。每一步輸出一行 JSON，最後一行為整體結果；全部通過時結束碼為 0。
"""
import json
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from taiphoon_agent.msg import AgentEvent, AgentState, Geofence, GeofenceStatus, GeofenceVertex

AGENTS = (1, 2, 3)
M_PER_DEG = 111319.49079327358


class Check(Node):
    def __init__(self):
        super().__init__("geofence_behavior_monitor")
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state, self.status, self.events = {}, {}, []
        self.keep = []
        for a in AGENTS:
            self.keep.append(self.create_subscription(
                AgentState, f"/uav_{a}_agent/state", lambda m, a=a: self.state.__setitem__(a, m), 10))
            self.keep.append(self.create_subscription(
                GeofenceStatus, f"/uav_{a}_agent/geofence/status",
                lambda m, a=a: self.status.__setitem__(a, m), latched))
            self.keep.append(self.create_subscription(
                AgentEvent, f"/uav_{a}_agent/events",
                lambda m, a=a: self.events.append((time.time(), a, m)),
                QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)))
        self.fence_pub = self.create_publisher(Geofence, "/uav_all_agent/geofence", latched)
        self.cmd = {a: self.create_publisher(String, f"/uav_{a}_agent/command", 10) for a in AGENTS}
        self.cmd_all = self.create_publisher(String, "/uav_all_agent/command", 10)
        self.results = []

    def spin(self, seconds, until=None):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if until and until():
                return True
        return bool(until and until())

    def emit(self, name, ok, **extra):
        self.results.append(ok)
        print(json.dumps({"check": name, "pass": bool(ok), **extra}, ensure_ascii=False), flush=True)

    def send(self, pub, text):
        msg = String()
        msg.data = text
        pub.publish(msg)
        print(json.dumps({"command": text, "topic": pub.topic_name}), flush=True)

    def pos(self, a):
        return [float(v) for v in self.state[a].position_ned]

    def set_fence(self, fence_id, south_m, north_m, west_m, east_m, origin):
        lat0, lon0 = origin
        cos = math.cos(math.radians(lat0))
        msg = Geofence()
        msg.stamp = self.get_clock().now().to_msg()
        msg.fence_id, msg.action, msg.margin_m = fence_id, Geofence.ACTION_SET, 0.5
        for n, e in ((north_m, west_m), (north_m, east_m), (south_m, east_m), (south_m, west_m)):
            v = GeofenceVertex()
            v.latitude_deg = lat0 + n / M_PER_DEG
            v.longitude_deg = lon0 + e / (M_PER_DEG * cos)
            msg.vertices.append(v)
        self.fence_pub.publish(msg)

    def all_status(self, state, fence_id):
        return all(a in self.status and self.status[a].state == state and
                   self.status[a].fence_id == fence_id for a in AGENTS)

    def events_since(self, t0, code):
        return [(a, m.command, m.detail) for (t, a, m) in self.events if t >= t0 and m.code == code]


def main():
    rclpy.init()
    c = Check()
    airborne = lambda: all(a in c.state and c.state[a].armed and not c.state[a].landed and
                           c.state[a].position_ned[2] < -6.0 and
                           math.isfinite(c.state[a].position_global[0]) for a in AGENTS)
    if not c.spin(90, airborne):
        c.emit("precondition_three_airborne", False)
        return 1
    c.spin(5)
    glob = {a: list(c.state[a].position_global) for a in AGENTS}
    origin = (glob[1][0], glob[1][1])
    cos = math.cos(math.radians(origin[0]))
    ne = {a: ((glob[a][0] - origin[0]) * M_PER_DEG, (glob[a][1] - origin[1]) * M_PER_DEG * cos) for a in AGENTS}
    north = [p[0] for p in ne.values()]
    east = [p[1] for p in ne.values()]
    box = (min(north) - 10, max(north) + 10, min(east) - 10, max(east) + 10)
    print(json.dumps({"layout_ne_m": ne, "fence_box_snwe_m": box}), flush=True)

    # 1. 設定圍籬並等待三機生效
    c.set_fence(11, box[0], box[1], box[2], box[3], origin)
    ok = c.spin(20, lambda: c.all_status(GeofenceStatus.STATE_ACTIVE, 11))
    c.emit("fence_set_active_all", ok,
           status={a: (c.status[a].state, c.status[a].fence_id, c.status[a].last_result,
                       c.status[a].position_inside) for a in c.status})
    if not ok:
        return 1

    # 2. 越界單機移動應被拒絕且不移動
    start = c.pos(1)
    t0 = time.time()
    c.send(c.cmd[1], "MOVE_FORWARD 40")
    c.spin(8)
    rejected = c.events_since(t0, 400)
    drift = math.dist(start, c.pos(1))
    c.emit("outside_move_rejected", bool(rejected) and any("geofence" in d.lower() for _, _, d in rejected)
           and drift < 1.0, events=rejected, drift_m=round(drift, 2))

    # 3. 圍籬內單機移動應被接受並到位
    start = c.pos(1)
    t0 = time.time()
    c.send(c.cmd[1], "MOVE_FORWARD 3")
    moved = c.spin(30, lambda: math.dist(start[:2], c.pos(1)[:2]) > 2.5)
    c.spin(3)
    c.emit("inside_move_accepted", moved and not c.events_since(t0, 400),
           moved_m=round(math.dist(start[:2], c.pos(1)[:2]), 2), rejections=c.events_since(t0, 400))

    # 4. 槽位越界的編隊提案應被拒絕
    starts = {a: c.pos(a) for a in AGENTS}
    t0 = time.time()
    c.send(c.cmd_all, "FORMATION_CIRCLE 40 8")
    c.spin(8)
    rejected = c.events_since(t0, 400)
    drift = max(math.dist(starts[a], c.pos(a)) for a in AGENTS)
    c.emit("outside_formation_rejected", bool(rejected) and any("geofence" in d.lower() for _, _, d in rejected)
           and drift < 1.0, events=rejected, max_drift_m=round(drift, 2))

    # 5. 圍籬內編隊成立後，縮小圍籬應解散編隊並回報事件 403
    t0 = time.time()
    c.send(c.cmd_all, "FORMATION_CIRCLE 5 8")
    c.spin(35)
    formed_rejections = c.events_since(t0, 400)
    centre_n = sum(c.pos(a)[0] for a in AGENTS) / 3.0
    spread_n = max(abs(ne[a][0]) for a in AGENTS)
    after = {a: [round(v, 2) for v in c.pos(a)] for a in AGENTS}
    c.emit("inside_formation_accepted", not formed_rejections, rejections=formed_rejections,
           positions_ned=after, centre_n=round(centre_n, 2), initial_north_spread_m=round(spread_n, 2))
    t0 = time.time()
    globs = {a: list(c.state[a].position_global) for a in AGENTS}
    lat_mid = sum(g[0] for g in globs.values()) / 3.0
    # 以編隊中心為準，南北只留 ±2 m：半徑 5 m 的槽位必有落在外面者
    mid_n = (lat_mid - origin[0]) * M_PER_DEG
    c.set_fence(12, mid_n - 2, mid_n + 2, box[2], box[3], origin)
    ok = c.spin(20, lambda: c.all_status(GeofenceStatus.STATE_ACTIVE, 12))
    c.spin(6)
    cancelled = c.events_since(t0, 403)
    hold = {a: c.pos(a) for a in AGENTS}
    c.spin(6)
    drift = max(math.dist(hold[a], c.pos(a)) for a in AGENTS)
    c.emit("shrink_cancels_formation", ok and bool(cancelled) and drift < 1.0, events=cancelled,
           hold_drift_m=round(drift, 2),
           position_inside={a: bool(c.status[a].position_inside) for a in c.status})

    # 6. 清除圍籬
    msg = Geofence()
    msg.fence_id, msg.action = 13, Geofence.ACTION_CLEAR
    c.fence_pub.publish(msg)
    ok = c.spin(20, lambda: all(a in c.status and c.status[a].state == GeofenceStatus.STATE_DISABLED
                                for a in AGENTS))
    c.emit("fence_clear_disabled_all", ok)

    # 7. 降落
    c.send(c.cmd_all, "MODE_LAND")
    landed = c.spin(90, lambda: all(c.state[a].landed for a in AGENTS))
    c.emit("land", landed)
    print(json.dumps({"result": all(c.results), "checks": len(c.results),
                      "passed": sum(1 for r in c.results if r)}), flush=True)
    return 0 if all(c.results) else 1


if __name__ == "__main__":
    sys.exit(main())
