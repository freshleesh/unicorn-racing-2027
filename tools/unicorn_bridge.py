#!/usr/bin/env python3
"""unicorn_bridge: car (DDS domain 14, localhost only) <-> WiFi (domain 15, laptop RViz / panels).

Why: with one shared domain every car node also sent to the laptop over WiFi from its own publish() call. When the WiFi
link slowed down (U-turn, 245 -> 57 Mbit/s) the socket send buffer filled and gl5_node blocked in sock_alloc_send_pskb for
up to 0.5 s -> no scans for locest (2026-11-23). Now nothing on the car talks WiFi except this process; if WiFi stalls,
only this bridge waits (its WiFi sender thread), the car keeps running.

What it relays (decided from the live graphs every second, nothing to configure):
  car -> WiFi   topics published on the car AND subscribed by someone on WiFi. No WiFi subscriber = no WiFi traffic.
                Car side subscribes best effort (transient local for latched topics), so car publishers never wait on us.
                Each topic has a bounded queue to the WiFi sender thread; when WiFi is slow the oldest samples are dropped.
  WiFi -> car   topics published on WiFi (laptop: /drive, /unicorn_manager/cmd, /initialpose, ...) AND subscribed on the car.
  services      for every car node, a proxy node with the same name on WiFi that forwards its services (parameter get/set
                for the panels, `ros2 param` from the laptop). Calls wait at most 3 s.
Not relayed: /rosout, /parameter_events, actions.

Run (systemd user service unicorn-bridge, needs ~/unicorn_ws/cyclonedds.xml with domain 14 = lo, domain 15 = WiFi):
    python3 ~/unicorn_ws/tools/unicorn_bridge.py [--car 14] [--wifi 15]
Status line every 10 s: relays, samples forwarded, samples dropped (WiFi too slow), service proxies.
"""
import argparse
import collections
import hashlib
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.context import Context
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message, get_service

NAME = 'unicorn_bridge'
SKIP_TOPICS = {'/rosout', '/parameter_events'}
SKIP_NODE_PREFIX = ('_ros2cli', 'transform_listener_impl', 'launch_ros', NAME)
GONE_S = 10.0          # tear a relay / proxy down after its peer endpoints are gone this long


def qos(rel, dur, depth):
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=depth, reliability=rel, durability=dur)


def others(infos):
    return [i for i in infos if i.node_name != NAME]


class Dedup:
    """Hashes of samples a relay just published, so the OPPOSITE relay of the same topic does not echo them back.
    Only for ECHO_S seconds: an echo arrives within milliseconds, while the same command sent again later (e.g. the
    panel's identical "start locest_cells" 30 min later) must pass (bug fixed 2026-11-23).
    One instance per topic AND direction (bug fixed 2026-11-30): with one shared instance a relay also dropped its own
    repeats, so a constant stream (ServoDirect /vesc/servo_override 0.537 at 20 Hz) passed once per 2 s and the 0.5 s
    override kept expiring - the servo jumped back to straight (rec_1130_1418)."""
    ECHO_S = 2.0

    def __init__(self):
        self.t = {}
        self.lock = threading.Lock()

    def add(self, data):
        k = hashlib.blake2b(data, digest_size=8).digest()
        now = time.monotonic()
        with self.lock:
            self.t[k] = now
            if len(self.t) > 2000:
                self.t = {h: t for h, t in self.t.items() if now - t < self.ECHO_S}

    def seen(self, data):
        k = hashlib.blake2b(data, digest_size=8).digest()
        with self.lock:
            t = self.t.get(k)
        return t is not None and time.monotonic() - t < self.ECHO_S


class Bridge:
    def __init__(self, car_id, wifi_id):
        self.cctx, self.wctx = Context(), Context()
        rclpy.init(context=self.cctx, domain_id=car_id)
        rclpy.init(context=self.wctx, domain_id=wifi_id)
        self.car = Node(NAME, context=self.cctx, start_parameter_services=False)
        self.wifi = Node(NAME, context=self.wctx, start_parameter_services=False, enable_rosout=False)
        self.log = self.car.get_logger()
        try:
            from rclpy.experimental import EventsExecutor
            self.cex = EventsExecutor(context=self.cctx)
        except Exception:  # noqa: BLE001
            self.cex = SingleThreadedExecutor(context=self.cctx)
        self.wex = MultiThreadedExecutor(num_threads=6, context=self.wctx)
        self.cex.add_node(self.car)
        self.wex.add_node(self.wifi)
        self.cg = ReentrantCallbackGroup()
        self.up = {}       # topic -> dict(car->wifi relay)
        self.down = {}     # topic -> dict(wifi->car relay)
        self.sent_wifi = collections.defaultdict(Dedup)   # what this bridge published on WiFi (car -> wifi)
        self.sent_car = collections.defaultdict(Dedup)    # what this bridge published on the car (wifi -> car)
        self.proxies = {}  # (ns, name) -> dict(node, services, last_seen)
        self.sendq = collections.deque()          # (relay, bytes) for the WiFi sender thread
        self.send_ev = threading.Event()
        self.lock = threading.RLock()
        self.stats = collections.Counter()
        self.running = True

    # ------------------------------------------------------------------ car -> WiFi
    def make_up(self, topic, ttype, car_pubs, wifi_subs):
        latched = any(p.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL for p in car_pubs)
        depth = 100 if topic == '/tf_static' else 10
        rel_w = ReliabilityPolicy.RELIABLE if any(s.qos_profile.reliability == ReliabilityPolicy.RELIABLE
                                                   for s in wifi_subs) else ReliabilityPolicy.BEST_EFFORT
        if latched:
            q_car = qos(ReliabilityPolicy.RELIABLE, DurabilityPolicy.TRANSIENT_LOCAL, depth)
            q_wifi = qos(ReliabilityPolicy.RELIABLE, DurabilityPolicy.TRANSIENT_LOCAL, depth)
        else:
            q_car = qos(ReliabilityPolicy.BEST_EFFORT, DurabilityPolicy.VOLATILE, depth)
            q_wifi = qos(rel_w, DurabilityPolicy.VOLATILE, depth)
        mtype = get_message(ttype)
        r = {'topic': topic, 'q': collections.deque(maxlen=depth), 'last': time.monotonic(), 'n': 0, 'drop': 0}
        r['pub'] = self.wifi.create_publisher(mtype, topic, q_wifi)

        def cb(data, r=r):
            if self.sent_car[topic].seen(data):          # our own wifi -> car sample coming back
                return
            if len(r['q']) == r['q'].maxlen:
                r['drop'] += 1
            r['q'].append(data)
            self.send_ev.set()
        r['sub'] = self.car.create_subscription(mtype, topic, cb, q_car, raw=True)
        self.up[topic] = r
        self.log.info(f'car -> wifi  {topic} ({ttype}{", latched" if latched else ""})')

    def sender(self):
        """WiFi sender thread: the only place that can block on a slow WiFi link."""
        while self.running:
            self.send_ev.wait(0.2)
            self.send_ev.clear()
            busy = True
            while busy and self.running:
                busy = False
                with self.lock:
                    relays = list(self.up.values())
                for r in relays:
                    try:
                        data = r['q'].popleft()
                    except IndexError:
                        continue
                    busy = True
                    self.sent_wifi[r['topic']].add(data)
                    try:
                        r['pub'].publish(data)
                        r['n'] += 1
                    except Exception:  # noqa: BLE001  (relay torn down meanwhile)
                        pass

    # ------------------------------------------------------------------ WiFi -> car
    def make_down(self, topic, ttype, wifi_pubs, car_subs):
        latched = any(p.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL for p in wifi_pubs)
        rel = ReliabilityPolicy.RELIABLE if all(p.qos_profile.reliability == ReliabilityPolicy.RELIABLE
                                                for p in wifi_pubs) else ReliabilityPolicy.BEST_EFFORT
        dur = DurabilityPolicy.TRANSIENT_LOCAL if latched else DurabilityPolicy.VOLATILE
        mtype = get_message(ttype)
        r = {'topic': topic, 'last': time.monotonic(), 'n': 0}
        r['pub'] = self.car.create_publisher(mtype, topic, qos(ReliabilityPolicy.RELIABLE, dur, 10))

        def cb(data, r=r):
            if self.sent_wifi[topic].seen(data):         # our own car -> wifi sample coming back
                return
            self.sent_car[topic].add(data)
            r['pub'].publish(data)          # localhost: never waits on WiFi
            r['n'] += 1
        r['sub'] = self.wifi.create_subscription(mtype, topic, cb, qos(rel, dur, 10), raw=True,
                                                 callback_group=self.cg)
        self.down[topic] = r
        self.log.info(f'wifi -> car  {topic} ({ttype})')

    # ------------------------------------------------------------------ services
    def make_proxy(self, ns, name, services):
        node = Node(name, namespace=ns, context=self.wctx, start_parameter_services=False, enable_rosout=False)
        p = {'node': node, 'srv': {}, 'last': time.monotonic()}
        for sname, stype in services:
            try:
                st = get_service(stype)
            except Exception:  # noqa: BLE001
                continue
            cli = self.car.create_client(st, sname)

            def handle(req, resp, cli=cli, sname=sname):
                if not cli.service_is_ready():
                    self.log.warn(f'service {sname} not ready on the car', throttle_duration_sec=5.0)
                    return resp
                fut = cli.call_async(req)
                ev = threading.Event()
                fut.add_done_callback(lambda _f: ev.set())
                if not ev.wait(3.0):
                    self.log.warn(f'service {sname}: no answer from the car in 3 s')
                    return resp
                self.stats['srv_calls'] += 1
                return fut.result() or resp
            p['srv'][sname] = (node.create_service(st, sname, handle, callback_group=self.cg), cli)
        self.wex.add_node(node)
        self.proxies[(ns, name)] = p
        self.log.info(f'service proxy {ns.rstrip("/")}/{name}: {len(p["srv"])} services')

    def drop_proxy(self, key):
        p = self.proxies.pop(key)
        self.wex.remove_node(p['node'])
        for _s, cli in p['srv'].values():
            self.car.destroy_client(cli)
        p['node'].destroy_node()
        self.log.info(f'service proxy {key[0].rstrip("/")}/{key[1]} removed')

    # ------------------------------------------------------------------ graph scan
    def scan(self):
        now = time.monotonic()
        ctop = dict(self.car.get_topic_names_and_types())
        wtop = dict(self.wifi.get_topic_names_and_types())
        with self.lock:
            for t in set(ctop) | set(wtop):
                if t in SKIP_TOPICS:
                    continue
                ttype = (ctop.get(t) or wtop.get(t))[0]
                cp, cs = others(self.car.get_publishers_info_by_topic(t)), others(self.car.get_subscriptions_info_by_topic(t))
                wp, ws = others(self.wifi.get_publishers_info_by_topic(t)), others(self.wifi.get_subscriptions_info_by_topic(t))
                if cp and ws:
                    if t not in self.up:
                        try:
                            self.make_up(t, ttype, cp, ws)
                        except Exception as e:  # noqa: BLE001
                            self.log.warn(f'{t}: {e}', throttle_duration_sec=30.0)
                    else:
                        self.up[t]['last'] = now
                if wp and cs:
                    if t not in self.down:
                        try:
                            self.make_down(t, ttype, wp, cs)
                        except Exception as e:  # noqa: BLE001
                            self.log.warn(f'{t}: {e}', throttle_duration_sec=30.0)
                    else:
                        self.down[t]['last'] = now
            for d, node in ((self.up, self.wifi), (self.down, self.car)):
                for t in [t for t, r in d.items() if now - r['last'] > GONE_S]:
                    r = d.pop(t)
                    (self.car if d is self.up else self.wifi).destroy_subscription(r['sub'])
                    node.destroy_publisher(r['pub'])
                    self.log.info(f'relay {t} removed (no peer)')
            # service proxies for the car's nodes
            seen = set()
            for name, ns in self.car.get_node_names_and_namespaces():
                if name.startswith(SKIP_NODE_PREFIX):
                    continue
                key = (ns, name)
                seen.add(key)
                if key in self.proxies:
                    self.proxies[key]['last'] = now
                    continue
                try:
                    srv = [(s, t[0]) for s, t in self.car.get_service_names_and_types_by_node(name, ns)]
                except Exception:  # noqa: BLE001
                    continue
                if srv:
                    try:
                        self.make_proxy(ns, name, srv)
                    except Exception as e:  # noqa: BLE001
                        self.log.warn(f'proxy {name}: {e}', throttle_duration_sec=30.0)
            for key in [k for k, p in self.proxies.items() if k not in seen and now - p['last'] > GONE_S]:
                self.drop_proxy(key)

    def status(self):
        with self.lock:
            n = sum(r['n'] for r in self.up.values())
            dr = sum(r['drop'] for r in self.up.values())
            nd = sum(r['n'] for r in self.down.values())
            self.log.info(f'car->wifi {len(self.up)} topics, {n} sent, {dr} dropped (wifi slow) | wifi->car {len(self.down)} '
                          f'topics, {nd} sent | {len(self.proxies)} service proxies, {self.stats["srv_calls"]} calls')

    def run(self):
        threading.Thread(target=self.cex.spin, daemon=True).start()
        threading.Thread(target=self.wex.spin, daemon=True).start()
        threading.Thread(target=self.sender, daemon=True).start()
        k = 0
        try:
            while True:
                try:
                    self.scan()
                except Exception as e:  # noqa: BLE001
                    self.log.warn(f'scan: {e}', throttle_duration_sec=30.0)
                k += 1
                if k % 10 == 0:
                    self.status()
                time.sleep(1.0)
        except KeyboardInterrupt:
            pass
        finally:
            self.running = False
            self.send_ev.set()
            for ctx in (self.cctx, self.wctx):
                rclpy.try_shutdown(context=ctx)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--car', type=int, default=14)
    ap.add_argument('--wifi', type=int, default=15)
    a, _ = ap.parse_known_args()
    Bridge(a.car, a.wifi).run()


if __name__ == '__main__':
    main()
