#!/usr/bin/env python3
"""netmon: 20 Hz log of the car's WiFi and GL-5 link, to tell "the GL-5 stopped sending" from "gl5_node was blocked".
    python3 ~/unicorn_ws/tools/netmon.py [minutes=30]      -> ~/netmon/netmon_<MMDD_HHMMSS>.csv
Columns (per 50 ms sample, wall time t):
  wl_txB wl_txP        WiFi bytes / packets sent since the last sample
  wl_qlen wl_qdrop     WiFi qdisc backlog (packets) and cumulative drops
  sig bitrate retries failed   WiFi signal dBm, tx bitrate Mbit/s, cumulative tx retries / failures (iw, every 0.5 s)
  gl_rxP               packets received from the GL-5 (enp86s0) since the last sample  -> 0 = the sensor sent nothing
  gl_sock_q            gl5_node UDP receive queue bytes (/proc/net/udp, port 3000)
  gl5_wchan            kernel functions the gl5_node threads sleep in (sock_alloc_send_pskb / sock_wait... = blocked sending)
Read-only, no root needed."""
import os, re, subprocess, sys, time

WL, GL, GLPORT = 'wlo1', 'enp86s0', 3000

def netdev():
    out = {}
    for l in open('/proc/net/dev'):
        if ':' in l:
            n, v = l.split(':', 1); v = v.split()
            out[n.strip()] = (int(v[0]), int(v[1]), int(v[8]), int(v[9]))   # rxB rxP txB txP
    return out

def qdisc():
    try:
        s = subprocess.run(['tc', '-s', 'qdisc', 'show', 'dev', WL], capture_output=True, text=True, timeout=1).stdout
        drop = sum(int(x) for x in re.findall(r'dropped (\d+)', s)); qlen = sum(int(x) for x in re.findall(r'backlog \S+ (\d+)p', s))
        return qlen, drop
    except Exception:
        return -1, -1

def iw():
    try:
        s = subprocess.run(['iw', 'dev', WL, 'station', 'dump'], capture_output=True, text=True, timeout=1).stdout
        g = lambda p: (re.search(p, s) or [None, '-1'])[1]
        return g(r'signal:\s*(-?\d+)'), g(r'tx bitrate:\s*([\d.]+)'), g(r'tx retries:\s*(\d+)'), g(r'tx failed:\s*(\d+)')
    except Exception:
        return '-1', '-1', '-1', '-1'

def gl5_pid():
    for p in os.listdir('/proc'):
        if p.isdigit():
            try:
                if b'gl5_node' in open(f'/proc/{p}/cmdline', 'rb').read().split(b'\0')[0]:
                    return p
            except Exception:
                pass
    return None

def wchans(pid):
    out = set()
    try:
        for t in os.listdir(f'/proc/{pid}/task'):
            try:
                w = open(f'/proc/{pid}/task/{t}/wchan').read().strip()
                if w and w != '0':
                    out.add(w)
            except Exception:
                pass
    except Exception:
        return 'nopid'
    return '|'.join(sorted(out))

def sockq():
    for l in open('/proc/net/udp'):
        f = l.split()
        if len(f) > 4 and f[1].endswith(':%04X' % GLPORT):
            return int(f[4].split(':')[1], 16)
    return -1

def main(minutes=30.0):
    d = os.path.expanduser('~/netmon'); os.makedirs(d, exist_ok=True)
    fn = os.path.join(d, time.strftime('netmon_%m%d_%H%M%S.csv'))
    f = open(fn, 'w', buffering=1)
    f.write('t,wl_txB,wl_txP,wl_qlen,wl_qdrop,sig,bitrate,retries,failed,gl_rxP,gl_sock_q,gl5_wchan\n')
    print('netmon ->', fn, flush=True)
    prev = netdev(); pid = gl5_pid(); w = iw(); k = 0; t_end = time.time() + minutes * 60
    while time.time() < t_end:
        time.sleep(0.05); k += 1
        cur = netdev(); t = time.time()
        if k % 10 == 0:
            w = iw()
            if pid is None or not os.path.exists(f'/proc/{pid}'):
                pid = gl5_pid()
        q = qdisc()
        a, b = cur.get(WL, (0,) * 4), prev.get(WL, (0,) * 4); c, e = cur.get(GL, (0,) * 4), prev.get(GL, (0,) * 4)
        f.write(f'{t:.3f},{a[2]-b[2]},{a[3]-b[3]},{q[0]},{q[1]},{w[0]},{w[1]},{w[2]},{w[3]},{c[1]-e[1]},{sockq()},{wchans(pid) if pid else "nopid"}\n')
        prev = cur

if __name__ == '__main__':
    main(*(float(x) for x in sys.argv[1:2]))
