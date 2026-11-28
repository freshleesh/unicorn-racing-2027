#!/usr/bin/env python3
"""stallmon: 20 Hz log to find what freezes gl5_node (GL-5 gaps, 2026-11-23).
    python3 ~/unicorn_ws/tools/stallmon.py [minutes=60]   -> ~/netmon/stall_<MMDD_HHMMSS>.csv
Per 50 ms sample (wall time t, same clock as ~/gl5diag/*.csv):
  gl_rxP          packets received by the NIC from the GL-5 (enp86s0) in the interval -> 0 during a gap = sensor sent nothing
  udp_drop        cumulative kernel UDP receive-buffer drops
  idle            share of CPU time idle over all cores in the interval (0..1)
  run blk         runnable / blocked (D state) tasks right now
  mhz             average core clock
  gl5_states      state of every gl5_node thread (R run, S sleep, D uninterruptible)
  gl5_wchan       distinct kernel wait points of the gl5_node threads (e.g. futex_wait = user lock, sock_alloc_send_pskb /
                  sk_stream_wait_memory / sock_wait... = blocked sending, ep_poll = idle waiting for data)
  lvx_wchan       same for livox_ros_driver2
  wl_txB wl_qlen  WiFi bytes sent in the interval, WiFi qdisc backlog (packets)
  sig bitrate     WiFi signal dBm / tx bitrate Mbit/s (every 0.5 s)
  gl5_cpu_ms      CPU ms gl5_node got in the interval
  top             the 4 processes that used the most CPU in the interval (name:ms)
Read-only, no root."""
import os, sys, time

GL = 'enp86s0'
HZ = os.sysconf('SC_CLK_TCK')

def nic():
    for l in open('/proc/net/dev'):
        if l.strip().startswith(GL + ':'):
            return int(l.split(':', 1)[1].split()[1])
    return 0

def udp_drop():
    L = [l.split() for l in open('/proc/net/snmp') if l.startswith('Udp:')]
    return int(L[1][L[0].index('RcvbufErrors')])

def cpu():
    f = open('/proc/stat').read().split('\n'); c = [int(x) for x in f[0].split()[1:]]
    run = blk = 0
    for l in f:
        if l.startswith('procs_running'): run = int(l.split()[1])
        if l.startswith('procs_blocked'): blk = int(l.split()[1])
    return sum(c), c[3] + c[4], run, blk

def mhz():
    v = []
    for l in open('/proc/cpuinfo'):
        if l.startswith('cpu MHz'): v.append(float(l.split(':')[1]))
    return sum(v) / len(v) if v else 0

def procs():
    out = {}
    for p in os.listdir('/proc'):
        if p.isdigit():
            try:
                s = open(f'/proc/{p}/stat').read(); r = s.rsplit(')', 1)
                name = r[0].split('(', 1)[1]; f = r[1].split()
                out[int(p)] = (name, int(f[11]) + int(f[12]))
            except Exception:
                pass
    return out

def gl5(pid):
    st = []
    try:
        for t in sorted(os.listdir(f'/proc/{pid}/task')):
            s = open(f'/proc/{pid}/task/{t}/stat').read().rsplit(')', 1)[1].split()[0]
            if s != 'R':
                try: w = open(f'/proc/{pid}/task/{t}/wchan').read().strip()
                except Exception: w = '?'
                st.append(f'{s}:{w}' if s == 'D' else s)
            else:
                st.append('R')
    except Exception:
        return 'nopid'
    return ''.join(x if len(x) == 1 else f'[{x}]' for x in st)

WL = 'wlo1'

def wchans(pid):
    out = set()
    try:
        for t in os.listdir(f'/proc/{pid}/task'):
            try:
                w = open(f'/proc/{pid}/task/{t}/wchan').read().strip()
                if w and w != '0': out.add(w)
            except Exception:
                pass
    except Exception:
        return 'nopid'
    return '|'.join(sorted(out))

def wl():
    for l in open('/proc/net/dev'):
        if l.strip().startswith(WL + ':'):
            return int(l.split(':', 1)[1].split()[8])
    return 0

def qlen():
    import re, subprocess
    try:
        s = subprocess.run(['tc', '-s', 'qdisc', 'show', 'dev', WL], capture_output=True, text=True, timeout=1).stdout
        return sum(int(x) for x in re.findall(r'backlog \S+ (\d+)p', s))
    except Exception:
        return -1

def iw():
    import re, subprocess
    try:
        s = subprocess.run(['iw', 'dev', WL, 'link'], capture_output=True, text=True, timeout=1).stdout
        g = lambda p: (re.search(p, s) or [None, '-1'])[1]
        return g(r'signal:\s*(-?\d+)'), g(r'tx bitrate:\s*([\d.]+)')
    except Exception:
        return '-1', '-1'

def main(minutes=60.0):
    d = os.path.expanduser('~/netmon'); os.makedirs(d, exist_ok=True)
    fn = os.path.join(d, time.strftime('stall_%m%d_%H%M%S.csv')); f = open(fn, 'w', buffering=1)
    f.write('t,gl_rxP,udp_drop,idle,run,blk,mhz,gl5_states,gl5_cpu_ms,gl5_wchan,lvx_wchan,wl_txB,wl_qlen,sig,bitrate,top\n'); print('stallmon ->', fn, flush=True)
    pn, pc, pp, pw, sg = nic(), cpu(), procs(), wl(), iw(); end = time.time() + minutes * 60; k = 0
    gpid = next((p for p, v in pp.items() if v[0] == 'gl5_node'), None)
    while time.time() < end:
        time.sleep(0.05); k += 1
        n, c, P, w = nic(), cpu(), procs(), wl(); t = time.time()
        if k % 10 == 0: sg = iw()
        lpid = next((p for p, v in P.items() if v[0].startswith('livox_ros_driv')), None)
        if gpid not in P: gpid = next((p for p, v in P.items() if v[0] == 'gl5_node'), None)
        dt_all = c[0] - pc[0]; idle = (c[1] - pc[1]) / dt_all if dt_all else 1.0
        use = sorted(((P[p][1] - pp[p][1], P[p][0]) for p in P if p in pp and P[p][1] > pp[p][1]), reverse=True)[:4]
        g_ms = (P[gpid][1] - pp[gpid][1]) * 1000 / HZ if gpid in P and gpid in pp else -1
        f.write(f'{t:.3f},{n-pn},{udp_drop()},{idle:.2f},{c[2]},{c[3]},{mhz() if k % 4 == 0 else 0:.0f},'
                f'{gl5(gpid) if gpid else "nopid"},{g_ms:.0f},{wchans(gpid) if gpid else "nopid"},{wchans(lpid) if lpid else "nopid"},'
                f'{w-pw},{qlen()},{sg[0]},{sg[1]},{" ".join(f"{nm}:{u*1000//HZ}" for u, nm in use)}\n')
        pn, pc, pp, pw = n, c, P, w

if __name__ == '__main__':
    main(*(float(x) for x in sys.argv[1:2]))
