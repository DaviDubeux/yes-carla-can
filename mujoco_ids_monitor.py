#!/usr/bin/env python3
"""
IDS: inter-arrival-time intrusion detection on the virtual bus.

Same idea as defense/id_time_intrusion_detection.py, as a standalone monitor that works over any
transport (incl. macOS udp_multicast) and learns its own baseline, so no pre-built stats JSON is
needed for the demo. Per arbitration_id it learns the normal inter-arrival period during a baseline
window, then flags frames arriving far faster than baseline — which is exactly what injecting extra
*_MIT_CMD frames does (the command ID's effective rate jumps, its gaps collapse).

    python3 mujoco_ids_monitor.py            # learn ~2 s, then watch
"""
import argparse
import time
from collections import defaultdict, deque

from can_transport import open_bus


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--baseline", type=float, default=2.0, help="seconds of clean traffic to learn")
    ap.add_argument("--k", type=float, default=6.0, help="std-devs below baseline mean to flag")
    ap.add_argument("--window", type=int, default=50, help="samples per ID for baseline stats")
    args = ap.parse_args()

    bus = open_bus()
    last_ts = {}
    gaps = defaultdict(lambda: deque(maxlen=args.window))
    baseline = {}  # id -> (mean, std)
    flagged = defaultdict(int)
    last_print = defaultdict(float)  # id -> last alert print time (throttle)

    print(f"[ids] learning baseline for {args.baseline:.0f}s ...")
    t_start = time.monotonic()
    learning = True
    try:
        while True:
            msg = bus.recv(timeout=0.5)
            now = time.monotonic()
            if learning and now - t_start >= args.baseline:
                learning = False
                for cid, g in gaps.items():
                    if len(g) >= 2:
                        m = sum(g) / len(g)
                        var = sum((x - m) ** 2 for x in g) / len(g)
                        baseline[cid] = (m, var ** 0.5)
                ids_str = ", ".join(f"0x{c:X}:{b[0]*1000:.1f}ms" for c, b in baseline.items())
                print(f"[ids] baseline learned -> {ids_str}\n[ids] watching ...")
            if msg is None:
                continue
            cid = msg.arbitration_id
            if cid in last_ts:
                gap = now - last_ts[cid]
                gaps[cid].append(gap)
                if not learning and cid in baseline:
                    m, s = baseline[cid]
                    if gap < m - args.k * s:
                        flagged[cid] += 1
                        if now - last_print[cid] >= 0.5:  # throttle: at most ~2 alerts/s per ID
                            last_print[cid] = now
                            print(f"[ids] ⚠ INTRUSION id=0x{cid:X} gap={gap*1000:.2f}ms "
                                  f"(baseline {m*1000:.2f}±{s*1000:.2f}ms)  hits={flagged[cid]}")
            last_ts[cid] = now
    except KeyboardInterrupt:
        total = sum(flagged.values())
        print(f"\n[ids] stopped. {total} intrusion frames flagged across {len(flagged)} IDs.")
    finally:
        bus.shutdown()


if __name__ == "__main__":
    main()
