"""Per key: messages that arrived (first copy), copies, and the longest gap between first copies."""

import sys

for path in sys.argv[1:]:
    first = {}
    copies = {}
    sent = 0
    for line in open(path):
        f = line.split()
        if f[0] == "tx":
            sent += 1
            continue
        key, seq, t = f[1], int(f[2]), float(f[3])
        if seq in first.setdefault(key, {}):
            copies[key] = copies.get(key, 0) + 1
        else:
            first[key][seq] = t
    for key, arrivals in sorted(first.items()):
        t = sorted(arrivals.values())
        gap = max(b - a for a, b in zip(t, t[1:]))
        print(
            f"{path} {key}: {len(arrivals)} of {sent}, copies {copies.get(key, 0)}, "
            f"longest gap {gap:.0f} ms"
        )
