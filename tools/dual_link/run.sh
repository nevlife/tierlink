#!/bin/bash
# run.sh <multilink|duplicate> <a|b> <dual_link binary>: both links for 10 s, then link a or b
# goes silent; the arrivals go to ./out_<mode>_<link>.txt and summary.py reads them.
set -e
here="$(dirname "$0")"
rm -f /tmp/freeze_a /tmp/freeze_b
python3 "$here/freeze_proxy.py" 17501 17447 /tmp/freeze_a &
python3 "$here/freeze_proxy.py" 17502 17447 /tmp/freeze_b &
sleep 1
(sleep 10 && touch "/tmp/freeze_$2") &
"$3" "$1" 17501 17502 20 > "out_$1_$2.txt"
# Run under setsid: this script leads the group, and the proxies go with it.
trap "" TERM
kill -TERM -- -$$
