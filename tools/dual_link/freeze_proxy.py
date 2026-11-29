"""TCP and UDP forwarder from PORT to TARGET on 127.0.0.1.

While the file FREEZE exists it forwards nothing in either direction and keeps every socket open:
a tether that went silent without closing.

    freeze_proxy.py <port> <target> <freeze file>
"""

import os
import select
import socket
import sys
import threading

PORT, TARGET, FREEZE = int(sys.argv[1]), int(sys.argv[2]), sys.argv[3]


def frozen():
    return os.path.exists(FREEZE)


def pipe(src, dst):
    try:
        while True:
            data = src.recv(65536)
            if not data:
                break
            if not frozen():
                dst.sendall(data)
    except OSError:
        pass


def tcp():
    server = socket.socket()
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(("127.0.0.1", PORT))
    server.listen()
    while True:
        client, _ = server.accept()
        upstream = socket.create_connection(("127.0.0.1", TARGET))
        for s in (client, upstream):
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        threading.Thread(target=pipe, args=(client, upstream), daemon=True).start()
        threading.Thread(target=pipe, args=(upstream, client), daemon=True).start()


def udp():
    local = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    local.bind(("127.0.0.1", PORT))
    upstream = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    upstream.connect(("127.0.0.1", TARGET))
    client = None
    while True:
        ready, _, _ = select.select([local, upstream], [], [])
        if local in ready:
            data, client = local.recvfrom(65536)
            if not frozen():
                upstream.send(data)
        if upstream in ready:
            data = upstream.recv(65536)
            if client and not frozen():
                local.sendto(data, client)


threading.Thread(target=tcp, daemon=True).start()
udp()
