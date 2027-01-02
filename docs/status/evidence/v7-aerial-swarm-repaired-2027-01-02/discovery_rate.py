"""Count the discovery packets on a Gazebo transport port: discovery_rate.py PORT SECONDS.

Joins the multicast group beside the session and sends nothing. The lab's PX4
sessions use port 10417 for messages (HARMONIC_DISCOVERY_PORTS).
"""
import re
import socket
import subprocess
import sys
import time

GROUP = '239.255.0.7'
port, seconds = int(sys.argv[1]), float(sys.argv[2])
listing = subprocess.run(['ip', '-4', 'addr'], capture_output=True, text=True).stdout
receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
receiver.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
receiver.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
receiver.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 << 20)
receiver.bind((GROUP, port))
for address in re.findall(r'inet ([\d.]+)', listing):
    receiver.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP,
                        socket.inet_aton(GROUP)+socket.inet_aton(address))
receiver.settimeout(.2)
packets = size = 0
start = time.monotonic()
while time.monotonic()-start < seconds:
    try:
        size += len(receiver.recv(65535))
        packets += 1
    except socket.timeout:
        pass
print(f'{packets/seconds:.0f} packets/s, {size/seconds/1000:.0f} kB/s on port {port}')
