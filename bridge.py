"""
bridge.py -- COM4 <-> UDP (QGC) + TCP (Docker)

UDP 14560 : local clients such as QGroundControl and the diagnostic scripts.
TCP 14580 : the Docker HIL bridge.

Why TCP for Docker: Docker Desktop's UDP NAT only lets about one datagram
back into the container per datagram sent out, so PX4's telemetry never
arrived. A TCP connection opened from inside the container is full duplex
and reliable.
"""
import serial, socket, threading, time

SERIAL_PORT = "COM4"
BAUD_RATE = 921600
TCP_PORT = 14580

ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.01)
serial_lock = threading.Lock()

udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
udp.bind(("0.0.0.0", 14560))

FIXED_CLIENTS = [("127.0.0.1", 14550), ("127.0.0.1", 14566), ("127.0.0.1", 14570)]
udp_clients = set()

tcp_clients = []
tcp_lock = threading.Lock()

rx_count = 0


def write_serial(data):
    with serial_lock:
        ser.write(data)


def serial_reader():
    """STM32 -> everybody."""
    global rx_count
    while True:
        data = ser.read(4096)
        if not data:
            continue

        rx_count += 1
        if rx_count % 50 == 0:
            with tcp_lock:
                ntcp = len(tcp_clients)
            print("STM32-> %d pkts, last %d B | udp:%d tcp:%d"
                  % (rx_count, len(data), len(udp_clients), ntcp))

        for c in FIXED_CLIENTS:
            try:
                udp.sendto(data, c)
            except OSError:
                pass
        for c in list(udp_clients):
            try:
                udp.sendto(data, c)
            except OSError:
                pass

        with tcp_lock:
            dead = []
            for s in tcp_clients:
                try:
                    s.sendall(data)
                except OSError:
                    dead.append(s)
            for s in dead:
                tcp_clients.remove(s)
                print("tcp client gone")


def udp_reader():
    while True:
        try:
            data, addr = udp.recvfrom(4096)
        except (ConnectionResetError, OSError):
            continue
        if addr not in udp_clients and addr not in FIXED_CLIENTS:
            udp_clients.add(addr)
            print("new udp client: %s:%d" % addr)
        if data and len(data) > 1:
            write_serial(data)


def tcp_client_thread(sock, addr):
    print("tcp client connected: %s:%d" % addr)
    with tcp_lock:
        tcp_clients.append(sock)
    try:
        while True:
            data = sock.recv(4096)
            if not data:
                break
            write_serial(data)
    except OSError:
        pass
    finally:
        with tcp_lock:
            if sock in tcp_clients:
                tcp_clients.remove(sock)
        try:
            sock.close()
        except OSError:
            pass
        print("tcp client disconnected: %s:%d" % addr)


def tcp_server():
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", TCP_PORT))
    srv.listen(5)
    while True:
        sock, addr = srv.accept()
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        threading.Thread(target=tcp_client_thread,
                         args=(sock, addr), daemon=True).start()


threading.Thread(target=serial_reader, daemon=True).start()
threading.Thread(target=udp_reader, daemon=True).start()
threading.Thread(target=tcp_server, daemon=True).start()

print("Bridge ready on %s @ %d" % (SERIAL_PORT, BAUD_RATE))
print("  UDP 14560  -> QGC on 14550, plus 14566 / 14570 and any caller")
print("  TCP %d  -> Docker HIL bridge" % TCP_PORT)

while True:
    time.sleep(1)
