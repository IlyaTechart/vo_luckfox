#!/usr/bin/env python3
"""
@file tcp_send.py
@brief Отправитель для tools/tcp_bench.cpp: шлёт на плату кадры фиксированного размера по TCP.

Кадр — случайный шум (как худший случай: такое не сжимается). Режимы:
  без --fps — как можно быстрее (предел канала);
  --fps 30  — ровно столько кадров в секунду (как камера), чтобы посмотреть загрузку процессора платы.

Запуск: python3 tools/tcp_send.py 172.32.0.93 [--port 9000] [--fps 30] [--sec 10] [-W 960 -H 540]
"""
import argparse, os, socket, time


def main():
    ap = argparse.ArgumentParser(description="send fixed-size frames to tcp_bench on the board")
    ap.add_argument("host")
    ap.add_argument("--port", type=int, default=9000)
    ap.add_argument("--fps", type=float, default=0, help="0 = as fast as possible")
    ap.add_argument("--sec", type=float, default=10)
    ap.add_argument("-W", type=int, default=960)
    ap.add_argument("-H", type=int, default=540)
    a = ap.parse_args()
    frame = os.urandom(a.W * a.H)
    s = socket.create_connection((a.host, a.port))
    s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    t0 = time.time()
    n = 0
    while time.time() - t0 < a.sec:
        s.sendall(frame)
        n += 1
        if a.fps > 0:   # ждём своего момента, чтобы шло ровно fps кадров в секунду
            delay = t0 + n / a.fps - time.time()
            if delay > 0:
                time.sleep(delay)
    dt = time.time() - t0
    s.close()
    print("sent %d frames in %.1f s: %.1f fps, %.1f Mbit/s" % (n, dt, n / dt, n * len(frame) * 8 / dt / 1e6))


if __name__ == "__main__":
    main()
