"""Alat perintah teks untuk robot Ambalancing lewat WiFi (TCP).

Laptop harus tersambung ke WiFi robot "Ambalancing_mk2".

Pemakaian (dari folder mana saja):
  python tools/robot.py get
  python tools/robot.py set kp=42 [kd=0.2 ...]
  python tools/robot.py stream 5          -> logs/tcp_<timestamp>.csv + ringkasan
  python tools/robot.py fall              -> logs/fall_<timestamp>.csv
Opsi: --host 192.168.4.1  --port 3333  --timeout 5

Firmware: baris yang diawali '#' adalah balasan (#OK, #ERR, #GET, #FALL, #END FALL),
baris lain adalah stream CSV 20 Hz: t_ms,angle,pid,p,i,d,left,right,armed,fallen.
arm, motortest, calib, reset ditolak firmware dan juga ditolak di sini.
Semua operasi punya batas waktu; socket selalu ditutup.
"""
import argparse
import math
import os
import socket
import sys
import time

DEFAULT_HOST = "192.168.4.1"
DEFAULT_PORT = 3333
# CSV ditulis ke <repo>/logs/ (folder ini ada di .git/info/exclude, tidak ikut commit)
LOG_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "logs")
STREAM_HEADER = "t_ms,angle,pid,p,i,d,left,right,armed,fallen"
FORBIDDEN = {"arm", "motortest", "calib", "reset"}
PID_SAT = 254.5                     # |pid| >= ini dihitung saturasi (MAX_PWM 255)


class RobotLink:
    def __init__(self, host, port, timeout, retries=1):
        last = None
        for attempt in range(retries + 1):
            try:
                self.sock = socket.create_connection((host, port), timeout=timeout)
                break
            except (socket.timeout, TimeoutError, ConnectionRefusedError, OSError) as e:
                last = e
                if attempt < retries:
                    print(f"connect gagal ({type(e).__name__}: {e}), ulangi...", file=sys.stderr)
                    time.sleep(1)
        else:
            raise last
        self.sock.settimeout(0.2)   # recv pendek, batas total diatur pemanggil
        self.buf = b""

    def close(self):
        try:
            self.sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self.sock.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def send(self, line):
        self.sock.sendall((line.strip() + "\n").encode("ascii"))

    def lines(self, deadline):
        """Hasilkan baris yang diterima sampai deadline (time.monotonic())."""
        while time.monotonic() < deadline:
            while b"\n" in self.buf:
                raw, self.buf = self.buf.split(b"\n", 1)
                text = raw.decode("utf-8", "replace").strip()
                if text:
                    yield text
            try:
                chunk = self.sock.recv(4096)
            except socket.timeout:
                continue
            if not chunk:
                raise ConnectionError("robot menutup koneksi")
            self.buf += chunk

    def command(self, line, prefixes, timeout=5.0):
        """Kirim perintah, tunggu balasan yang diawali salah satu prefix."""
        self.send(line)
        for text in self.lines(time.monotonic() + timeout):
            if text.startswith(prefixes):
                return text
        raise TimeoutError(f"tidak ada balasan untuk '{line}' dalam {timeout:.0f} s")


def parse_get(text):
    body = text[len("#GET"):].strip()
    return dict(kv.split("=", 1) for kv in body.split(",") if "=" in kv)


def stamp():
    return time.strftime("%Y%m%d_%H%M%S")


def cmd_get(link, args):
    text = link.command("get", ("#GET", "#ERR"))
    print(text)
    return 0 if text.startswith("#GET") else 1


def cmd_set(link, args):
    text = link.command("set " + " ".join(args.pairs), ("#OK", "#ERR"))
    print(text)
    return 0 if text.startswith("#OK") else 1


def check_pairs(pairs):
    for p in pairs:
        if "=" not in p:
            return f"format salah: {p} (harus KEY=VAL)"
        if p.split("=", 1)[0].lower() in FORBIDDEN:
            return f"ditolak: {p.split('=', 1)[0]} tidak boleh dikirim lewat perintah teks"
    return None


def summarize(rows, seconds, path, before, after, error):
    n = len(rows)
    bal = [r for r in rows if r[8] == 1 and r[9] == 0]
    basis = bal if bal else rows
    label = "balancing" if bal else "SEMUA sampel (tidak ada yang balancing)"
    print(f"file: {path}")
    if error:
        print(f"PERINGATAN: stream terputus ({error}); data di atas hanya sampai titik itu")
    print(f"sampel: {n} dalam {seconds:.1f} s ({n / seconds:.1f} Hz, target 20)" if seconds > 0 else f"sampel: {n}")
    print(f"balancing samples: {len(bal)}")
    if basis:
        ang = [r[1] for r in basis]
        pid = [r[2] for r in basis]
        mean_a = sum(ang) / len(ang)
        std_a = math.sqrt(sum((a - mean_a) ** 2 for a in ang) / len(ang))
        print(f"basis statistik: {label}")
        print(f"avg PID: {sum(pid) / len(pid):.2f}")
        print(f"avg angle: {mean_a:.3f} deg, std angle: {std_a:.3f} deg")
        print(f"PID saturasi (|pid| >= {PID_SAT}): {sum(1 for p in pid if abs(p) >= PID_SAT)}")
    if before and after:
        print(f"drop: {after.get('drop')} (awal {before.get('drop')}, "
              f"selama stream +{int(after.get('drop', 0)) - int(before.get('drop', 0))})")
        print(f"loopmax_us: {after.get('loopmax_us')}, ctrlmax_us: {after.get('ctrlmax_us')}, "
              f"heap: {after.get('heap')}, minheap: {after.get('minheap')}, "
              f"mpufail: {after.get('mpufail')}, wdtrip: {after.get('wdtrip')}")
    else:
        print("get penutup tidak didapat (koneksi putus)")


def cmd_stream(link, args):
    before = parse_get(link.command("get", ("#GET",)))
    rows = []
    error = None
    t0 = time.monotonic()
    try:
        for text in link.lines(t0 + args.seconds):
            if text.startswith("#") or text.startswith("t_ms"):
                continue
            parts = text.split(",")
            if len(parts) != 10:
                continue
            try:
                rows.append([int(parts[0])] + [float(x) for x in parts[1:6]] + [int(x) for x in parts[6:]])
            except ValueError:
                continue
    except (OSError, ConnectionError) as e:
        error = f"{type(e).__name__}: {e}"
    elapsed = time.monotonic() - t0

    after = None
    if error is None:
        try:
            after = parse_get(link.command("get", ("#GET",)))
        except (OSError, TimeoutError, ConnectionError) as e:
            error = f"get penutup: {type(e).__name__}: {e}"

    path = os.path.join(LOG_DIR, f"tcp_{stamp()}.csv")
    with open(path, "w", newline="") as f:
        f.write(STREAM_HEADER + "\n")
        for r in rows:
            f.write(",".join(str(x) for x in r) + "\n")

    summarize(rows, elapsed, path, before, after, error)
    return 0 if error is None else 1


def cmd_fall(link, args):
    link.send("fall")
    out = []
    started = False
    for text in link.lines(time.monotonic() + 30):
        if not started:
            if text.startswith("#ERR"):
                print(text)
                return 1
            if text.startswith("#FALL"):
                print(text)
                started = True
            continue
        if text.startswith("#END FALL"):
            break
        if text.startswith("#ERR"):
            print(text)
            return 1
        if text.startswith("#"):
            continue
        if text.startswith("t_ms") or text.count(",") == 9:
            out.append(text)
    else:
        print("timeout: #END FALL tidak diterima dalam 30 s")
        return 1

    path = os.path.join(LOG_DIR, f"fall_{stamp()}.csv")
    with open(path, "w", newline="") as f:
        f.write("\n".join(out) + "\n")
    print(f"file: {path} ({max(len(out) - 1, 0)} sampel)")
    return 0


def main():
    ap = argparse.ArgumentParser(description="Ambalancing perintah teks lewat WiFi (TCP)")
    ap.add_argument("--host", default=DEFAULT_HOST)
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--timeout", type=float, default=5.0, help="batas waktu connect (s)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("get")
    sp = sub.add_parser("set")
    sp.add_argument("pairs", nargs="+")
    ss = sub.add_parser("stream")
    ss.add_argument("seconds", type=float)
    sub.add_parser("fall")
    args = ap.parse_args()

    if args.cmd == "set":
        problem = check_pairs(args.pairs)
        if problem:
            print(problem)
            return 2

    os.makedirs(LOG_DIR, exist_ok=True)
    handlers = {"get": cmd_get, "set": cmd_set, "stream": cmd_stream, "fall": cmd_fall}
    try:
        with RobotLink(args.host, args.port, args.timeout) as link:
            return handlers[args.cmd](link, args)
    except (OSError, TimeoutError, ConnectionError) as e:
        print(f"ERROR {type(e).__name__}: {e}")
        return 1


if __name__ == "__main__":
    sys.exit(main())
