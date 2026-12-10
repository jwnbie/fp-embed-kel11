"""Alat Bluetooth untuk robot Ambalancing (RFCOMM langsung, tanpa COM port / pyserial).

Pemakaian (dari folder mana saja):
  python tools/bt.py get
  python tools/bt.py set kp=42 [kd=0.2 ...]
  python tools/bt.py stream 5          -> logs/bt_<timestamp>.csv + ringkasan
  python tools/bt.py fall              -> logs/fall_<timestamp>.csv
Opsi: --addr 20:50:0D:D0:E4:52  --ch 1  --timeout 10

Firmware: baris yang diawali '#' adalah balasan (#OK, #ERR, #GET, #FALL, #END FALL),
baris lain adalah stream CSV 20 Hz: t_ms,angle,pid,p,i,d,left,right,armed,fallen.
arm, motortest, calib, reset ditolak firmware dan juga ditolak di sini.
Semua operasi punya batas waktu; socket selalu ditutup supaya robot bisa
menerima koneksi berikutnya.
"""
import argparse
import math
import os
import socket
import sys
import time

DEFAULT_ADDR = "20:50:0D:D0:E4:52"
DEFAULT_CH = 1                      # scn=1 dari log boot
# CSV ditulis ke <repo>/logs/ (folder ini ada di .git/info/exclude, tidak ikut commit)
LOG_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "logs")
STREAM_HEADER = "t_ms,angle,pid,p,i,d,left,right,armed,fallen"
FORBIDDEN = {"arm", "motortest", "calib", "reset"}
PID_SAT = 254.5                     # |pid| >= ini dihitung saturasi (MAX_PWM 255)


class BtLink:
    def __init__(self, addr, ch, timeout):
        self.sock = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
        self.sock.settimeout(timeout)
        self.sock.connect((addr, ch))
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
                chunk = self.sock.recv(1024)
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
    pairs = args.pairs
    for p in pairs:
        if "=" not in p:
            print(f"format salah: {p} (harus KEY=VAL)")
            return 2
        if p.split("=", 1)[0].lower() in FORBIDDEN:
            print(f"ditolak: {p.split('=', 1)[0]} tidak boleh dikirim lewat BT")
            return 2
    text = link.command("set " + " ".join(pairs), ("#OK", "#ERR"))
    print(text)
    return 0 if text.startswith("#OK") else 1


def cmd_stream(link, args):
    before = parse_get(link.command("get", ("#GET",)))
    rows = []
    t0 = time.monotonic()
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
    after = parse_get(link.command("get", ("#GET",)))

    path = os.path.join(LOG_DIR, f"bt_{stamp()}.csv")
    with open(path, "w", newline="") as f:
        f.write(STREAM_HEADER + "\n")
        for r in rows:
            f.write(",".join(str(x) for x in r) + "\n")

    n = len(rows)
    bal = [r for r in rows if r[8] == 1 and r[9] == 0]
    basis = bal if bal else rows
    label = "balancing" if bal else "SEMUA sampel (tidak ada yang balancing)"
    print(f"file: {path}")
    print(f"sampel: {n} dalam {args.seconds:.0f} s ({n / args.seconds:.1f} Hz, target 20)")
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
    print(f"bt_drop: {after.get('bt_drop')} (awal {before.get('bt_drop')}, "
          f"selama stream +{int(after.get('bt_drop', 0)) - int(before.get('bt_drop', 0))})")
    print(f"loopmax_us: {after.get('loopmax_us')}, ctrlmax_us: {after.get('ctrlmax_us')}")
    return 0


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
    os.makedirs(LOG_DIR, exist_ok=True)

    ap = argparse.ArgumentParser(description="Ambalancing Bluetooth tool (RFCOMM)")
    ap.add_argument("--addr", default=DEFAULT_ADDR)
    ap.add_argument("--ch", type=int, default=DEFAULT_CH)
    ap.add_argument("--timeout", type=float, default=10.0, help="batas waktu connect (s)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("get")
    sp = sub.add_parser("set")
    sp.add_argument("pairs", nargs="+")
    ss = sub.add_parser("stream")
    ss.add_argument("seconds", type=float)
    sub.add_parser("fall")
    args = ap.parse_args()

    handlers = {"get": cmd_get, "set": cmd_set, "stream": cmd_stream, "fall": cmd_fall}
    try:
        with BtLink(args.addr, args.ch, args.timeout) as link:
            return handlers[args.cmd](link, args)
    except (OSError, TimeoutError, ConnectionError) as e:
        print(f"ERROR {type(e).__name__}: {e}")
        return 1


if __name__ == "__main__":
    sys.exit(main())
