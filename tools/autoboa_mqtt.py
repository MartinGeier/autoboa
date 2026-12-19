"""Autoboa MQTT tool: log the buoy's telemetry to CSV, summarise a log, peek at topics, send commands.

Standard library only (Python 3.8+). The buoy publishes under autoboa/ on broker.hivemq.com.

  python autoboa_mqtt.py log [--out FILE] [--minutes N]   record all autoboa/# messages to CSV
  python autoboa_mqtt.py summary FILE                     GPS drift, compass, navigation and steering check
  python autoboa_mqtt.py peek [TOPIC ...] [--seconds N]   print messages (retained ones first)
  python autoboa_mqtt.py pub TOPIC MESSAGE                send a command, e.g. pub autoboa/dryrun on

Commands the buoy understands: autoboa/stop (any text stops, "clear" releases), autoboa/testmotors,
autoboa/dryrun ("on"/"off"), autoboa/restart, autoboa/settarget ("here" or "<lat>, <lon>").
Never send restart/settarget as retained messages (the buoy ignores them right after connecting anyway).
"""
import argparse
import csv
import datetime as dt
import math
import socket
import statistics
import struct
import sys
import time
import uuid
from collections import Counter

BROKER, PORT = "broker.hivemq.com", 1883
BASE = "autoboa/"
METERS_PER_DEG = 111320.0  # same flat-earth factor as the firmware


# ---------------------------------------------------------------- minimal MQTT 3.1.1 client (QoS 0)

def _str(s):
    b = s.encode()
    return struct.pack("!H", len(b)) + b


def _len(n):
    out = b""
    while True:
        d, n = n % 128, n // 128
        out += bytes([d | (0x80 if n else 0)])
        if not n:
            return out


def _packet(ptype, body):
    return bytes([ptype]) + _len(len(body)) + body


class Mqtt:
    def __init__(self, keepalive=60):
        self.keepalive = keepalive
        self.sock = None
        self.buf = b""
        self.last_sent = 0.0

    def connect(self):
        self.sock = socket.create_connection((BROKER, PORT), timeout=10)
        cid = "autoboa-tool-" + uuid.uuid4().hex[:8]
        body = _str("MQTT") + bytes([4, 0x02]) + struct.pack("!H", self.keepalive) + _str(cid)
        self._send(_packet(0x10, body))
        self.sock.settimeout(0.5)
        self.buf = b""
        # Wait for CONNACK: anything sent before the broker accepted the connection can be lost
        deadline = time.time() + 10
        while time.time() < deadline:
            try:
                chunk = self.sock.recv(4096)
                if not chunk:
                    raise OSError("broker closed the connection")
                self.buf += chunk
            except socket.timeout:
                continue
            parsed = self._next_packet()
            if parsed and parsed[0] >> 4 == 2:
                if len(parsed[1]) > 1 and parsed[1][1] != 0:
                    raise OSError(f"broker refused the connection (code {parsed[1][1]})")
                return
        raise OSError("no CONNACK from the broker")

    def _send(self, data):
        self.sock.sendall(data)
        self.last_sent = time.time()

    def subscribe(self, topics):
        body = struct.pack("!H", 1) + b"".join(_str(t) + b"\x00" for t in topics)
        self._send(_packet(0x82, body))

    def publish(self, topic, payload):
        self._send(_packet(0x30, _str(topic) + payload.encode()))

    def disconnect(self):
        try:
            self._send(b"\xe0\x00")
            self.sock.close()
        except OSError:
            pass

    def messages(self):
        """Yields (topic, payload, retained) while keeping the connection alive; returns on disconnect."""
        while True:
            if time.time() - self.last_sent > self.keepalive / 2:
                self._send(b"\xc0\x00")  # PINGREQ
            try:
                chunk = self.sock.recv(4096)
                if not chunk:
                    return
                self.buf += chunk
            except socket.timeout:
                yield None
                continue
            while True:
                parsed = self._next_packet()
                if parsed is None:
                    break
                ptype, body = parsed
                if ptype >> 4 == 3:  # PUBLISH
                    tlen = struct.unpack("!H", body[:2])[0]
                    topic = body[2:2 + tlen].decode(errors="replace")
                    offset = 2 + tlen + (2 if (ptype >> 1) & 0x03 else 0)  # skip packet id for QoS > 0
                    yield topic, body[offset:].decode(errors="replace"), bool(ptype & 0x01)

    def _next_packet(self):
        if len(self.buf) < 2:
            return None
        mult, length, i = 1, 0, 1
        while True:
            if i >= len(self.buf):
                return None
            b = self.buf[i]
            length += (b & 0x7F) * mult
            mult *= 128
            i += 1
            if not b & 0x80:
                break
        if len(self.buf) < i + length:
            return None
        ptype, body = self.buf[0], self.buf[i:i + length]
        self.buf = self.buf[i + length:]
        return ptype, body


# ---------------------------------------------------------------- commands

def cmd_peek(args):
    topics = args.topics or [BASE + "#"]
    client = Mqtt()
    client.connect()
    client.subscribe(topics)
    end = time.time() + args.seconds
    for msg in client.messages():
        if time.time() > end:
            break
        if msg:
            topic, payload, retained = msg
            print(f"{topic}{' (retained)' if retained else ''}: {payload}")
    client.disconnect()


def cmd_pub(args):
    client = Mqtt()
    client.connect()  # returns once the broker has accepted the connection
    client.publish(args.topic, args.message)
    time.sleep(0.5)
    client.disconnect()
    print(f"sent {args.topic}: {args.message}")


def cmd_log(args):
    out = args.out or f"autoboa_{dt.datetime.now():%Y%m%d_%H%M%S}.csv"
    end = time.time() + args.minutes * 60 if args.minutes else None
    latest = {}
    count = 0
    last_status = time.time()
    print(f"logging {BASE}# to {out}" + (f" for {args.minutes} min" if end else " until Ctrl+C"))
    with open(out, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["time", "epoch", "topic", "payload", "retained"])
        try:
            while end is None or time.time() < end:
                client = Mqtt()
                try:
                    client.connect()
                    client.subscribe([BASE + "#"])
                    for msg in client.messages():
                        now = time.time()
                        if msg:
                            topic, payload, retained = msg
                            writer.writerow([dt.datetime.fromtimestamp(now).isoformat(timespec="milliseconds"),
                                             f"{now:.3f}", topic, payload, int(retained)])
                            f.flush()
                            latest[topic.removeprefix(BASE)] = payload
                            count += 1
                        if now - last_status >= 30:
                            last_status = now
                            g = latest.get
                            print(f"{dt.datetime.now():%H:%M:%S} {count} msgs | sats {g('SatelliteCount', '-')[:4]}"
                                  f" hdop {g('HDOP', '-')[:5]} fix {g('FixQuality', '-')}"
                                  f" | heading {g('SmoothedHeading', '-')[:6]} | dist {g('TargetDistance', '-')[:5]}"
                                  f" | {g('NavigationState', '-')} / {g('NavigationMode', '-')}"
                                  f" | dry run {g('DryRunState', '-')}")
                        if end is not None and now >= end:
                            break
                except OSError as e:
                    print(f"connection problem ({e}), reconnecting in 5 s")
                    time.sleep(5)
                finally:
                    client.disconnect()
        except KeyboardInterrupt:
            pass
    print(f"saved {count} messages to {out}")


def _num(text):
    try:
        return float(text)
    except (TypeError, ValueError):
        return None


def _pct(values, p):
    values = sorted(values)
    if not values:
        return float("nan")
    k = (len(values) - 1) * p / 100
    lo, hi = math.floor(k), math.ceil(k)
    return values[lo] + (values[hi] - values[lo]) * (k - lo)


def cmd_summary(args):
    rows = []
    with open(args.file, newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            r["epoch"] = float(r["epoch"])
            r["topic"] = r["topic"].removeprefix(BASE)
            rows.append(r)
    if not rows:
        print("log is empty")
        return
    live = [r for r in rows if r["retained"] != "1"]
    t0, t1 = rows[0]["epoch"], rows[-1]["epoch"]
    print(f"Log {args.file}: {len(rows)} messages over {(t1 - t0) / 60:.1f} min"
          f" ({dt.datetime.fromtimestamp(t0):%Y-%m-%d %H:%M} to {dt.datetime.fromtimestamp(t1):%H:%M})\n")

    last = {}
    for r in rows:
        last[r["topic"]] = r["payload"]
    print("Status (last values)")
    for key in ("Firmware", "WifiNetwork", "IpAddress", "MqttState", "GpsConfig", "DryRunState", "StopState",
                "BatteryVoltage"):
        if key in last:
            print(f"  {key}: {last[key]}")

    def series(topic):
        return [(r["epoch"], _num(r["payload"])) for r in live if r["topic"] == topic and _num(r["payload"]) is not None]

    # GPS quality
    sats = [v for _, v in series("SatelliteCount")]
    hdop = [v / 100 for _, v in series("HDOP")]
    fixq = Counter(r["payload"] for r in live if r["topic"] == "FixQuality")
    print("\nGPS quality")
    if sats:
        print(f"  satellites: min {min(sats):.0f}, median {statistics.median(sats):.0f}, max {max(sats):.0f}")
    if hdop:
        print(f"  HDOP: min {min(hdop):.2f}, median {statistics.median(hdop):.2f}, max {max(hdop):.2f}"
              "  (below 1.2 is good)")
    if fixq:
        total = sum(fixq.values())
        print("  fix quality: " + ", ".join(f"{k} = {100 * v / total:.0f}%" for k, v in sorted(fixq.items()))
              + "  (2 = EGNOS-corrected)")

    # GPS drift while standing still
    for topic in ("RawPosition", "SmoothedPosition"):
        pts = []
        for r in live:
            if r["topic"] == topic:
                try:
                    la, lo = (float(x) for x in r["payload"].split(","))
                    pts.append((la, lo))
                except ValueError:
                    pass
        if len(pts) < 5:
            continue
        mla = statistics.fmean(p[0] for p in pts)
        mlo = statistics.fmean(p[1] for p in pts)
        k = math.cos(math.radians(mla))
        dists = [math.hypot((la - mla) * METERS_PER_DEG, (lo - mlo) * METERS_PER_DEG * k) for la, lo in pts]
        print(f"\nGPS drift, {topic} ({len(pts)} fixes, only meaningful if the buoy stood still)")
        print(f"  mean position: {mla:.7f}, {mlo:.7f}")
        print(f"  distance from mean: 50% within {_pct(dists, 50):.2f} m, 95% within {_pct(dists, 95):.2f} m,"
              f" max {max(dists):.2f} m")
    print("  firmware radii: stop inside 3 m, restart beyond 5 m")

    # Compass
    heading = [v for _, v in series("SmoothedHeading")]
    if heading:
        print(f"\nCompass: last smoothed heading {heading[-1]:.1f} deg ({len(heading)} readings)")

    # Navigation timeline
    print("\nNavigation timeline")
    prev = {}
    shown = 0
    for r in live:
        if r["topic"] in ("NavigationState", "NavigationMode", "StopState", "DryRunState", "Log"):
            if r["topic"] != "Log" and prev.get(r["topic"]) == r["payload"]:
                continue
            prev[r["topic"]] = r["payload"]
            if shown < 60:
                print(f"  {dt.datetime.fromtimestamp(r['epoch']):%H:%M:%S} {r['topic']}: {r['payload']}")
            shown += 1
    if shown > 60:
        print(f"  ... {shown - 60} more")
    if shown == 0:
        print("  (no navigation messages)")

    # Steering direction check: positive HeadingError (target to the right) must command a right turn,
    # i.e. left motor faster than right. Uses the commanded speeds, which are published in dry run too.
    left = right = None
    mode = None
    agree = disagree = 0
    for r in live:
        t, v = r["topic"], _num(r["payload"])
        if t == "LeftMotorSpeed" and v is not None:
            left = v
        elif t == "RightMotorSpeed" and v is not None:
            right = v
        elif t == "NavigationMode":
            mode = r["payload"]
        elif t == "HeadingError" and v is not None and left is not None and right is not None:
            if mode not in ("Rotating", "Moving Forward") or abs(v) < 3 or left == right:
                continue
            turning_right = left > right
            if (v > 0) == turning_right:
                agree += 1
            else:
                disagree += 1
    print("\nSteering direction check (HeadingError > 0 means target is to the right -> must turn right)")
    if agree + disagree == 0:
        print("  no samples: needs the buoy navigating (or dry run) with the target off to one side")
    else:
        verdict = "OK" if agree > disagree else "WRONG WAY -> flip STEERING_SIGN"
        print(f"  {agree} samples turn toward the target, {disagree} away: {verdict}")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("log")
    s.add_argument("--out")
    s.add_argument("--minutes", type=float)
    s.set_defaults(func=cmd_log)
    s = sub.add_parser("summary")
    s.add_argument("file")
    s.set_defaults(func=cmd_summary)
    s = sub.add_parser("peek")
    s.add_argument("topics", nargs="*")
    s.add_argument("--seconds", type=float, default=8)
    s.set_defaults(func=cmd_peek)
    s = sub.add_parser("pub")
    s.add_argument("topic")
    s.add_argument("message")
    s.set_defaults(func=cmd_pub)
    args = p.parse_args()
    args.func(args)


if __name__ == "__main__":
    sys.exit(main())
