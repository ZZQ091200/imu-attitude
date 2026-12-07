#!/usr/bin/env python3
"""IMU-ATT receiver (Mac side).

The board alone decides its mode; this program only follows it:
  * low-speed  (board in deep sleep): every periodic advertisement is logged to
    reports.csv. Packets carry the two previous readings, so a missed
    advertisement is back-filled from the next one.
  * high-speed (board awake after BOOT): connect, subscribe to 50 Hz attitude
    notifications and forward them to the UI.
UI: http://127.0.0.1:8765 (also shown by the IMU Monitor app window).

Run:  .venv/bin/python receiver.py
"""
import asyncio
import csv
import json
import struct
import time
from datetime import datetime, timedelta
from pathlib import Path

from aiohttp import web, WSMsgType
from bleak import BleakClient, BleakScanner

HERE = Path(__file__).resolve().parent
CSV_PATH = HERE / "reports.csv"
COMPANY_ID = 0xFFFF
DATA_UUID = "a5e0f001-6c1d-4a5e-9b0a-1d2c3e4f5a60"
CMD_UUID = "a5e0f002-6c1d-4a5e-9b0a-1d2c3e4f5a60"
PORT = 8765
COMMANDS = {"zero_yaw": 0x01, "set_level": 0x03, "calib6": 0x04, "clear_level": 0x05, "cancel": 0x06}
HIST_NONE = 0x7FFF
FIELDS = ["time", "seq", "roll_deg", "pitch_deg", "battery_pct", "charging", "stationary",
          "temp_c", "rssi", "backfilled", "session"]

clients: set = set()
reports: list[dict] = []          # chronological
device = {"mode": "low", "battery": None, "charging": False, "interval_min": None,
          "last_seen": None, "hz": 0.0}
ble_client: BleakClient | None = None
connecting = False
session = 0                        # increments when the board's seq restarts (cold boot)
session_seqs: set[int] = set()
last_seq: int | None = None
last_notify = 0.0


def log(msg):
    print(f"[{datetime.now().strftime('%H:%M:%S')}] {msg}", flush=True)


def now_iso():
    return datetime.now().isoformat(timespec="seconds")


async def broadcast(obj):
    if not clients:
        return
    s = json.dumps(obj)
    for ws in list(clients):
        try:
            await ws.send_str(s)
        except Exception:
            clients.discard(ws)


def spawn(coro):
    asyncio.get_running_loop().create_task(coro)


# ------------------------------------------------------------------ storage
def row_to_csv(r):
    return [r["time"], r["seq"], r["roll"], r["pitch"], "" if r["battery"] is None else r["battery"],
            int(r["charging"]), int(r["stationary"]), "" if r["temp"] is None else r["temp"],
            "" if r["rssi"] is None else r["rssi"], int(r["backfilled"]), r["session"]]


def csv_to_row(d):
    num = lambda v, f=float: None if v in (None, "", "None") else f(v)
    return {
        "time": d["time"], "seq": int(d["seq"]), "roll": float(d["roll_deg"]), "pitch": float(d["pitch_deg"]),
        "battery": num(d.get("battery_pct"), int), "charging": d.get("charging") == "1",
        "stationary": d.get("stationary") == "1", "temp": num(d.get("temp_c"), int),
        "rssi": num(d.get("rssi"), int), "backfilled": d.get("backfilled") == "1",
        "session": int(d.get("session") or 0),
    }


def save_rows(rows):
    new = not CSV_PATH.exists()
    with CSV_PATH.open("a", newline="") as f:
        w = csv.writer(f)
        if new:
            w.writerow(FIELDS)
        for r in rows:
            w.writerow(row_to_csv(r))


def load():
    """Load history; migrates the v1 file (no backfilled/session columns)."""
    global session, last_seq
    if not CSV_PATH.exists():
        return
    with CSV_PATH.open() as f:
        rows = [csv_to_row(d) for d in csv.DictReader(f)]
    with CSV_PATH.open() as f:
        header = next(csv.reader(f), [])
    if "session" not in header:
        # v1: infer sessions from seq restarts, then rewrite with the v2 header
        s, prev = 0, None
        for r in rows:
            if prev is not None and r["seq"] <= prev:
                s += 1
            r["session"], prev = s, r["seq"]
        CSV_PATH.rename(CSV_PATH.with_suffix(".v1.bak"))
        save_rows(rows)
        log(f"migrated {len(rows)} v1 rows")
    rows.sort(key=lambda r: r["time"])
    reports.extend(rows)
    if rows:
        session = max(r["session"] for r in rows)
        session_seqs.update(r["seq"] for r in rows if r["session"] == session)
        last_seq = max(session_seqs)


def stats():
    """Delivery statistics over all sessions (by sequence number)."""
    by = {}
    for r in reports:
        by.setdefault(r["session"], []).append(r)
    expected = direct = filled = 0
    for rs in by.values():
        seqs = {r["seq"] for r in rs}
        expected += max(seqs) - min(seqs) + 1
        filled += sum(1 for r in rs if r["backfilled"])
        direct += sum(1 for r in rs if not r["backfilled"])
    return {"expected": expected, "direct": direct, "backfilled": filled,
            "missing": max(0, expected - direct - filled)}


# ------------------------------------------------------------------ packets
def parse_adv(data: bytes):
    if len(data) < 13 or data[0:2] != b"IA":
        return None
    ver, typ, seq, roll, pitch, bat, flags, temp = struct.unpack_from("<BBHhhBBb", data, 2)
    p = {
        "ver": ver, "type": typ, "seq": seq, "roll": roll / 100, "pitch": pitch / 100,
        "battery": None if bat == 0xFF else bat, "charging": bool(flags & 1),
        "stationary": bool(flags & 2), "temp": temp, "interval_min": None, "hist": [],
    }
    if ver >= 2 and len(data) >= 22:
        im, r1, p1, r2, p2 = struct.unpack_from("<Bhhhh", data, 13)
        p["interval_min"] = im
        p["hist"] = [(1, r1, p1), (2, r2, p2)]
    return p


def handle_report(p, rssi):
    """Returns the list of new rows (back-filled first, then the live one)."""
    global session, last_seq
    seq = p["seq"]
    if last_seq is not None and seq == last_seq:
        return []
    if last_seq is None or seq < last_seq:      # first packet seen, or board cold-booted
        if last_seq is not None:
            session += 1
            session_seqs.clear()
            log(f"board restarted (seq {last_seq} -> {seq}), new session {session}")
            last_seq = 0   # the new session starts at seq 1: allow back-fill from there
    now = datetime.now()
    rows = []
    for k, hr, hp in reversed(p["hist"]):         # seq-2 first, then seq-1
        s = seq - k
        if s < 1 or hr == HIST_NONE or s in session_seqs:
            continue
        if last_seq is None or s <= last_seq:      # only fill gaps after what we already have
            continue
        t = now - timedelta(minutes=k * (p["interval_min"] or 1))
        rows.append({"time": t.isoformat(timespec="seconds"), "seq": s, "roll": hr / 100,
                     "pitch": hp / 100, "battery": None, "charging": False, "stationary": False,
                     "temp": None, "rssi": None, "backfilled": True, "session": session})
    rows.append({"time": now.isoformat(timespec="seconds"), "seq": seq, "roll": p["roll"],
                 "pitch": p["pitch"], "battery": p["battery"], "charging": p["charging"],
                 "stationary": p["stationary"], "temp": p["temp"], "rssi": rssi,
                 "backfilled": False, "session": session})
    for r in rows:
        session_seqs.add(r["seq"])
    last_seq = seq
    save_rows(rows)
    reports.extend(rows)
    for r in rows:
        tag = "back-filled" if r["backfilled"] else "report"
        log(f"{tag} #{r['seq']}: roll={r['roll']:+.2f} pitch={r['pitch']:+.2f} "
            f"bat={r['battery']}% still={r['stationary']} rssi={r['rssi']}")
    return rows


# ------------------------------------------------------------------ streaming
_n = 0
_t0 = time.monotonic()


def on_notify(_, data: bytearray):
    global _n, _t0, last_notify
    if len(data) < 20:
        return
    last_notify = time.monotonic()
    t_ms, qw, qx, qy, qz, roll, pitch, yaw, bat, flags = struct.unpack("<IhhhhhhhBB", data[:20])
    _n += 1
    if last_notify - _t0 >= 1.0:
        device["hz"] = round(_n / (last_notify - _t0), 1)
        _n, _t0 = 0, last_notify
    device["battery"] = None if bat == 0xFF else bat
    device["charging"] = bool(flags & 1)
    device["last_seen"] = now_iso()
    spawn(broadcast({
        "kind": "att", "t_ms": t_ms,
        "q": [qw / 32767, qx / 32767, qy / 32767, qz / 32767],
        "roll": roll / 100, "pitch": pitch / 100, "yaw": yaw / 100,
        "battery": device["battery"], "charging": device["charging"], "hz": device["hz"],
        "last_seen": device["last_seen"], "flags": flags,
    }))


async def set_mode(mode):
    if device["mode"] != mode:
        device["mode"] = mode
        log(f"mode -> {mode}")
        await broadcast({"kind": "mode", "device": device})


async def connect_stream(dev):
    global ble_client, connecting, last_notify
    try:
        log(f"high-speed mode seen, connecting to {dev.address} ...")
        client = BleakClient(dev, disconnected_callback=lambda c: spawn(on_disconnect()))
        await client.connect(timeout=10)
        await client.start_notify(DATA_UUID, on_notify)
        last_notify = time.monotonic()
        ble_client = client
        log("streaming")
        await set_mode("high")
    except Exception as e:
        log(f"connect failed: {e}")
    finally:
        connecting = False


async def on_disconnect():
    global ble_client
    if ble_client is None:
        return
    ble_client = None
    log("disconnected")
    await set_mode("low")


# ------------------------------------------------------------------ scanning
def on_adv(dev, adv):
    global connecting
    md = adv.manufacturer_data.get(COMPANY_ID)
    if not md:
        return
    p = parse_adv(bytes(md))
    if not p:
        return
    device["last_seen"] = now_iso()
    if p["interval_min"]:
        device["interval_min"] = p["interval_min"]
    if p["type"] == 0:
        device["battery"], device["charging"] = p["battery"], p["charging"]
        rows = handle_report(p, adv.rssi)
        if rows:
            spawn(set_mode("low"))
            spawn(broadcast({"kind": "report", "rows": rows, "stats": stats(), "device": device}))
    elif p["type"] == 1 and ble_client is None and not connecting:
        connecting = True   # set before scheduling: adverts arrive back-to-back
        spawn(connect_stream(dev))


# ------------------------------------------------------------------ web
async def index(_):
    return web.FileResponse(HERE / "index.html", headers={"Cache-Control": "no-store"})


async def ws_handler(request):
    ws = web.WebSocketResponse()
    await ws.prepare(request)
    clients.add(ws)
    await ws.send_str(json.dumps({"kind": "hello", "device": device, "rows": reports[-5000:],
                                  "stats": stats()}))
    async for msg in ws:
        if msg.type == WSMsgType.TEXT:
            try:
                cmd = json.loads(msg.data).get("cmd")
            except Exception:
                continue
            code = COMMANDS.get(cmd)
            if code is not None and ble_client is not None:
                try:
                    await ble_client.write_gatt_char(CMD_UUID, bytes([code]), response=False)
                    log(f"sent {cmd}")
                except Exception as e:
                    log(f"cmd failed: {e}")
    clients.discard(ws)
    return ws


async def main():
    load()
    app = web.Application()
    app.router.add_get("/", index)
    app.router.add_get("/ws", ws_handler)
    runner = web.AppRunner(app)
    await runner.setup()
    await web.TCPSite(runner, "127.0.0.1", PORT).start()
    log(f"UI: http://127.0.0.1:{PORT}  ({len(reports)} rows loaded)")

    scanner = BleakScanner(detection_callback=on_adv)
    await scanner.start()
    log("scanning for IMU-ATT ...")
    try:
        while True:
            await asyncio.sleep(1)
            # watchdog: macOS does not always report a link loss (e.g. board reset)
            if ble_client is not None and time.monotonic() - last_notify > 3:
                log("no data for 3 s, dropping connection")
                c = ble_client
                await on_disconnect()
                try:
                    await c.disconnect()
                except Exception:
                    pass
    finally:
        await scanner.stop()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
