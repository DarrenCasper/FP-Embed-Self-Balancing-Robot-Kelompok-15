#!/usr/bin/env python3
"""Talk to the robot over Bluetooth LE (Nordic UART service, name "balancebot"). Needs: pip install bleak

  python3 tools/ble.py scan                      # find the robot
  python3 tools/ble.py cmd p30 d0.5 '?'          # send commands, print what the robot answers
  python3 tools/ble.py trial 15 p30 d0.5         # set values, log 15 s while it balances, print a score

The computer stays on its normal WiFi / internet: Bluetooth is a separate radio.
A trial always ends by sending 'x' (motors off), also on Ctrl+C or an error.
"""
import asyncio, math, sys, time
from bleak import BleakClient, BleakScanner

NAME = "balancebot"
RX = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"  # computer -> robot
TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"  # robot -> computer (notifications)


class Robot:
    def __init__(self):
        self.client, self.buf, self.lines = None, "", []
        self.dropped = False

    def _on_data(self, _, data):
        self.buf += data.decode(errors="replace")
        while "\n" in self.buf:
            line, self.buf = self.buf.split("\n", 1)
            self.lines.append((time.time(), line.strip()))

    def _on_disc(self, _):
        self.dropped = True

    async def connect(self, timeout=15):
        dev = await BleakScanner.find_device_by_name(NAME, timeout=timeout)
        if dev is None:
            raise SystemExit(f"'{NAME}' not found. Is the robot powered, running the Bluetooth firmware, "
                             "and not connected to a phone app?")
        for attempt in range(4):  # service discovery sometimes needs a second try
            self.client = BleakClient(dev, disconnected_callback=self._on_disc)
            try:
                await self.client.connect()
                await asyncio.sleep(1.0)
                await self.client.start_notify(TX, self._on_data)
                return self
            except Exception as e:  # noqa: BLE001
                print(f"connect attempt {attempt + 1} failed: {e}", file=sys.stderr)
                try:
                    await self.client.disconnect()
                except Exception:  # noqa: BLE001
                    pass
                await asyncio.sleep(2.0)
        raise SystemExit("Could not connect over Bluetooth after 4 tries.")

    async def send(self, cmd, gap=0.12):
        data = (cmd + "\n").encode()
        for i in range(0, len(data), 18):  # small chunks work with any MTU
            await self.client.write_gatt_char(RX, data[i:i + 18], response=False)
        await asyncio.sleep(gap)

    async def close(self):
        # Motors off first. If the link dropped, reconnect just to send the stop.
        if self.dropped or not (self.client and self.client.is_connected):
            print("link dropped: reconnecting to stop the motors", file=sys.stderr)
            try:
                self.dropped = False
                await self.connect()
            except SystemExit:
                print("COULD NOT REACH THE ROBOT TO STOP IT: catch it or switch it off", file=sys.stderr)
                return
        try:
            await self.send("x")
            await self.send("P0")
        finally:
            try:
                await self.client.disconnect()
            except Exception:  # noqa: BLE001
                pass


def score(rows):
    """rows: (t_s, angle, setpoint, rate, motor, armed). Returns a dict describing how well it balanced."""
    if len(rows) < 10:
        return None
    best = cur = 0.0
    falls = 0
    prev_armed = rows[0][5]
    start = rows[0][0]
    for t, a, s, r, m, armed in rows:
        if armed:
            if not prev_armed:
                start = t
            cur = t - start
            best = max(best, cur)
        elif prev_armed:
            falls += 1
        prev_armed = armed
    act = [r for r in rows if r[5]]
    if len(act) < 10:
        return {"armed_s": 0.0, "longest_s": 0.0, "falls": falls}
    err = [r[1] - r[2] for r in act]
    mean = sum(err) / len(err)
    std = math.sqrt(sum((e - mean) ** 2 for e in err) / len(err))
    cross = [i for i in range(1, len(err)) if (err[i - 1] - mean) * (err[i] - mean) < 0]
    span = act[-1][0] - act[0][0]
    period = 2 * (act[cross[-1]][0] - act[cross[0]][0]) / (len(cross) - 1) if len(cross) > 2 else float("nan")
    mot = [r[4] for r in act]
    flips = sum(1 for i in range(1, len(mot)) if mot[i] * mot[i - 1] < 0) / max(span, 0.1)
    return {"armed_s": round(span, 1), "longest_s": round(best, 1), "falls": falls,
            "err_mean": round(mean, 2), "err_std": round(std, 2), "peak": round(max(abs(e) for e in err), 1),
            "period_s": round(period, 2) if period == period else None, "motor_flips_per_s": round(flips, 1),
            "avg_abs_motor": round(sum(abs(m) for m in mot) / len(mot)), "samples": len(act)}


async def trial(robot, seconds, settings):
    for c in settings:
        if robot.dropped:
            break
        await robot.send(c)
    robot.lines.clear()
    await robot.send("P4")
    t_end = time.time() + seconds
    while time.time() < t_end and not robot.dropped:
        await asyncio.sleep(0.2)
    if robot.dropped:
        print("WARNING: Bluetooth link dropped during the trial", file=sys.stderr)
    else:
        await robot.send("x")
        await robot.send("P0")
    rows = []
    for _, l in robot.lines:
        if l.startswith("T,"):
            try:
                f = l.split(",")
                rows.append((float(f[1]) / 1000.0, float(f[2]), float(f[3]), float(f[4]), float(f[5]), int(f[6])))
            except (ValueError, IndexError):
                pass
    return score(rows), rows


async def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return
    if sys.argv[1] == "scan":
        for d in await BleakScanner.discover(timeout=8):
            print(d.address, d.name)
        return
    robot = await Robot().connect()
    try:
        if sys.argv[1] == "cmd":
            robot.lines.clear()
            for c in sys.argv[2:]:
                await robot.send(c, gap=0.5)
            await asyncio.sleep(1.0)
            for _, l in robot.lines:
                print(l)
        elif sys.argv[1] == "trial":
            res, rows = await trial(robot, float(sys.argv[2]), sys.argv[3:])
            print(res)
    finally:
        await robot.close()


if __name__ == "__main__":
    asyncio.run(main())
