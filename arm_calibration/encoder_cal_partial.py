"""Commutation calibration for a moteus motor that can only turn part way.

`moteus_tool --calibrate` needs a full turn of the rotor.  After the encoder
magnet is remounted, only the commutation table (motor.offset.0..63) is
stale: poles, resistance, inductance and Kv belong to the motor and are kept.
This rebuilds the table from a sweep over the range the joint can reach.

    python encoder_cal_partial.py --target 2                  sweep 120 deg centred on the start pose
    python encoder_cal_partial.py --target 2 --range-deg 250
    python encoder_cal_partial.py --target 2 --dry-run        measure and fit, leave the controller alone

Put the joint in the middle of its travel first.  Other controllers on the
bus stay stopped, so their joints are free to be dragged along.

How it works.  The firmware commutates with

    electrical_theta = poles/2 * 2pi * r + lerp(motor.offset, r),   r = encoder / cpr

`d pwm theta V` (the voltage-FOC mode the stock calibration also uses) pulls
the rotor to electrical angle theta, so each held step gives one sample

    offset(r) = theta - poles/2 * 2pi * r.

The voltage is trimmed until the measured current reaches --current; at
under a volt, PWM dead time eats a large part of V = I R.  The rotor is
walked +range/2, then -range, then back to the start.  The up and down
sweeps are averaged (cancels friction), smoothed over half an electrical
cycle (cancels cogging) and sampled at the 64 table bins.  Bins outside the
swept range are filled in a straight line across the gap; the joint never
gets there.  Still holding the arm, a faster second sweep over the same range
checks the table against fresh data.  Then the motor is released, the table
goes into RAM, and the field is turned on once at the angle the firmware now
computes: the rotor should barely move.  You are asked before anything is
saved with `conf write`.

Gravity on the arm is not cancelled by the up/down average: it shifts the
table by about asin(load torque / holding torque).  Support the arm or turn
the device so the links lie level, or raise --current.
"""

import argparse
import asyncio
import json
import math
import sys
import time
from collections import deque

import numpy as np

TABLE_SIZE = 64                   # motor.offset.0..63
MAX_FIT_ERROR = 0.8               # rad electrical; moteus_tool rejects a fit worse than this
MAX_VERIFY_ERROR = 0.3            # rad electrical; cos(0.3) = 96% of full torque
MAX_JUMP = 0.5                    # rad electrical the rotor may move when the field comes on at the firmware's angle
MAX_POLE_PAIR_ERROR = 0.05        # measured vs configured pole pairs, fraction
MAX_LAG = 1.5                     # rad electrical the rotor may fall behind within one electrical cycle
REVERSAL_SKIP = math.radians(80)  # electrical angle dropped after each reversal while friction changes sides

# The field moves in small steps with no pauses, so the rotor glides instead of
# being kicked into ringing on the magnetic spring; the encoder is read on the
# fly.  At ~1.6 ms per command this is about 1 electrical rev/s while measuring,
# like the stock calibration, and about 3 rev/s for the check.
STEP, SAMPLE_EVERY = math.radians(1), 5           # 5 deg electrical between samples
VERIFY_STEP, VERIFY_SAMPLE_EVERY = math.radians(2), 15


def wrap_pi(x):
    return (np.asarray(x) + math.pi) % (2 * math.pi) - math.pi


def wrap_half(x):
    return (np.asarray(x) + 0.5) % 1.0 - 0.5


def ask(prompt):
    """input(), after throwing away keys pressed while the motor was moving."""
    try:
        import termios
        termios.tcflush(sys.stdin, termios.TCIFLUSH)
    except Exception:
        pass  # not a terminal, or not POSIX
    return input(prompt).strip().lower()


def table_lerp(table, r):
    """The firmware's lerp(motor.offset, r): linear between bins, the last bin wraps to the first."""
    table = np.asarray(table)
    n = len(table)
    x = (np.asarray(r) % 1.0) * n
    i = np.minimum(n - 1, x.astype(int))
    j = (i + 1) % n
    return table[i] + (table[j] - table[i]) * (x - i)


def updown_average(direction, u, value):
    """Mean and half-difference of the up and down sweeps of value(u), where both exist.

    Friction makes the rotor trail the field by the same amount each way, so the
    mean cancels it and the half-difference measures it."""
    up, down = direction > 0, direction < 0
    lo = max(u[up].min(), u[down].min())
    hi = min(u[up].max(), u[down].max())
    if hi <= lo:
        raise RuntimeError("the up and down sweeps don't overlap")
    grid = np.linspace(lo, hi, max(2, int((hi - lo) * 4096)))

    def curve(mask):
        order = np.argsort(u[mask])
        return np.interp(grid, u[mask][order], value[mask][order])

    up_curve, down_curve = curve(up), curve(down)
    return grid, 0.5 * (up_curve + down_curve), 0.5 * (up_curve - down_curve)


def fit_offset_table(direction, theta, u, poles):
    """Build motor.offset from held samples.

    direction: +1 / -1, the way theta was stepping.  theta: commanded electrical
    angle, rad, unwrapped.  u: encoder position, rev, unwrapped on the absolute
    scale (u mod 1 = encoder / cpr)."""
    direction, theta, u = (np.asarray(a, dtype=float) for a in (direction, theta, u))
    offset = theta - poles / 2 * 2 * math.pi * u
    grid, avg, hysteresis = updown_average(direction, u, offset)
    lo, hi = grid[0], grid[-1]

    # Smooth over half an electrical cycle, as moteus_tool does, so cogging stays
    # out of the table.  Dividing by the smoothed ones keeps the ends unbiased.
    window = max(1, round(len(grid) / (hi - lo) / poles))
    kernel = np.ones(window)
    smooth = np.convolve(avg, kernel, "same") / np.convolve(np.ones_like(avg), kernel, "same")

    table = np.empty(TABLE_SIZE)
    for b in range(TABLE_SIZE):
        ub = b / TABLE_SIZE + math.ceil(lo - b / TABLE_SIZE)  # this bin's copy in [lo, lo + 1)
        if ub <= hi:
            table[b] = np.interp(ub, grid, smooth)
        else:
            # Never visited: straight line from the value at hi to the value at lo + 1, which is lo's.
            table[b] = smooth[-1] + (smooth[0] - smooth[-1]) * (ub - hi) / (lo + 1 - hi)
    table -= 2 * math.pi * round(table.mean() / (2 * math.pi))

    return {
        "table": table.tolist(),
        "pole_pairs_measured": float(np.polyfit(u, theta, 1)[0] / (2 * math.pi)),
        "swept_rev": float(hi - lo),
        "max_fit_error": float(np.abs(wrap_pi(avg - table_lerp(table, grid))).max()),
        "max_hysteresis": float(np.abs(hysteresis).max()),
        "offset_spread": float(np.ptp(smooth)),
    }


class Rotor:
    """Holds the rotor with a voltage vector (`d pwm`) and walks it, logging where it settles."""

    def __init__(self, s, cpr, poles, current, resistance, max_voltage, max_travel, voltage=None):
        self.s, self.cpr, self.max_travel = s, cpr, max_travel
        self.pole_pairs = poles / 2
        self.current, self.resistance, self.max_voltage = current, resistance, max_voltage
        self.voltage = min(max_voltage, voltage or current * resistance)
        self.theta = 0.0   # commanded electrical angle, rad, unwrapped
        self.u = 0.0       # encoder position, rev, unwrapped
        self.samples = []  # (direction, kept, theta, u, firmware electrical_theta)

    async def read(self):
        """Encoder position in rev [0, 1) and the firmware's electrical angle."""
        mp = await self.s.read_data("motor_position")
        if mp.error != 0:
            raise RuntimeError(f"motor_position reports error {mp.error}")
        return mp.sources[0].compensated_value / self.cpr, mp.electrical_theta

    async def read_current(self):
        stats = [await self.s.read_servo_stats() for _ in range(10)]
        return float(np.mean([math.hypot(x.d_A, x.q_A) for x in stats]))

    async def field(self, theta, voltage):
        await self.s.command(f"d pwm {theta % (2 * math.pi):.5f} {voltage:.4f}")

    async def engage(self, theta):
        """Fade the field in at theta so the rotor eases into place instead of snapping,
        then trim the voltage until the current is on target."""
        for k in range(1, 21):
            await self.field(theta, self.voltage * k / 20)
            await asyncio.sleep(0.05)
        for _ in range(4):
            await asyncio.sleep(0.2)
            measured = await self.read_current()
            if abs(measured - self.current) < 0.05 * self.current:
                break
            self.voltage = min(self.max_voltage,
                               max(0.0, self.voltage + (self.current - measured) * self.resistance))
            await self.field(theta, self.voltage)
        await asyncio.sleep(0.3)
        self.measured_current = await self.read_current()
        self.theta = theta
        self.u, _ = await self.read()
        self.u_start = self.u
        self.travelled = 0.0  # total field motion, rad electrical
        self.recent = deque([(0.0, self.lag(), self.u, self.theta)])

    def lag(self):
        return self.theta - self.pole_pairs * 2 * math.pi * self.u

    def check_following(self):
        """Stop if the rotor fell behind the field.  Only the last electrical cycle
        counts, so the table's own slow change along the sweep isn't taken for a stall."""
        self.recent.append((self.travelled, self.lag(), self.u, self.theta))
        while self.travelled - self.recent[0][0] > 2 * math.pi:
            self.recent.popleft()
        _, lag, u, theta = max(self.recent, key=lambda x: abs(self.lag() - x[1]))
        if abs(self.lag() - lag) > MAX_LAG:
            if (self.u - u) * (self.theta - theta) < 0 and abs(self.u - u) * self.pole_pairs > 0.05:
                raise RuntimeError(
                    "the rotor turns the wrong way for the field: the phase direction no longer "
                    "matches motor.phase_invert.  This needs the full moteus_tool --calibrate.")
            raise RuntimeError(
                f"the rotor stopped following the field {(self.u - self.u_start) * 360:+.1f} deg from the start "
                "(hit a stop, too much load, or motor.poles is wrong)")
        if abs(self.u - self.u_start) > self.max_travel:
            raise RuntimeError(f"the rotor went past {self.max_travel * 360:.1f} deg from the start")

    async def walk(self, target, step, sample_every, skip=0.0):
        """Move the field to target in steps of `step`, reading the rotor every
        `sample_every` steps.  Samples in the first `skip` rad are logged but not
        kept for fitting."""
        direction = 1 if target > self.theta else -1
        start = self.theta
        n = max(1, math.ceil(abs(target - start) / step))
        for k, theta in enumerate(np.linspace(start, target, n + 1)[1:], 1):
            await self.field(theta, self.voltage)
            self.travelled += abs(theta - self.theta)
            self.theta = float(theta)
            if k % sample_every and k != n:
                continue
            r, electrical_theta = await self.read()
            self.u += float(wrap_half(r - self.u % 1.0))
            self.samples.append((direction, bool(abs(theta - start) > skip), self.theta, self.u, electrical_theta))
            self.check_following()
            if k % (20 * sample_every) == 0:
                await self.s.read_servo_stats()  # raises if the controller faulted

    async def sweep(self, half, step, sample_every):
        """Out to +half, back to -half, and home: every point is passed going up and going down."""
        home = self.theta
        await self.walk(home + half, step, sample_every)
        await self.walk(home - half, step, sample_every, skip=REVERSAL_SKIP)
        await self.walk(home, step, sample_every, skip=REVERSAL_SKIP)

    def kept(self, start=0):
        rows = [row for row in self.samples[start:] if row[1]]
        return tuple(np.array(column) for column in zip(*rows))


async def settle(s, cpr, window=0.5, still=0.001, timeout=10.0):
    """Wait until the released rotor has moved less than `still` rev over `window` s.

    After a sweep the free joints are left wherever the linkage dragged them, and
    can take a few seconds to swing back to rest, dragging this rotor along."""
    start = time.time()
    recent = deque()
    while time.time() - start < timeout:
        mp = await s.read_data("motor_position")
        now = time.time()
        recent.append((now, mp.sources[0].compensated_value / cpr))
        while now - recent[0][0] > window:
            recent.popleft()
        moved = wrap_half(np.array([u for _, u in recent]) - recent[0][1])
        if now - start >= window and np.ptp(moved) < still:
            return
        await asyncio.sleep(0.05)
    print(f"  (still moving {timeout:.0f} s after release)")


async def stop(s, target):
    try:
        await asyncio.wait_for(s.command("d stop"), 1.0)
    except BaseException:
        print(f"\nCOULD NOT STOP THE MOTOR.  Run:  python -m moteus.moteus_tool --target {target} --stop")
        raise


async def set_table(s, table):
    # Zero first, as moteus_tool does: the firmware faults if neighbouring
    # entries ever differ by more than 3.5 rad, even half way through an update.
    for i in range(TABLE_SIZE):
        await s.command(f"conf set motor.offset.{i} 0")
    for i, value in enumerate(table):
        await s.command(f"conf set motor.offset.{i} {value:.6f}")
    mp = await s.read_data("motor_position")
    if mp.error != 0:
        raise RuntimeError(f"controller rejected the table: motor_position error {mp.error}")


async def run(args, s=None):
    if s is None:
        import moteus
        from moteus import moteus_tool
        args.can_prefix, args.verbose, args.diagnostic_channel = 0, False, 1
        s = moteus_tool.Stream(args, args.target, moteus.get_singleton_transport(args))
    await s.write_message("tel stop")
    await s.flush_read()

    if await s.read_config_int("motor_position.commutation_source") != 0:
        raise SystemExit("Only commutation source 0 is supported, as with moteus_tool.")
    if await s.read_config_int("motor_position.sources.0.reference") != 0:
        raise SystemExit("The commutation encoder must be on the rotor.")
    poles = await s.read_config_int("motor.poles")
    cpr = await s.read_config_int("motor_position.sources.0.cpr")
    resistance = await s.read_config_double("motor.resistance_ohm")
    rotor_rev = args.range_deg / 360 / await s.read_config_double("motor_position.rotor_to_output_ratio")
    old_table = [await s.read_config_double(f"motor.offset.{i}") for i in range(TABLE_SIZE)]
    stats = await s.read_servo_stats()
    if stats.mode != 0:
        raise SystemExit(f"Controller {args.target} is not stopped (mode {stats.mode}).")

    max_voltage = min(0.4 * stats.filt_bus_V, 3 * args.current * resistance)
    half = rotor_rev / 2 * poles / 2 * 2 * math.pi
    max_travel = rotor_rev / 2 + 1 / poles

    print(f"Controller {args.target}: {poles} poles, {resistance:.3f} ohm, bus {stats.filt_bus_V:.1f} V")
    print(f"Holding at {args.current:.1f} A, sweeping +-{args.range_deg / 2:.0f} deg around the current pose.")
    ask(f"The joint must be free to move {args.range_deg / 2:.0f} deg each way.  "
        "Enter to start, Ctrl-C to abort: ")

    log = {"target": args.target, "time": time.strftime("%Y-%m-%d %H:%M:%S"), "range_deg": args.range_deg,
           "poles": poles, "cpr": cpr, "current_target": args.current, "old_table": old_table, "written": False}
    log_path = f"encoder_cal_id{args.target}_{time.strftime('%Y%m%d-%H%M%S')}.json"
    try:
        rotor = Rotor(s, cpr, poles, args.current, resistance, max_voltage, max_travel)
        log["samples"] = rotor.samples
        # The field holds the arm from here until it is back home after the check
        # sweep: the table can only be loaded with the motor stopped, and an arm
        # released mid-run can fall far enough that a second sweep hits a stop.
        try:
            await rotor.engage(0.0)
            log["voltage"], log["current"] = rotor.voltage, rotor.measured_current
            print(f"Field {rotor.voltage:.2f} V gives {rotor.measured_current:.1f} A.  Sweeping...")
            if rotor.measured_current < 0.8 * args.current:
                print(f"  (short of {args.current:.1f} A: the voltage is capped at {max_voltage:.2f} V)")
            await rotor.sweep(half, STEP, SAMPLE_EVERY)

            direction, _, theta, u, _ = rotor.kept()
            fit = fit_offset_table(direction, theta, u, poles)
            log["fit"] = fit
            print(f"Swept {fit['swept_rev'] * 360:.1f} deg of rotor.  "
                  f"Pole pairs measured {fit['pole_pairs_measured']:.2f} (configured {poles / 2:g}).")
            print(f"Friction hysteresis {fit['max_hysteresis']:.3f} rad, fit error {fit['max_fit_error']:.3f} rad, "
                  f"table spread {fit['offset_spread']:.3f} rad electrical.")
            if abs(fit["pole_pairs_measured"] / (poles / 2) - 1) > MAX_POLE_PAIR_ERROR:
                raise RuntimeError("measured pole pairs don't match motor.poles; the rotor didn't follow the field")
            if fit["max_fit_error"] > MAX_FIT_ERROR:
                raise RuntimeError(f"fit error over {MAX_FIT_ERROR} rad; try a higher --current or support the arm")

            # A second, faster sweep over the same range checks the table against
            # fresh data, using the firmware's own formula for the angle.
            print("Checking...")
            log["check_start"] = len(rotor.samples)
            await rotor.sweep(half, VERIFY_STEP, VERIFY_SAMPLE_EVERY)
        finally:
            await stop(s, args.target)

        direction, _, theta, u, _ = rotor.kept(log["check_start"])
        predicted = poles / 2 * 2 * math.pi * u + table_lerp(fit["table"], u)
        _, error, _ = updown_average(direction, u, wrap_pi(theta - predicted))
        log["check_error"] = float(np.abs(error).max())
        print(f"Check sweep: field vs the new table's angle within {log['check_error']:.3f} rad electrical.")
        if log["check_error"] > MAX_VERIFY_ERROR:
            raise RuntimeError(f"the new table is off by more than {MAX_VERIFY_ERROR} rad on the check sweep")
        if args.dry_run:
            print("Dry run: controller left unchanged.")
            return

        await set_table(s, fit["table"])
        await settle(s, cpr)  # let the released arm come to rest
        try:
            # End to end, without a sweep: turn the field on wherever the arm now
            # rests, at the angle the firmware computes from the new table.  A good
            # table barely moves the rotor; a bad one snaps it by up to pi.
            probe = Rotor(s, cpr, poles, args.current, resistance, max_voltage, max_travel, rotor.voltage)
            before, electrical_theta = await probe.read()
            try:
                await probe.engage(electrical_theta)
            finally:
                await stop(s, args.target)
            log["jump"] = float(wrap_half(probe.u - before) * poles / 2 * 2 * math.pi)
            print(f"Field on at the firmware's angle: rotor moved {log['jump']:+.3f} rad electrical.")
            if abs(log["jump"]) > MAX_JUMP:
                raise RuntimeError(f"the rotor moved more than {MAX_JUMP} rad: the firmware disagrees with the table")

            answer = ask("Save to the controller's flash (conf write)? [y/N] ")
            while answer not in ("y", "yes", "n", "no", ""):
                answer = ask("Please type y or n: ")
            if answer in ("y", "yes"):
                await s.conf_write()
                log["written"] = True
                print("Saved.  Re-run  python haptic_demo.py --calibrate  before using the device.")
                return
        except BaseException:
            print("Putting the old table back.")
            await set_table(s, old_table)
            raise
        await set_table(s, old_table)
        print("Not saved; the old table is back in place.")
    finally:
        with open(log_path, "w") as f:
            json.dump(log, f)
        print(f"Log: {log_path}")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--target", type=int, required=True, help="CAN ID of the controller to calibrate")
    parser.add_argument("--range-deg", type=float, default=120.0,
                        help="total joint travel to sweep, centred on where it is now (default 120)")
    parser.add_argument("--current", type=float, default=7.5,
                        help="holding current in A; moteus_tool aims for about the same (default 7.5)")
    parser.add_argument("--dry-run", action="store_true", help="measure and fit, but don't change the controller")
    import moteus
    moteus.make_transport_args(parser)
    asyncio.run(run(parser.parse_args()))


if __name__ == "__main__":
    main()
