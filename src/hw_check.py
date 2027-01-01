# SPDX-License-Identifier: GPL-3.0-or-later
"""Hardware checks before the first walk. See docs/hd1910_first_walk.md.

    python src/hw_check.py joints      # torque off: turn each joint by hand, checks ID and direction
    python src/hw_check.py zero        # torque on:  all joints at 0, correct the zero offsets by eye
    python src/hw_check.py imu         # torque off: tilt the trunk by hand, checks the IMU axes
    python src/hw_check.py imu-delay   # torque on, robot HANGING: measures the IMU delay

On the computer: make check-joints / check-zero / check-imu / imu-delay. Torque is switched
off when a check ends, whatever the reason (Ctrl-C, `make stop`, lost SSH connection).
"""

from __future__ import annotations

import argparse
import math
import os
import select
import signal
import sys
import time
from contextlib import contextmanager
from pathlib import Path

import numpy as np

from constants import (
    HD1910_DIRECTION,
    HD1910_ZERO_OFFSET,
    IMU_GYRO_ODR_HZ,
    KP_DEFAULT,
    MOTOR_TO_ID,
    NEUTRAL_POSE,
    OVERCURRENT_CUTOFF_A,
    SERVO_MODEL,
)

PID_FILE = Path("/tmp/microban_scheduler.pid")   # shared with main.py, so `make stop` works here too
NAMES = list(MOTOR_TO_ID)
IDS = list(MOTOR_TO_ID.values())

# What a positive rotation looks like (x forward, y left, z up; checked against the MJCF model
# by tests/test_hw_check.py). Left and right joints turn about the same axes.
POSITIVE_MOTION = {
    "hip_yaw": "つま先を左へ向ける（上から見て反時計回り）",
    "hip_roll": "脚全体を左へ振る",
    "hip_pitch": "脚全体を後ろへ振る",
    "knee": "膝を曲げる（かかとを後ろへ）",
    "ankle_pitch": "つま先を下げる",
    "ankle_roll": "足裏の左側を持ち上げる",
    "shoulder_pitch": "腕全体を後ろへ振る",
    "shoulder_roll": "腕全体を左へ振る",
    "elbow": "前腕を後ろへ振る",
    "head": "頭を左へ向ける（上から見て反時計回り）",
}

MOVED_DEG = 12.0
MAX_ZERO_STEP_DEG = 15.0


def motion_of(name: str) -> str:
    return POSITIVE_MOTION[name.removeprefix("left_").removeprefix("right_")]


def _other_session_running() -> bool:
    try:
        os.kill(int(PID_FILE.read_text(encoding="ascii").strip()), 0)
    except (ValueError, OSError):
        return False
    return True


@contextmanager
def robot(gyro_odr_hz: int = IMU_GYRO_ODR_HZ):
    """Robot with the torque off; off again on the way out, including on SIGTERM and SIGHUP."""
    if _other_session_running():
        raise SystemExit("制御ループがすでに動いています。先に make stop を実行してください。")
    from robot_controller import RobotController

    def interrupt(*_):
        raise KeyboardInterrupt

    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, interrupt)
    PID_FILE.write_text(f"{os.getpid()}\n", encoding="ascii")
    controller = None
    try:
        controller = RobotController(gyro_odr_hz=gyro_odr_hz)
        controller.sync_write_torque_enable(IDS, [False] * len(IDS))
        controller.sync_write_status_return_level(IDS, [1] * len(IDS))
        yield controller
    finally:
        # A second signal (make stop, then the SSH connection closing) must not skip this
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, signal.SIG_IGN)
        if controller is not None:
            for _ in range(3):   # no reply to a broadcast write: repeat in case one is lost
                controller.sync_write_torque_enable(IDS, [False] * len(IDS))
                time.sleep(0.01)
            controller.shutdown()
        PID_FILE.unlink(missing_ok=True)


def read_angles(controller, tries: int = 3) -> np.ndarray:
    for attempt in range(tries):
        try:
            return np.array(controller.sync_read_present_position(IDS))
        except RuntimeError:
            if attempt == tries - 1:
                raise


def move_to(controller, pose: dict[str, float], seconds: float = 3.0, enable: bool = False) -> None:
    """Ramp to the pose from the measured position. enable: switch the torque on first,
    holding the present position so that nothing jumps to an old goal."""
    start = read_angles(controller)
    goal = np.array([pose[n] for n in NAMES])
    if enable:
        controller.sync_write_kp(IDS, [KP_DEFAULT] * len(IDS))
        controller.sync_write_goal_position(IDS, start.tolist())
        controller.sync_write_torque_enable(IDS, [True] * len(IDS))
    over = 0
    t0 = time.perf_counter()
    while True:
        s = min(1.0, (time.perf_counter() - t0) / seconds)
        controller.sync_write_goal_position(IDS, (start + (goal - start) * s).tolist())
        if s >= 1.0:
            return
        read_angles(controller)
        total = sum(abs(c) for c in controller.sync_read_present_current(IDS))
        over = over + 1 if total >= OVERCURRENT_CUTOFF_A else 0
        if over >= 2:
            raise RuntimeError(f"過電流（合計 {total:.1f} A）のため中止しました")
        time.sleep(0.02)


def _typed_line() -> str | None:
    """A line typed since the last call, without waiting."""
    if select.select([sys.stdin], [], [], 0.0)[0]:
        line = sys.stdin.readline()
        if not line:
            raise KeyboardInterrupt
        return line.strip().lower()
    return None


# --- joints ------------------------------------------------------------------------------

def judge_motion(delta_deg: np.ndarray, expected: int) -> tuple[str, int] | None:
    """(ok | reversed | other, joint index) once a joint has clearly moved, else None.
    Neighbouring joints may slip a little while one is turned by hand."""
    moved = int(np.argmax(np.abs(delta_deg)))
    if abs(delta_deg[expected]) >= MOVED_DEG and abs(delta_deg[expected]) >= 0.5 * abs(delta_deg[moved]):
        return ("ok" if delta_deg[expected] > 0 else "reversed"), expected
    if moved != expected and abs(delta_deg[moved]) >= 2 * MOVED_DEG:
        return "other", moved
    return None


def cmd_joints(args) -> None:
    results = {}
    with robot() as controller:
        print("トルクは切れています。案内された向きに、関節を手で15度ほどゆっくり動かしてください。")
        print("s + Enter で飛ばす、q + Enter で終了します。")
        for name in args.names or NAMES:
            i = NAMES.index(name)
            time.sleep(0.5)
            base = read_angles(controller)
            print(f"\n{name}（ID {IDS[i]}）: {motion_of(name)}")
            while True:
                typed = _typed_line()
                if typed == "q":
                    return _joints_summary(results)
                if typed == "s":
                    break
                delta = np.degrees(read_angles(controller) - base)
                print(f"\r  {delta[i]:+6.1f} 度 ", end="", flush=True)
                verdict = judge_motion(delta, i)
                if verdict:
                    results[name] = verdict
                    what = {"ok": "OK", "reversed": "逆向きです",
                            "other": f"動いたのは {NAMES[verdict[1]]} です（IDの取り違え、または別の関節が動いた）"}
                    print(f"\r  {delta[i]:+6.1f} 度  {what[verdict[0]]}")
                    print("  元の位置に戻して、Enter を押してください。", end="", flush=True)
                    if sys.stdin.readline().strip().lower() == "q":
                        return _joints_summary(results)
                    break
                time.sleep(0.03)
    _joints_summary(results)


def _joints_summary(results: dict[str, tuple[str, int]]) -> None:
    bad = [n for n, (v, _) in results.items() if v == "reversed"]
    other = {n: NAMES[j] for n, (v, j) in results.items() if v == "other"}
    print(f"\n確認した関節 {len(results)} / {len(NAMES)}: OK {len(results) - len(bad) - len(other)}、"
          f"逆向き {len(bad)}、別の関節が動いた {len(other)}")
    if other:
        for n, j in other.items():
            print(f"  {n} を動かしたつもりで {j} が動きました。もう一度確認し、同じならIDを付け直してください。")
    if bad and len(bad) == len(results) and len(bad) > 1 and SERVO_MODEL == "hd1910":
        print(f"すべて逆向きです。src/constants.py の HD1910_DIRECTION を {-HD1910_DIRECTION:+.1f} にしてください。")
    elif bad:
        print("src/constants.py の MOTOR_SIGN で、次の関節の符号を反転してください: " + ", ".join(bad))
    if bad or other:
        print("直したら、もう一度この確認をしてください。直すまで次へ進まないでください。")


# --- zero --------------------------------------------------------------------------------

def corrected_offset(old: float, measured: float) -> float:
    """New zero offset [rad] so that the present position, which looks like 0, reads 0."""
    return old - measured


def cmd_zero(args) -> None:
    if SERVO_MODEL != "hd1910":
        raise SystemExit("ゼロ点の補正（HD1910_ZERO_OFFSET）は HD-1910 だけの機能です。")
    offsets = dict(HD1910_ZERO_OFFSET)
    with robot() as controller:
        input("全関節を0度（脚と腕をまっすぐ下ろした姿勢）へゆっくり動かします。\n"
              "ロボットを吊り、手を離してから Enter を押してください。")
        target = {n: 0.0 for n in NAMES}
        move_to(controller, target, seconds=4.0, enable=True)
        print("ずれて見える関節は、まっすぐに見えるまで動かす角度を度で入力します（例: 1.5、-2）。")
        print("まっすぐなら Enter、q で終了します。")
        try:
            for name in args.names or NAMES:
                i = NAMES.index(name)
                print(f"\n{name}（＋は「{motion_of(name)}」）")
                while True:
                    typed = input(f"  目標 {math.degrees(target[name]):+.1f} 度 > ").strip().lower()
                    if typed == "q":
                        raise EOFError
                    if not typed:
                        break
                    try:
                        step = float(typed)
                    except ValueError:
                        print("  数字、Enter、q のどれかを入力してください。")
                        continue
                    if not abs(math.degrees(target[name]) + step) <= MAX_ZERO_STEP_DEG:
                        print(f"  ずれが {MAX_ZERO_STEP_DEG:.0f} 度を超えます。ホーンを付け直してください。")
                        continue
                    target[name] += math.radians(step)
                    move_to(controller, target, seconds=0.5)
                if target[name] != 0.0:
                    time.sleep(0.3)
                    offsets[name] = corrected_offset(offsets.get(name, 0.0), read_angles(controller)[i])
        except EOFError:
            pass
        input("\nトルクを切ります。ロボットを支えて Enter を押してください。")
    if offsets == HD1910_ZERO_OFFSET:
        print("補正は不要です。")
        return
    print("src/constants.py の HD1910_ZERO_OFFSET を次の内容に置き換えて、もう一度確認してください。\n")
    print("HD1910_ZERO_OFFSET: dict[str, float] = {")
    for name, value in offsets.items():
        print(f'    "{name}": {value:+.4f},   # {math.degrees(value):+.1f} deg')
    print("}")


# --- imu ---------------------------------------------------------------------------------

# instruction, axis of the trunk, projected gravity expected to change (index, sign) or None
IMU_MOTIONS = (
    ("胴体を前へ30度ほど傾ける", 1, (0, +1)),
    ("胴体を右へ30度ほど傾ける", 0, (1, -1)),
    ("胴体を左へ30度ほど回す（上から見て反時計回り）", 2, None),
)


def judge_imu(turned: np.ndarray, gravity: np.ndarray, axis: int, expected_gravity) -> list[str]:
    """Problems after one guided motion. turned: gyro integrated in the trunk frame [rad]."""
    problems = []
    if int(np.argmax(np.abs(turned))) != axis:
        problems.append("ジャイロの軸が違います")
    elif turned[axis] < 0:
        problems.append("ジャイロの符号が逆です")
    if expected_gravity is not None:
        index, sign = expected_gravity
        if sign * gravity[index] < 0.25 or abs(gravity[1 - index]) > abs(gravity[index]):
            problems.append("姿勢（重力の向き）が合いません")
    return problems


def cmd_imu(args) -> None:
    from imu_delay import body_gyro
    from imu_reader import imu_quat_to_body, quat_apply_inverse

    failed = False
    # The orientation filter starts from the accelerometer, so the trunk must already be still
    input("トルクを切ります。胴体を手で持って、まっすぐ立てて静止させ、Enter を押してください。")
    with robot() as controller:
        time.sleep(1.0)

        def gravity():
            return np.asarray(quat_apply_inverse(imu_quat_to_body(tuple(controller.read_quat(0.02))), (0.0, 0.0, -1.0)))

        status = controller.get_imu_status()
        if not status["valid"]:
            raise SystemExit("IMUのデータが来ていません。配線とI2Cを確認してください。")
        bias = np.mean([(time.sleep(0.01), body_gyro(controller.read_gyro()))[1] for _ in range(100)], axis=0)
        g = gravity()
        upright = g[2] < -0.97
        failed |= not upright
        print(f"  重力の向き ({g[0]:+.2f}, {g[1]:+.2f}, {g[2]:+.2f})、正しければ (0, 0, -1) 付近: {'OK' if upright else '合いません'}")
        for text, axis, expected in IMU_MOTIONS:
            input(f"\nまっすぐ立てた状態から、{text}。Enter を押してから、3秒以内に動かして止めてください。")
            turned = np.zeros(3)
            last = t0 = time.perf_counter()
            while last - t0 < 3.0:
                time.sleep(0.005)
                now = time.perf_counter()
                turned += (body_gyro(controller.read_gyro()) - bias) * (now - last)
                last = now
            g = gravity()
            deg = np.degrees(turned)
            print(f"  回転 前後 {deg[1]:+.0f} 度、左右 {deg[0]:+.0f} 度、向き {deg[2]:+.0f} 度、"
                  f"重力 ({g[0]:+.2f}, {g[1]:+.2f}, {g[2]:+.2f})")
            if np.abs(deg).max() < 15:
                problems = ["動きが小さすぎて判定できません"]
            else:
                problems = judge_imu(turned, g, axis, expected)
            failed |= bool(problems)
            print("  " + ("、".join(problems) or "OK"))
    print("\n" + ("合わない項目があります。IMU_MOUNT_QUAT と基板の向きを確認してください。" if failed else "IMUの向きは正しいです。"))


# --- imu-delay ---------------------------------------------------------------------------

def walk_load():
    """The walk policy, run on the live state every tick and its output thrown away."""
    from input.input_source import UserInput
    from moves.move import MotorCommand
    from moves.walk import WalkMove
    from observer import Observation

    move = WalkMove()
    return lambda state: move.step(Observation(robot_state=state, user_input=UserInput()), MotorCommand())


def cmd_imu_delay(args) -> None:
    import imu_delay

    if args.analyze:
        with np.load(args.analyze) as data:
            print(imu_delay.report(imu_delay.analyze(dict(data))))
        return
    policy = None if args.no_policy else walk_load()
    with robot(gyro_odr_hz=args.gyro_odr) as controller:
        input("ロボットを長さ15 cm以上のひもで吊り、足が床や周りに当たらないことを確認してください。\n"
              f"両脚を同時に前後 ±{args.amplitude:g} 度、約40秒間振ります。手を離して Enter を押してください。")
        move_to(controller, NEUTRAL_POSE, enable=True)
        time.sleep(1.0)
        print("測定中です（Ctrl-C で中止）...")
        log = imu_delay.run(controller, amplitude_deg=args.amplitude, policy=policy)
        move_to(controller, NEUTRAL_POSE, seconds=1.0)
    Path("logs").mkdir(exist_ok=True)
    path = Path("logs") / f"imu_delay_odr{args.gyro_odr}_{time.strftime('%Y%m%d_%H%M%S')}.npz"
    np.savez_compressed(path, **log)
    print(imu_delay.report(imu_delay.analyze(log)))
    print(f"記録: {path}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="cmd", required=True)
    for cmd in ("joints", "zero"):
        p = sub.add_parser(cmd)
        p.add_argument("names", nargs="*", metavar="joint", help="e.g. left_knee; default: all joints")
    sub.add_parser("imu")
    p = sub.add_parser("imu-delay")
    p.add_argument("--amplitude", type=float, default=6.0, help="hip swing [deg], at most 12")
    p.add_argument("--gyro-odr", type=int, default=IMU_GYRO_ODR_HZ, choices=(100, 200, 400, 1000, 2000),
                   help="BMI088 gyro rate [Hz] for this run (see IMU_GYRO_ODR_HZ in constants.py)")
    p.add_argument("--no-policy", action="store_true", help="do not run the walk policy as CPU load")
    p.add_argument("--analyze", metavar="NPZ", help="print the report of a recording (no robot needed)")
    args = parser.parse_args()
    unknown = set(getattr(args, "names", [])) - set(NAMES)
    if unknown:
        parser.error(f"unknown joint {', '.join(sorted(unknown))}; choose from {', '.join(NAMES)}")
    if args.cmd == "imu-delay" and not 0 < args.amplitude <= 12:
        parser.error("--amplitude must be in (0, 12]")
    try:
        {"joints": cmd_joints, "zero": cmd_zero, "imu": cmd_imu, "imu-delay": cmd_imu_delay}[args.cmd](args)
    except KeyboardInterrupt:
        print("\n中止しました。トルクは切れています。")
    except RuntimeError as err:
        raise SystemExit(f"\n{err}\nトルクは切れています。")


if __name__ == "__main__":
    main()
