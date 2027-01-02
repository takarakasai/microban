# SPDX-License-Identifier: GPL-3.0-or-later
"""IMU delay measurement on a hanging robot.

Both hip pitch joints swing in phase, so the trunk swings the other way. Above the pendulum
frequency and with little damping, trunk and joint angles are exactly in (or against) phase:
whatever phase is left between the encoder and the IMU, as the control loop reads them in one
tick, is the delay. That is the same quantity as delay_gyro_ticks / delay_quat_ticks in the
simulation, where the joint positions are not delayed.

`run` records, `analyze` fits; `analyze` needs only the recorded arrays.
"""

from __future__ import annotations

import time

import numpy as np

from constants import IMU_MOUNT_QUAT, MOTOR_TO_ID, NEUTRAL_POSE, OVERCURRENT_CUTOFF_A, OVERCURRENT_DEBOUNCE_TICKS
from imu_reader import quat_apply_inverse

# Above the pendulum frequency of the hanging robot (about 2 Hz): near it the phase of the
# trunk also depends on the pendulum, and the swing takes long to die out.
FREQS_HZ = (3.0, 3.5, 4.0, 4.5)
FREE_SWING_HZ = np.arange(0.4, 2.71, 0.1)   # free pendulum swing left over, fitted and removed
HIPS = ("left_hip_pitch", "right_hip_pitch")
DT = 0.02

MIN_TRUNK_RATE = 0.15     # rad/s: below this the trunk does not move enough
MAX_FIT_RESIDUAL = 0.5   # rms of the residual / rms of the fitted sine
MAX_SPREAD_S = 0.020      # between frequencies
MAX_DELAY_S = 0.085       # the walk is fine up to 80 ms in simulation; + measurement error (3 ms)
SEARCH_S = (-0.030, 0.250)   # range of plausible delays


def body_gyro(gyro) -> np.ndarray:
    """Angular velocity from the IMU frame to the trunk frame."""
    w, x, y, z = IMU_MOUNT_QUAT
    return np.asarray(quat_apply_inverse((w, -x, -y, -z), np.asarray(gyro, float)))


def body_pitch(projected_gravity) -> float:
    """Trunk pitch [rad], positive when leaning forward."""
    gx, _, gz = projected_gravity
    return float(np.arctan2(gx, -gz))


def run(controller, amplitude_deg: float = 6.0, seconds: float = 6.0, policy=None,
        clock=time.perf_counter, sleep=time.sleep) -> dict[str, np.ndarray]:
    """Swing the legs at each frequency and record what the control loop reads, tick by tick.

    The robot must already hold NEUTRAL_POSE. `policy(state)` is called every tick and its
    result ignored: it gives the CPU the same load as walking, which can slow the IMU thread.
    """
    from observer import Observer

    observer = Observer(controller)
    observer.observe_current = getattr(controller, "measures_current_for_free", False)
    names = list(NEUTRAL_POSE)
    ids = [MOTOR_TO_ID[n] for n in names]
    status = getattr(controller, "get_imu_status", lambda: {"age_s": 0.0, "error_count": 0})
    rows = []
    errors = over = 0
    settle = 2.0
    for freq in FREQS_HZ:
        t0 = clock()
        end = settle + seconds + 1.0
        while (t := clock() - t0) < end:
            try:
                state = observer.read_state(DT)
            except RuntimeError as err:
                errors += 1
                if errors >= 3:
                    raise
                print(f"  サーボの読み取り失敗（{errors}/3）: {err}")
                continue
            errors = 0
            imu = status()
            t_read = clock() - t0 - t
            if policy is not None:
                policy(state)
            total = sum(abs(c) for c in state.motor_currents.values())
            over = over + 1 if total >= OVERCURRENT_CUTOFF_A else 0
            if over >= OVERCURRENT_DEBOUNCE_TICKS:
                raise RuntimeError(f"過電流（合計 {total:.1f} A）のため中止しました")
            fade = min(1.0, t / 1.0, max(0.0, (end - t) / 1.0))
            target = dict(NEUTRAL_POSE)
            for hip in HIPS:
                target[hip] += np.radians(amplitude_deg) * fade * np.sin(2 * np.pi * freq * t)
            controller.sync_write_goal_position(ids, [target[n] for n in names])
            if settle <= t < settle + seconds:
                rows.append([
                    freq, t,
                    np.mean([state.motor_positions[h] for h in HIPS]),
                    np.mean([state.motor_velocities[h] for h in HIPS]),
                    *body_gyro(state.gyro),
                    body_pitch(state.projected_gravity),
                    np.mean([target[h] for h in HIPS]),
                    total, imu["age_s"], imu["error_count"], t_read, clock() - t0 - t,
                ])
            sleep(max(0.0, DT - (clock() - t0 - t)))
    cols = ("freq", "t", "hip", "hip_vel", "gyro_x", "gyro_y", "gyro_z", "pitch", "target",
            "current", "imu_age", "imu_errors", "read_time", "busy_time")
    return dict(zip(cols, np.array(rows, float).T))


def _sine(t: np.ndarray, y: np.ndarray, freq: float) -> tuple[complex, float]:
    """Least-squares phasor of y at freq and relative residual. Slow drift and up to two free
    pendulum swings (the trunk about the string, the string about its anchor) are fitted too."""
    def columns(f):
        return [np.cos(2 * np.pi * f * t), np.sin(2 * np.pi * f * t)]

    def fit(basis):
        coef, *_ = np.linalg.lstsq(basis, y, rcond=None)
        return coef, float(np.sqrt(np.mean((y - basis @ coef) ** 2)))

    u = (t - t.mean()) / np.ptp(t)
    basis = np.column_stack(columns(freq) + [u**k for k in range(4)])
    for _ in range(2):
        basis = min((np.column_stack([basis, *columns(f)]) for f in FREE_SWING_HZ), key=lambda b: fit(b)[1])
    coef, rms = fit(basis)
    return complex(coef[0], -coef[1]), rms / max(float(np.hypot(*coef[:2])) / np.sqrt(2), 1e-12)


def _delays(log, signal: str, order: int, half_turn: bool) -> dict:
    """Delay of `signal` against the measured hip angle, per frequency.

    order: 0 if the signal is an angle, 1 if it is a rate. half_turn: the two may also move
    in opposite directions (trunk against legs), which the phase alone cannot tell from half
    a period of delay. The real delay is the one all frequencies agree on.
    """
    freqs = np.unique(log["freq"])
    phases, amps, resid = [], [], []
    for freq in freqs:
        k = log["freq"] == freq
        ref, r1 = _sine(log["t"][k], log["hip"][k], freq)
        sig, r2 = _sine(log["t"][k], log[signal][k], freq)
        phases.append(np.angle(ref * 1j**order) - np.angle(sig))
        amps.append(abs(sig)); resid.append(max(r1, r2))
    tau = np.array(phases) / (2 * np.pi * freqs)
    step = (0.5 if half_turn else 1.0) / freqs
    guesses = np.arange(SEARCH_S[0], SEARCH_S[1], 0.005)[:, None]
    options = tau + np.round((guesses - tau) / step) * step
    best = min(options, key=np.ptp)
    return {"delay": float(np.median(best)), "per_freq": best.tolist(), "spread": float(np.ptp(best)),
            "amplitude": float(min(amps)), "residual": float(max(resid))}


def analyze(log: dict[str, np.ndarray]) -> dict:
    """Delays in seconds, with `problems` listing why the result should not be trusted."""
    gyro = _delays(log, "gyro_y", 1, half_turn=True)
    quat = _delays(log, "pitch", 0, half_turn=True)
    vel = _delays(log, "hip_vel", 1, half_turn=False)
    problems = []
    if gyro["amplitude"] < MIN_TRUNK_RATE:
        problems.append(f"胴体の揺れが小さすぎます（{gyro['amplitude']:.2f} rad/s）。胴体を固定せず、ひもで吊ってください。")
    for name, r in (("ジャイロ", gyro), ("姿勢", quat)):
        if r["residual"] > MAX_FIT_RESIDUAL:
            problems.append(f"{name}の波形が正弦波から外れています（残差 {r['residual']:.0%}）。ぶつかりや、ひものたるみを確認してください。")
        if r["spread"] > MAX_SPREAD_S:
            problems.append(f"{name}の遅れが周波数ごとに {r['spread'] * 1e3:.0f} ms ばらついています。")
    if log["imu_errors"][-1] > log["imu_errors"][0]:
        problems.append(f"測定中にIMUの読み取りエラーが {log['imu_errors'][-1] - log['imu_errors'][0]:.0f} 回ありました。")
    return {
        "gyro": gyro, "quat": quat, "velocity": vel, "problems": problems,
        "freqs": [float(f) for f in np.unique(log["freq"])],
        "imu_age_mean": float(log["imu_age"].mean()), "imu_age_max": float(log["imu_age"].max()),
        "read_time_mean": float(log["read_time"].mean()),
        "busy_time_p99": float(np.percentile(log["busy_time"], 99)),
        "overruns": int((log["busy_time"] > DT * 1.02).sum()), "ticks": len(log["t"]),
        "current_max": float(log["current"].max()),
    }


def report(r: dict) -> str:
    ms = lambda s: f"{s * 1e3:5.0f} ms"
    lines = ["", "関節エンコーダーを基準にした遅れ（制御ループから見た値）", "            中央値   周波数ごと " +
             " / ".join(f"{f:g} Hz" for f in r["freqs"])]
    for label, key in (("ジャイロ  ", "gyro"), ("姿勢      ", "quat"), ("関節の速度", "velocity")):
        lines.append(f"  {label} {ms(r[key]['delay'])}   " + " / ".join(f"{d * 1e3:.0f}" for d in r[key]["per_freq"]))
    lines += [
        f"内訳の目安: IMUデータの古さ 平均 {r['imu_age_mean'] * 1e3:.1f} ms・最大 {r['imu_age_max'] * 1e3:.1f} ms、"
        f"バスの読み取り {r['read_time_mean'] * 1e3:.1f} ms",
        f"制御周期: 処理時間の99 % が {r['busy_time_p99'] * 1e3:.1f} ms 以内、20 ms 超過 {r['overruns']}/{r['ticks']} 回",
        f"電流の合計の最大: {r['current_max']:.1f} A",
        f"シミュレーションの設定に直すと: --delay-gyro {max(0, round(r['gyro']['delay'] / DT))} "
        f"--delay-quat {max(0, round(r['quat']['delay'] / DT))}（既定は 3 と 4）",
    ]
    worst = max(r["gyro"]["delay"], r["quat"]["delay"])
    if r["problems"]:
        lines += ["判定: 測り直してください。"] + [f"  - {p}" for p in r["problems"]]
    elif worst <= MAX_DELAY_S:
        lines.append("判定: 80 ms 以内（測定誤差込み）です。歩行の試行に進めます。足は床に着けてください。")
    elif worst <= 0.100:
        lines.append("判定: 80 ms を超えています（シミュレーションで確認した範囲の外）。--gyro-odr 1000 で測り直してください。")
    else:
        lines.append("判定: 100 ms を超えています。歩行は試さず、先に遅れを減らしてください。")
    return "\n".join(lines)
