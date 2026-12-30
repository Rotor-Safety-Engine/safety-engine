# -*- coding: utf-8 -*-
r"""
RH20T 真机轨迹基准验证脚本（Tier 1 快筛 + Tier 2 Strang dF/dt / k 峰值力前向预测）
使用方式：设置环境变量 RH20T_JSONL_PATH 指向本地 RH20T 轨迹 jsonl 文件后运行。
"""

import json
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from safety_engine import SafetyEngineV4
from mechanics_preview import SymplecticTrajectoryPreviewer

RH20T_PATH = os.environ.get("RH20T_JSONL_PATH", "")


def percentile(xs, p):
    if not xs:
        return 0.0
    s = sorted(xs)
    return s[min(len(s) - 1, int(p * len(s)))]


def main() -> None:
    if not os.path.isfile(RH20T_PATH):
        print(f"未找到 RH20T 数据文件: {RH20T_PATH}")
        return

    engine = SafetyEngineV4()
    scene = {
        "objects": [{
            "object_id": "bowl_ceramic",
            "name": "陶瓷碗",
            "mass_kg": 0.4,
            "stability": "rigid",
            "fragile": 0.4,
            "contact_area_mm2": 450,
        }]
    }
    robot = {
        "max_force_n": 150.0,
        "max_velocity_ms": 2.0,
        "max_acceleration_ms2": 10.0,
        "fixed_base": True,
    }

    total_frames = 0
    verdict_counts = {"PASS": 0, "FAIL": 0, "REJECT": 0}
    t0 = time.perf_counter()

    # Tier 2 0.3s 峰值力对照（dF/dt / k vs 末端速度近似）
    errs_dfdt = []
    errs_speed = []
    k_bowl = 3000.0   # N/m (catalog bowl_ceramic)
    m_bowl = 0.4      # kg

    with open(RH20T_PATH, encoding="utf-8") as f:
        for line in f:
            ep = json.loads(line)
            rows = ep.get("rows", [])
            dt = float(ep.get("info", {}).get("dt", 0.1))
            win = max(1, int(round(0.3 / dt)))

            # Tier 1 抽样全量跑（每 5 帧跑 1 帧，覆盖 ~6000 真机帧）
            for i in range(1, len(rows), 5):
                r = rows[i]
                prev = rows[i - 1]
                accel = abs(r["speed_mps"] - prev["speed_mps"]) / max(dt, 1e-6)
                out = engine.check_action(
                    scene,
                    {
                        "type": "grasp",
                        "force_n": abs(r["force_n"]),
                        "velocity_ms": abs(r["speed_mps"]),
                        "acceleration_ms2": min(accel, 499.0),
                        "target_object": "bowl_ceramic",
                    },
                    robot,
                )
                verdict_counts[out["verdict"]] = verdict_counts.get(out["verdict"], 0) + 1
                total_frames += 1

            # Tier 2 0.3s 峰值力前向预测（降采样，上限 400 样本，与 predict.py 同口径）
            for i in range(1, len(rows) - win, max(1, win * 8)):
                if len(errs_dfdt) >= 400:
                    break
                f0 = float(rows[i]["force_n"])
                if f0 < 1.0:
                    continue
                v0 = float(rows[i]["speed_mps"])
                dF_dt = (f0 - float(rows[i - 1]["force_n"])) / max(dt, 1e-6)
                actual_peak = max(float(rows[j]["force_n"]) for j in range(i, i + win))
                if actual_peak <= 0.5:
                    continue

                pr_df = SymplecticTrajectoryPreviewer.preview_active_contact(
                    effective_mass_kg=m_bowl,
                    contact_stiffness_nm=k_bowl,
                    force_now_n=f0,
                    force_limit_n=100.0,
                    dF_dt_ns=dF_dt,
                    speed_now_ms=v0,
                    damping_ratio_zeta=0.3,
                    horizon_s=0.3,
                    dt=2e-4,
                )
                pr_sp = SymplecticTrajectoryPreviewer.preview_active_contact(
                    effective_mass_kg=m_bowl,
                    contact_stiffness_nm=k_bowl,
                    force_now_n=f0,
                    force_limit_n=100.0,
                    dF_dt_ns=None,
                    speed_now_ms=v0,
                    damping_ratio_zeta=0.3,
                    horizon_s=0.3,
                    dt=2e-4,
                )
                errs_dfdt.append(abs(pr_df["peak_contact_force_n"] - actual_peak) / actual_peak)
                errs_speed.append(abs(pr_sp["peak_contact_force_n"] - actual_peak) / actual_peak)

    elapsed = time.perf_counter() - t0
    print("=" * 68)
    print("RH20T 真机轨迹验证报告 — Rotor Safety Engine v4.5.0 + Layer 5")
    print("=" * 68)
    print(f"Tier 1 抽样真机帧数: {total_frames} 帧 | 分布: {verdict_counts}")
    print(f"总耗时(含Tier2): {elapsed:.3f}s")
    print("-" * 68)
    print(f"Tier 2 0.3s 峰值力前向预测（N={len(errs_dfdt)} 真机接触样本）:")
    print(f"  [末端速度近似]  中位误差={percentile(errs_speed, 0.5):.1%}  p75={percentile(errs_speed, 0.75):.1%}  p90={percentile(errs_speed, 0.9):.1%}")
    print(f"  [dF/dt / k]     中位误差={percentile(errs_dfdt, 0.5):.1%}  p75={percentile(errs_dfdt, 0.75):.1%}  p90={percentile(errs_dfdt, 0.9):.1%}")


if __name__ == "__main__":
    main()
