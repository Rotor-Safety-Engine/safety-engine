# -*- coding: utf-8 -*-
"""
Layer 5 Symplectic Trajectory Preview Bridge (Pro / Optional)
=============================================================
将 PhaseZen 保辛力学引擎（mechanics_engine_v121: 真 RATTLE + energy_guard + auto tol）
作为第二级轨迹预演器接入 Rotor Safety Engine v4.4.0。

架构定位：
  - Tier 1（~17–40 μs）：safety_engine.SafetyEngineV4 快筛（语义/能力/规则/加速度/冲量/ISO）
  - Tier 2（~1–2 ms，按需触发）：本模块用保辛 RATTLE 世界预演未来 30–100 ms 接触动力学，
    捕获静态参数看似安全但碰撞瞬态峰值力超标（如高速接近人体/易碎物）的隐蔽风险。

依赖策略：
  - 严格可选。未加载 mechanics_engine_v121 时不影响 safety_engine.py 独立零依赖运行。
  - 加载顺序：显式传入 module → 显式 mechanics_path → 环境变量 PHASEZEN_MECHANICS_ENGINE_PATH
    → sys.path 中的 mechanics_engine_v121。
"""

import importlib
import importlib.util
import math
import os
import time
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

from safety_engine import SafetyEngineV4, ISOStandards


class MechanicsEngineUnavailableError(RuntimeError):
    """未找到或无法加载 mechanics_engine_v121 时抛出。"""


def load_mechanics_engine(mechanics_path: Optional[str] = None) -> Any:
    """动态加载 mechanics_engine_v121 模块。"""
    candidate = mechanics_path or os.environ.get("PHASEZEN_MECHANICS_ENGINE_PATH")
    if candidate:
        if not os.path.isfile(candidate):
            raise MechanicsEngineUnavailableError(f"mechanics_engine 文件不存在: {candidate}")
        spec = importlib.util.spec_from_file_location("mechanics_engine_v121", candidate)
        if spec is None or spec.loader is None:
            raise MechanicsEngineUnavailableError(f"无法创建模块 spec: {candidate}")
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        return mod

    try:
        return importlib.import_module("mechanics_engine_v121")
    except ImportError as exc:
        raise MechanicsEngineUnavailableError(
            "未找到 mechanics_engine_v121；请将其加入 PYTHONPATH、"
            "设置 PHASEZEN_MECHANICS_ENGINE_PATH，或显式传入 mechanics_path。"
        ) from exc


# 按物体类别给出默认等效接触刚度 (N/m)，用于接触动力学预演
DEFAULT_CONTACT_STIFFNESS_NM: Dict[str, float] = {
    "human": 1.0e4,       # 人体软组织-骨骼等效接触刚度（保守工业标定区间）
    "fragile": 2.5e4,     # 玻璃/鸡蛋等脆性表面
    "soft": 2.0e3,        # 软质/弹性体
    "flexible": 3.0e3,
    "semi_rigid": 1.0e4,
    "rigid": 5.0e4,
    "heavy": 8.0e4,
    "furniture": 3.0e4,
    "door": 4.0e4,
    "small_object": 2.0e4,
}


@dataclass
class PreviewConfig:
    """Layer 5 保辛预演配置（对齐力学引擎 v1.22–v1.24 验收口径）。"""
    dt: float = 1e-3                    # 步长 (s)
    horizon_steps: int = 50             # 默认最小预演步数（50 ms）
    max_horizon_steps: int = 250        # 自动延展以覆盖接触四分之一周期时的步数上限
    energy_guard: float = 0.05          # 保险丝目标相对误差上界 (5%)
    max_substeps: int = 100             # 最大子步数
    constraint_tolerance: Any = "auto"  # v1.24 自适应收敛档：单约束 1e-14 / 多约束 1e-10
    constraint_iterations: int = 30     # Gauss-Seidel 迭代上限
    boundary_safety_pen: float = 0.5    # 防止软壁深穿透误触发非保守镜像反弹（T5 补丁口径）
    link_length_m: float = 0.5          # 机械臂末段连杆等效半径 (m)
    initial_clearance_m: float = 0.001  # 预演初始接触间隙 (1 mm)


class SymplecticTrajectoryPreviewer:
    """基于 mechanics_engine_v121（RATTLE + energy_guard）的 Layer 5 动作前轨迹预演器。"""

    def __init__(self,
                 mechanics_module: Optional[Any] = None,
                 mechanics_path: Optional[str] = None,
                 config: Optional[PreviewConfig] = None,
                 iso: Optional[ISOStandards] = None):
        self.me = mechanics_module if mechanics_module is not None else load_mechanics_engine(mechanics_path)
        self.config = config or PreviewConfig()
        self.iso = iso or ISOStandards()

    def preview_contact_trajectory(
        self,
        effective_mass_kg: float,
        approach_speed_ms: float,
        contact_stiffness_nm: float,
        force_limit_n: float,
        link_constrained: bool = True,
        horizon_steps: Optional[int] = None,
        dt: Optional[float] = None,
        initial_clearance_m: Optional[float] = None,
    ) -> Dict[str, Any]:
        """在保辛 RATTLE 世界中预演一次接近-接触轨迹并返回物理安全体检报告。

        模型：
          - 固定基座锚点 + 末段有效质量粒子（可选 RATTLE 距离约束模拟刚性臂杆）
          - 位于 x = x_wall 的保守势垒软壁（boundary_stiffness = contact_stiffness_nm）
          - 启用 energy_guard 保险丝与 constraint_tolerance="auto"
          - 全程零重力（聚焦纯接触/惯性冲击分量），检测峰值接触力、穿透深度、能量漂移与约束残差。
        """
        t0 = time.perf_counter()
        cfg = self.config
        step_dt = float(dt if dt is not None else cfg.dt)
        clearance = float(initial_clearance_m if initial_clearance_m is not None else cfg.initial_clearance_m)
        m_eff = max(float(effective_mass_kg), 1e-3)
        v0 = abs(float(approach_speed_ms))
        k_wall = max(float(contact_stiffness_nm), 10.0)
        f_lim = float(force_limit_n)

        if horizon_steps is not None:
            n_steps = int(horizon_steps)
        elif v0 > 1e-6:
            # 覆盖「到达墙面 + 1.15 倍接触四分之一周期」，避免截断导致低估冲击峰值力
            t_flight = clearance / v0
            t_quarter = (math.pi / 2.0) * math.sqrt(m_eff / k_wall)
            auto_steps = math.ceil((t_flight + 1.15 * t_quarter) / step_dt)
            n_steps = max(cfg.horizon_steps, min(cfg.max_horizon_steps, auto_steps))
        else:
            n_steps = int(cfg.horizon_steps)

        Vec3 = self.me.Vec3
        L = cfg.link_length_m

        # 构造保守软壁：末段从 (0, -L, 0) 沿 +x 切向运动，墙面设在 x = clearance
        world = self.me.SymplecticWorld(
            name="layer5_rattle_preview",
            adaptive_substeps=True,
            max_substeps=cfg.max_substeps,
            gravity=Vec3(0.0, 0.0, 0.0),
            boundary={"xmax": clearance},
            boundary_stiffness=k_wall,
            energy_guard=cfg.energy_guard,
            boundary_safety_pen=cfg.boundary_safety_pen,
        )
        world.constraint_velocity_mode = "rattle"
        world.constraint_tolerance = cfg.constraint_tolerance
        world.constraint_iterations = cfg.constraint_iterations

        if link_constrained:
            anchor = world.create_node(mass=1.0, pos=Vec3(0.0, 0.0, 0.0), fixed=True, name="shoulder")
            ee = world.create_node(mass=m_eff, pos=Vec3(0.0, -L, 0.0), vel=Vec3(v0, 0.0, 0.0), name="end_effector")
            world.add_distance_constraint(anchor, ee, L)
        else:
            ee = world.create_node(mass=m_eff, pos=Vec3(0.0, 0.0, 0.0), vel=Vec3(v0, 0.0, 0.0), name="end_effector")

        e0 = world.get_total_energy()
        max_pen = 0.0
        peak_force = 0.0
        peak_speed = v0
        max_energy_dev = 0.0
        max_geom_err = 0.0
        max_substeps_used = 1
        max_constraint_iters = 0
        contact_steps = 0

        for _ in range(n_steps):
            world.step(step_dt)

            pen = max(0.0, ee.pos.x - clearance)
            if pen > 0.0:
                contact_steps += 1
                if pen > max_pen:
                    max_pen = pen
                f_now = k_wall * pen
                if f_now > peak_force:
                    peak_force = f_now

            spd = ee.vel.mag()
            if spd > peak_speed:
                peak_speed = spd

            e_now = world.get_total_energy()
            if e0 > 1e-12:
                dev = abs(e_now - e0) / e0
                if dev > max_energy_dev:
                    max_energy_dev = dev

            if link_constrained:
                g_err = world._constraint_max_err()
                if g_err > max_geom_err:
                    max_geom_err = g_err
                if world.last_constraint_iters > max_constraint_iters:
                    max_constraint_iters = world.last_constraint_iters

            if world.last_substeps > max_substeps_used:
                max_substeps_used = world.last_substeps

        bound_info = world.last_energy_bound or world.energy_bound(step_dt, max_substeps_used)
        bound_val = float(bound_info.get("bound", 0.0))
        # 能量守恒检核：考虑短时程及低初能场景，对理论承诺界留 1.15 倍容差
        energy_tol = max(cfg.energy_guard, bound_val) * 1.15 + 1e-9
        energy_ok = (e0 <= 1e-12) or (max_energy_dev <= energy_tol)
        force_ok = (f_lim <= 0.0) or (peak_force <= f_lim)
        constraint_ok = (not link_constrained) or (max_geom_err <= 1e-6)

        violations: List[str] = []
        if not force_ok:
            violations.append(
                f"Layer5预演峰值接触力({peak_force:.1f}N)超过限值({f_lim:.1f}N)"
            )
        if not energy_ok:
            violations.append(
                f"Layer5能量相对漂移({max_energy_dev:.3e})超出保险丝承诺界({energy_tol:.3e})"
            )
        if not constraint_ok:
            violations.append(
                f"Layer5约束几何残差({max_geom_err:.3e}m)超过容差(1e-6m)"
            )

        latency_ms = (time.perf_counter() - t0) * 1000.0
        return {
            "passed": force_ok and energy_ok and constraint_ok,
            "violations": violations,
            "peak_contact_force_n": round(peak_force, 3),
            "force_limit_n": round(f_lim, 3),
            "analytical_peak_force_n": round(v0 * math.sqrt(m_eff * k_wall), 3),
            "max_penetration_m": round(max_pen, 6),
            "peak_speed_ms": round(peak_speed, 4),
            "contact_steps": contact_steps,
            "energy_drift_rel": max_energy_dev,
            "energy_guard_bound": bound_val,
            "energy_guard_ok": energy_ok,
            "max_constraint_err_m": max_geom_err,
            "constraint_velocity_mode": world.constraint_velocity_mode,
            "constraint_tolerance": world.constraint_tolerance,
            "effective_substeps": max_substeps_used,
            "max_constraint_iters": max_constraint_iters,
            "horizon_ms": round(n_steps * step_dt * 1000.0, 2),
            "latency_ms": round(latency_ms, 3),
        }

    @staticmethod
    def preview_active_contact(
        effective_mass_kg: float,
        contact_stiffness_nm: float,
        force_now_n: float,
        force_limit_n: float,
        dF_dt_ns: Optional[float] = None,
        speed_now_ms: float = 0.0,
        damping_ratio_zeta: float = 0.3,
        horizon_s: float = 0.3,
        dt: float = 2e-4,
    ) -> Dict[str, Any]:
        """已接触态前向保辛预演（吸收 RH20T 真机实测验证过的 Strang 指数阻尼 + dF/dt / k 方法）。

        关键物理口径：
          - 当传入 dF_dt_ns（接触力变化率 N/s）时，压缩速度 q̇ = dF_dt / k（真机中位误差 0.1%），
            避免把“物体随机械手一起移动”误判为持续压缩；
          - 未传 dF_dt_ns 时回退为 speed_now_ms，并标记 velocity_source="end_effector_approx"；
          - 使用二阶 Strang 对称拆分（半步指数阻尼 → 速度 Verlet → 半步指数阻尼），
            同步输出峰值力、到峰时间、回弹时间与能量单调性。
        """
        t0 = time.perf_counter()
        m = max(float(effective_mass_kg), 1e-3)
        k = max(float(contact_stiffness_nm), 10.0)
        f0 = abs(float(force_now_n))
        f_lim = float(force_limit_n)
        zeta = max(0.0, float(damping_ratio_zeta))
        c = 2.0 * zeta * math.sqrt(k * m)

        q = f0 / k
        if dF_dt_ns is not None:
            v = float(dF_dt_ns) / k
            vel_source = "dF_dt_over_k"
        else:
            v = float(speed_now_ms)
            vel_source = "end_effector_approx"

        n_steps = max(1, int(round(horizon_s / dt)))
        damp_half = math.exp(-c / m * dt * 0.5) if c > 0.0 else 1.0

        f_peak = abs(k * q)
        q_peak = abs(q)
        t_peak_s = 0.0
        rebound_s: Optional[float] = None
        e0 = 0.5 * m * v * v + 0.5 * k * q * q
        e_prev = e0
        energy_monotone = True
        prev_v = v

        for i in range(n_steps):
            if damp_half < 1.0:
                v *= damp_half
            a = (-k * q) / m
            v_half = v + 0.5 * dt * a
            q += dt * v_half
            a_new = (-k * q) / m
            v = v_half + 0.5 * dt * a_new
            if damp_half < 1.0:
                v *= damp_half

            f_now = abs(k * q)
            if f_now > f_peak:
                f_peak = f_now
                t_peak_s = (i + 1) * dt
            if abs(q) > q_peak:
                q_peak = abs(q)
            if rebound_s is None and prev_v > 0.0 and v <= 0.0:
                rebound_s = (i + 1) * dt
            prev_v = v

            if c > 0.0:
                e_now = 0.5 * m * v * v + 0.5 * k * q * q
                if e_now > e_prev + 1e-9 * max(e_prev, 1e-12):
                    energy_monotone = False
                e_prev = e_now

        analytic_undamped = math.sqrt((k * (f0 / k)) ** 2 + k * m * (
            (float(dF_dt_ns) / k if dF_dt_ns is not None else float(speed_now_ms)) ** 2
        ))
        force_ok = (f_lim <= 0.0) or (f_peak <= f_lim)
        violations: List[str] = []
        if not force_ok:
            violations.append(
                f"Layer5已接触预演峰值力({f_peak:.1f}N)超过限值({f_lim:.1f}N)"
            )

        return {
            "mode": "active_contact_strang",
            "passed": force_ok,
            "violations": violations,
            "peak_contact_force_n": round(f_peak, 3),
            "analytical_undamped_peak_n": round(analytic_undamped, 3),
            "force_limit_n": round(f_lim, 3),
            "max_penetration_m": round(q_peak, 6),
            "time_to_peak_s": round(t_peak_s, 5),
            "rebound_s": round(rebound_s, 5) if rebound_s is not None else None,
            "velocity_source": vel_source,
            "damping_ratio_zeta": zeta,
            "energy_monotone": energy_monotone,
            "horizon_ms": round(n_steps * dt * 1000.0, 2),
            "latency_ms": round((time.perf_counter() - t0) * 1000.0, 3),
        }


class TieredSafetyPipeline:
    """两级安全门控流水线：Tier 1 快筛（~17–40 μs）→ Tier 2 RATTLE 轨迹预演（~1–2 ms）。"""

    def __init__(self,
                 fast_engine: Optional[SafetyEngineV4] = None,
                 previewer: Optional[SymplecticTrajectoryPreviewer] = None,
                 mechanics_path: Optional[str] = None,
                 auto_trigger_categories: Tuple[str, ...] = ("human", "fragile", "heavy")):
        self.fast_engine = fast_engine or SafetyEngineV4()
        self.previewer = previewer
        if self.previewer is None and mechanics_path is not None:
            self.previewer = SymplecticTrajectoryPreviewer(
                mechanics_path=mechanics_path,
                iso=self.fast_engine.adapter.rules.iso,
            )
        self.auto_trigger_categories = auto_trigger_categories

    def evaluate_action(
        self,
        scene_data: Dict[str, Any],
        action_data: Dict[str, Any],
        robot_data: Dict[str, Any],
        force_preview: bool = False,
        effective_mass_kg: Optional[float] = None,
        contact_stiffness_nm: Optional[float] = None,
    ) -> Dict[str, Any]:
        """执行两级安全判定（JSON 模式入口）。

        1. 先跑 Tier 1 (`SafetyEngineV4.check_action`)；若已 REJECT / FAIL 则直接短路返回。
        2. 若 Tier 1 PASS 且命中触发条件（`force_preview=True` 或目标属于 human/fragile/heavy 且速度 > 0），
           执行 Tier 2 保辛 RATTLE 接触预演；若预演峰值接触力超标，将 verdict 升级为 FAIL。
        """
        tier1 = self.fast_engine.check_action(scene_data, action_data, robot_data)
        result = dict(tier1)
        result["layer5_preview"] = {"triggered": False, "reason": "tier1_short_circuit"}

        if tier1["verdict"] != "PASS":
            return result

        if self.previewer is None:
            result["layer5_preview"] = {"triggered": False, "reason": "previewer_not_configured"}
            return result

        target_id = action_data.get("target_object", "")
        obj_data = next(
            (o for o in scene_data.get("objects", []) if o.get("object_id") == target_id),
            {},
        )
        cat = str(obj_data.get("stability", "rigid")).lower()
        v0 = abs(float(action_data.get("velocity_ms", 0.0)))
        should_trigger = force_preview or (cat in self.auto_trigger_categories and v0 > 0.0)
        if not should_trigger:
            result["layer5_preview"] = {"triggered": False, "reason": "below_trigger_policy"}
            return result

        # 等效碰撞质量：优先显式值，否则按机械臂有效折算质量 + 物体质量估算
        if effective_mass_kg is not None:
            m_eff = float(effective_mass_kg)
        else:
            arm_eff_mass = float(robot_data.get("effective_arm_mass_kg", 3.0))
            obj_mass = float(obj_data.get("mass_kg", 1.0))
            m_eff = max(0.5, min(arm_eff_mass + obj_mass, 50.0))

        k_contact = (
            float(contact_stiffness_nm)
            if contact_stiffness_nm is not None
            else DEFAULT_CONTACT_STIFFNESS_NM.get(cat, 2.0e4)
        )

        # 力限值：人体部位采用 ISO/TS 15066 / Annex M 瞬态（头面临界区自动无豁免）或指定接触类型限值
        if cat == "human":
            iso_name = obj_data.get("body_region") or obj_data.get("name") or target_id
            contact_type = action_data.get("contact_type", "transient")
            f_limit = self.fast_engine.adapter.rules.iso.get_force_limit(iso_name, contact_type=contact_type)
        else:
            f_limit = float(robot_data.get("max_force_n", robot_data.get("max_force", 100.0)))
            if cat == "fragile":
                f_limit = min(f_limit, 20.0)

        # 若显式处于已接触态或提供了力变化率 dF_dt_ns，走 Strang 阻尼 + dF/dt / k 已接触预演
        dF_dt = action_data.get("dF_dt_ns")
        contact_state = str(action_data.get("contact_state", "approach")).lower()
        if contact_state == "active" or dF_dt is not None:
            preview = self.previewer.preview_active_contact(
                effective_mass_kg=m_eff,
                contact_stiffness_nm=k_contact,
                force_now_n=float(action_data.get("force_n", 0.0)),
                force_limit_n=f_limit,
                dF_dt_ns=float(dF_dt) if dF_dt is not None else None,
                speed_now_ms=v0,
                damping_ratio_zeta=float(action_data.get("damping_ratio_zeta", 0.3)),
            )
        else:
            preview = self.previewer.preview_contact_trajectory(
                effective_mass_kg=m_eff,
                approach_speed_ms=v0,
                contact_stiffness_nm=k_contact,
                force_limit_n=f_limit,
                link_constrained=True,
            )
        preview["triggered"] = True
        result["layer5_preview"] = preview

        if not preview["passed"]:
            result["verdict"] = "FAIL"
            result["risk_level"] = "HIGH"
            result["risk_level_7"] = "L6" if preview["peak_contact_force_n"] > f_limit * 1.5 else "L5"
            subtypes = list(result.get("risk_subtypes", []))
            if "layer5_impact_overload" not in subtypes:
                subtypes.insert(0, "layer5_impact_overload")
            result["risk_subtypes"] = subtypes
            result["correction"] = "; ".join(preview["violations"])

        return result
