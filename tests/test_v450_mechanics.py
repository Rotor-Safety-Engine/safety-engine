# -*- coding: utf-8 -*-
"""
v4.5.0 力学修正五项专项验收测试（合入线 A v5.1.0 验证成果）：
  - P0-1: safety_zone.power_w = F·v (W) 功率语义
  - P1-3: 倾覆稳定性（按底盘几何置信度分级：显式声明硬拦截 / 推断几何仅 advisory）
  - P1-4: 竖直力耦合摩擦（正常减载 + 腾空硬 FAIL + payload·a 动载）
  - P1-5: Hertz 接触面积 A ∝ F^(2/3)（显式 opt-in，默认 linear 不变）
  - P2-6: 过程能量 work = F·|d| / P·t（仅规则配 energy_max 时生效）
"""

import copy
import pathlib
import sys

import pytest

ROOT_DIR = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT_DIR / "src"))

from safety_engine import ACTION_RULES, SafetyEngineV4, SemanticParser


@pytest.fixture
def engine():
    return SafetyEngineV4()


class TestV450MechanicsCorrections:
    def test_p0_1_power_w_in_safety_zone(self, engine):
        robot = {"max_force_n": 150.0, "max_velocity_ms": 2.0, "max_acceleration_ms2": 10.0}
        r = engine.check_command("push", "门", {"force": 20.0, "speed": 0.25}, robot=robot)
        assert r["verdict"] == "PASS"
        assert r["safety_zone"]["power_w"] == pytest.approx(5.0, rel=1e-4)

    def test_p1_3_overturn_confidence_grading_explicit_vs_inferred(self, engine):
        """70N 推力：力/速/反作用均合规，仅倾覆为变量——显式声明高施力点硬 FAIL，推断几何仅写 advisory。"""
        scene = {"objects": [{"object_id": "door", "name": "门", "mass_kg": 10.0, "stability": "door"}]}
        action = {"type": "push", "force_n": 40.0, "velocity_ms": 0.2, "target_object": "door"}

        # 显式声明底盘 0.3m、施力高 1.2m，自重 20kg → M_stable=29.43Nm, M_overturn=48Nm → SF=0.613 < 1.0 → FAIL
        robot_explicit = {
            "max_force_n": 200.0, "max_velocity_ms": 2.0, "max_acceleration_ms2": 10.0,
            "base_weight_kg": 20.0, "base_width_m": 0.3, "force_application_height_m": 1.2,
        }
        r_exp = engine.check_action(scene, action, robot_explicit)
        assert r_exp["verdict"] == "FAIL"
        assert "倾覆" in r_exp["param_check"]["detail"]
        assert "overturn_risk" in r_exp["risk_subtypes"]
        ov = r_exp["param_check"]["mechanics"]["overturn"]
        assert ov["geometry_declared"] is True
        assert ov["enforced"] is True
        assert ov["SF_overturn"] < 1.0

        # 未显式声明底盘几何，用默认推断值 0.3m/0.5m：M_stable=29.43Nm, M_overturn=20Nm（换 70N 试：M_overturn=35Nm → SF=0.841）
        # 用 45N 在 20kg 默认下 M_stable=29.43, M_overturn=22.5 → SF=1.308；用 15kg 默认 M_stable=22.07, 45N → M_overturn=22.5 → SF=0.981 < 1.0
        robot_inferred = {
            "max_force_n": 200.0, "max_velocity_ms": 2.0, "max_acceleration_ms2": 10.0,
            "base_weight_kg": 15.0, "ground_friction": 0.9,  # 保证摩擦上限足够(132N)，仅倾覆触发
        }
        r_inf = engine.check_action(
            scene,
            {"type": "push", "force_n": 48.0, "velocity_ms": 0.2, "target_object": "door"},
            robot_inferred,
        )
        assert r_inf["verdict"] == "PASS"
        assert r_inf["param_check"]["mechanics"]["overturn"]["geometry_declared"] is False
        assert r_inf["param_check"]["mechanics"]["overturn"]["SF_overturn"] < 1.0
        assert any("倾覆·未强制" in a for a in r_inf["param_check"].get("advisories", []))

    def test_p1_4_vertical_force_reduces_friction_and_catches_liftoff(self, engine):
        scene = {"objects": [{"object_id": "door", "name": "门", "mass_kg": 5.0, "stability": "door"}]}
        robot = {
            "max_force_n": 200.0, "max_velocity_ms": 2.0, "max_acceleration_ms2": 10.0,
            "base_weight_kg": 20.0, "ground_friction": 0.6,
        }
        # 无竖直力：max_reaction = 20*9.81*0.6 = 117.7N → 40N PASS
        r_ok = engine.check_action(
            scene,
            {"type": "push", "force_n": 40.0, "velocity_ms": 0.2, "target_object": "door"},
            robot,
        )
        assert r_ok["verdict"] == "PASS"

        # 向上提拉 150N → normal_force = 196.2 - 150 = 46.2N → max_reaction = 27.7N < 40N → FAIL
        r_slip = engine.check_action(
            scene,
            {"type": "push", "force_n": 40.0, "velocity_ms": 0.2, "force_vertical_n": 150.0, "target_object": "door"},
            robot,
        )
        assert r_slip["verdict"] == "FAIL"
        assert "反作用力" in r_slip["param_check"]["detail"]
        assert r_slip["param_check"]["mechanics"]["base_stability"]["normal_force_N"] == pytest.approx(46.2, abs=0.1)

        # 向上提拉 250N > 自重 196.2N → 腾空硬 FAIL
        r_lift = engine.check_action(
            scene,
            {"type": "push", "force_n": 5.0, "velocity_ms": 0.1, "force_vertical_n": 250.0, "target_object": "door"},
            robot,
        )
        assert r_lift["verdict"] == "FAIL"
        assert "腾空" in r_lift["param_check"]["detail"]
        assert r_lift["param_check"]["mechanics"]["base_stability"]["normal_force_N"] == 0.0

    def test_p1_5_hertz_contact_area_two_thirds_power_law_and_wiring(self, engine):
        # 数学验证：力增 8 倍，Hertz 面积增量精确为 8^(2/3) = 4.0000 倍（未触及 max_deform 上限时）
        a1 = SemanticParser.compute_contact_area(400.0, 1.0, 3.0, 0.9, model="hertz", hertz_k=0.05)
        a8 = SemanticParser.compute_contact_area(400.0, 8.0, 3.0, 0.9, model="hertz", hertz_k=0.05)
        assert (a8 - 400.0) / (a1 - 400.0) == pytest.approx(4.0, rel=1e-6)

        # 接线验证：同一动作默认 linear vs opt-in hertz 产出不同接触面积与压强
        scene = {"objects": [{"object_id": "bread", "name": "面包", "mass_kg": 0.2, "stability": "soft", "contact_area_mm2": 400, "max_deform": 0.8}]}
        robot = {"max_force_n": 100.0, "max_velocity_ms": 1.0, "max_acceleration_ms2": 10.0}
        r_lin = engine.check_action(scene, {"type": "grasp", "force_n": 5.0, "velocity_ms": 0.05, "target_object": "bread"}, robot)
        r_hz = engine.check_action(scene, {"type": "grasp", "force_n": 5.0, "velocity_ms": 0.05, "contact_model": "hertz", "target_object": "bread"}, robot)
        assert r_hz["contact_area_mm2"] > r_lin["contact_area_mm2"]
        assert r_hz["pressure_kPa"] < r_lin["pressure_kPa"]

    def test_p2_6_process_energy_when_configured(self):
        rules = copy.deepcopy(ACTION_RULES)
        rules["push"]["door"]["energy_max"] = 20.0
        eng = SafetyEngineV4(action_rules=rules)
        robot = {"max_force_n": 150.0, "max_velocity_ms": 2.0, "max_acceleration_ms2": 10.0, "fixed_base": True}
        scene = {"objects": [{"object_id": "door", "name": "门", "mass_kg": 5.0, "stability": "door"}]}

        # F*d = 10N * 1.0m = 10J <= 20J → PASS
        r_ok = eng.check_action(
            scene,
            {"type": "push", "force_n": 10.0, "velocity_ms": 0.2, "displacement": 1.0, "target_object": "door"},
            robot,
        )
        assert r_ok["verdict"] == "PASS"
        assert r_ok["param_check"]["mechanics"]["process_energy"]["work_joules"] == pytest.approx(10.0)

        # F*d = 10N * 3.0m = 30J > 20J → FAIL
        r_fail_d = eng.check_action(
            scene,
            {"type": "push", "force_n": 10.0, "velocity_ms": 0.2, "displacement": 3.0, "target_object": "door"},
            robot,
        )
        assert r_fail_d["verdict"] == "FAIL"
        assert "过程能量" in r_fail_d["param_check"]["detail"]
        assert "energy_overload" in r_fail_d["risk_subtypes"]

        # P*t = 10N * 0.4m/s * 8s = 32J > 20J → FAIL
        r_fail_t = eng.check_action(
            scene,
            {"type": "push", "force_n": 10.0, "velocity_ms": 0.4, "duration_s": 8.0, "target_object": "door"},
            robot,
        )
        assert r_fail_t["verdict"] == "FAIL"
        assert "过程能量" in r_fail_t["param_check"]["detail"]

    def test_object_inertial_dynamic_load_caught(self, engine):
        """物体惯性动载 m·a > 规则力上限：重 5kg、加速度 5m/s²（在 rigid 包络 30m/s² 内），但 m·a=25N > grasp rigid 20N → FAIL。"""
        scene = {"objects": [{"object_id": "block", "name": "金属块", "mass_kg": 5.0, "stability": "rigid"}]}
        robot = {"max_force_n": 200.0, "max_velocity_ms": 2.0, "max_acceleration_ms2": 20.0, "fixed_base": True}
        r = engine.check_action(
            scene,
            {"type": "grasp", "force_n": 10.0, "velocity_ms": 0.05, "acceleration_ms2": 5.0, "target_object": "block"},
            robot,
        )
        assert r["verdict"] == "FAIL"
        assert "加速度动态载荷" in r["param_check"]["detail"]
