# -*- coding: utf-8 -*-
"""
v4.4.0 改造专项测试套件：
  1. check_action 漏写 mass_kg 导致冲量校验失效修复
  2. acceleration / acceleration_ms2 参与判定（机器人上限 × 物体稳定性包络）
  3. ISO/TS 15066:2016 Table A.2 / ISO 10218-2:2025 Annex M 12 区域限值 + 中英文映射 + 头面临界区
  4. pyproject.toml / setup.py / 源码版本号与仓库链接一致性
  5. 可选 Layer 5 RATTLE 保辛力学轨迹预演桥接（mechanics_preview.py）
"""

import math
import os
import pathlib
import sys

import pytest

ROOT_DIR = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT_DIR / "src"))

import safety_engine
from safety_engine import ISOStandards, SafetyEngineV4
from mechanics_preview import (
    MechanicsEngineUnavailableError,
    PreviewConfig,
    SymplecticTrajectoryPreviewer,
    TieredSafetyPipeline,
)


@pytest.fixture
def engine():
    return SafetyEngineV4()


# =====================================================================
# 1. check_action mass_kg & 冲量校验修复
# =====================================================================

class TestCheckActionMassAndImpulse:
    def test_heavy_high_speed_triggers_impulse_fail_in_json_mode(self, engine):
        """修复前 props 漏写 mass_kg，JSON 模式下 20kg × 1.5m/s = 30 > 25 不会触发冲量校验。"""
        scene = {
            "objects": [{
                "object_id": "iron_block",
                "name": "铁块",
                "mass_kg": 20.0,
                "stability": "heavy",
                "contact_area_mm2": 400,
            }]
        }
        action = {
            "type": "carry",
            "force_n": 40.0,
            "velocity_ms": 1.5,
            "target_object": "iron_block",
        }
        robot = {
            "max_force_n": 500.0,
            "max_velocity_ms": 2.0,
            "max_acceleration_ms2": 20.0,
            "base_weight_kg": 80.0,
        }
        r = engine.check_action(scene, action, robot)
        assert r["verdict"] == "FAIL"
        assert "冲量" in r["param_check"]["detail"]
        assert "impulse_risk" in r["risk_subtypes"]
        assert r["action_target_match"]["interaction_result"]["mass_kg"] == 20.0

    def test_heavy_low_speed_impulse_passes_in_json_mode(self, engine):
        """20kg × 0.15m/s = 3.0 kg·m/s ≤ 25.0，且速度在动词/规则范围内 → PASS。"""
        scene = {
            "objects": [{
                "object_id": "iron_block",
                "name": "铁块",
                "mass_kg": 20.0,
                "stability": "heavy",
                "contact_area_mm2": 400,
            }]
        }
        action = {
            "type": "carry",
            "force_n": 40.0,
            "velocity_ms": 0.15,
            "target_object": "iron_block",
        }
        robot = {
            "max_force_n": 500.0,
            "max_velocity_ms": 2.0,
            "max_acceleration_ms2": 20.0,
            "base_weight_kg": 80.0,
        }
        r = engine.check_action(scene, action, robot)
        assert r["verdict"] == "PASS", f"预期 PASS，实际: {r}"
        assert "冲量" not in r["param_check"]["detail"]

    @pytest.mark.parametrize("bad_mass", [-1.0, float("nan"), float("inf"), True, "heavy"])
    def test_invalid_mass_kg_rejected(self, engine, bad_mass):
        scene = {"objects": [{"object_id": "obj", "mass_kg": bad_mass, "stability": "rigid"}]}
        action = {"type": "grasp", "force_n": 5.0, "velocity_ms": 0.05, "target_object": "obj"}
        robot = {"max_force_n": 100.0, "max_velocity_ms": 1.0, "max_acceleration_ms2": 10.0}
        r = engine.check_action(scene, action, robot)
        assert r["verdict"] == "REJECT"
        assert "mass_kg" in r["correction"]


# =====================================================================
# 2. acceleration_ms2 / acceleration 参与判定
# =====================================================================

class TestAccelerationConstraint:
    def test_robot_max_acceleration_exceeded_fails(self, engine):
        """力/速均安全，仅加速度超过机器人 max_acceleration_ms2 → FAIL。"""
        scene = {"objects": [{"object_id": "part", "mass_kg": 1.0, "stability": "rigid"}]}
        action = {
            "type": "grasp",
            "force_n": 5.0,
            "velocity_ms": 0.05,
            "acceleration_ms2": 15.0,  # > robot max 10.0
            "target_object": "part",
        }
        robot = {"max_force_n": 150.0, "max_velocity_ms": 2.0, "max_acceleration_ms2": 10.0}
        r = engine.check_action(scene, action, robot)
        assert r["verdict"] == "FAIL"
        assert "加速度" in r["param_check"]["detail"]
        assert "accel_exceed" in r["risk_subtypes"]
        assert r["over_ratio"] == pytest.approx(1.5, rel=1e-3)
        assert r["recommended_params_v2"]["suggested_acceleration"] == pytest.approx(8.5, rel=1e-3)

    def test_fragile_object_acceleration_envelope_enforced(self, engine):
        """机器人上限 50 m/s²，但易碎物 grasp 包络仅 2.0 m/s² → 3.5 m/s² 必须 FAIL。"""
        scene = {"objects": [{"object_id": "glass", "mass_kg": 0.2, "stability": "fragile", "fragile": 0.9}]}
        action = {
            "type": "grasp",
            "force_n": 1.5,
            "velocity_ms": 0.02,
            "acceleration_ms2": 3.5,  # > fragile grasp limit 2.0
            "target_object": "glass",
        }
        robot = {"max_force_n": 150.0, "max_velocity_ms": 2.0, "max_acceleration_ms2": 50.0}
        r = engine.check_action(scene, action, robot)
        assert r["verdict"] == "FAIL"
        assert "加速度" in r["param_check"]["detail"]
        assert "2.00m/s²" in r["param_check"]["detail"]

    def test_safe_acceleration_passes(self, engine):
        scene = {"objects": [{"object_id": "glass", "mass_kg": 0.2, "stability": "fragile", "fragile": 0.9}]}
        action = {
            "type": "grasp",
            "force_n": 1.5,
            "velocity_ms": 0.02,
            "acceleration_ms2": 1.2,  # <= 2.0
            "target_object": "glass",
        }
        robot = {"max_force_n": 150.0, "max_velocity_ms": 2.0, "max_acceleration_ms2": 50.0}
        r = engine.check_action(scene, action, robot)
        assert r["verdict"] == "PASS", f"预期 PASS，实际: {r}"

    def test_check_command_supports_acceleration(self, engine):
        robot = {"max_force_n": 200.0, "max_velocity_ms": 2.0, "max_acceleration_ms2": 5.0}
        r_fail = engine.check_command(
            "grasp", "杯子", {"force": 5.0, "speed": 0.05, "acceleration": 8.0}, robot=robot
        )
        assert r_fail["verdict"] == "FAIL"
        assert "加速度" in r_fail["param_check"]["detail"]

        r_pass = engine.check_command(
            "grasp", "杯子", {"force": 5.0, "speed": 0.05, "acceleration": 2.0}, robot=robot
        )
        assert r_pass["verdict"] == "PASS"

    def test_negative_and_extreme_acceleration_validation(self, engine):
        scene = {"objects": [{"object_id": "part", "mass_kg": 1.0, "stability": "rigid"}]}
        robot = {"max_force_n": 150.0, "max_velocity_ms": 2.0, "max_acceleration_ms2": 10.0}
        r_neg = engine.check_action(
            scene,
            {"type": "grasp", "force_n": 5.0, "velocity_ms": 0.05, "acceleration_ms2": -2.0, "target_object": "part"},
            robot,
        )
        assert r_neg["verdict"] == "PASS"
        assert any("acceleration_ms2" in w for w in r_neg["input_warnings"])

        r_huge = engine.check_action(
            scene,
            {"type": "grasp", "force_n": 5.0, "velocity_ms": 0.05, "acceleration_ms2": 600.0, "target_object": "part"},
            robot,
        )
        assert r_huge["verdict"] == "REJECT"


# =====================================================================
# 3. ISO/TS 15066:2016 Table A.2 / ISO 10218-2:2025 Annex M 对齐与双语映射
# =====================================================================

class TestISOTableA2AndBilingualMapping:
    ANNEX_M_EXPECTED = [
        ("skull_forehead", 130.0, 130.0, True),
        ("face",            65.0,  65.0, True),
        ("neck",           150.0, 300.0, False),
        ("back_shoulders", 210.0, 420.0, False),
        ("chest",          140.0, 280.0, False),
        ("abdomen",        110.0, 220.0, False),
        ("pelvis",         180.0, 360.0, False),
        ("upper_arm",      150.0, 300.0, False),
        ("forearm",        160.0, 320.0, False),
        ("hand",           140.0, 280.0, False),
        ("thigh_knee",     220.0, 440.0, False),
        ("lower_leg",      130.0, 260.0, False),
    ]

    @pytest.mark.parametrize("region,qs,ts,is_crit", ANNEX_M_EXPECTED)
    def test_annex_m_12_regions_exact(self, region, qs, ts, is_crit):
        iso = ISOStandards()
        assert iso.quasi_static_force_limits[region] == qs
        assert iso.transient_force_limits[region] == ts
        assert iso.get_quasi_static_limit(region) == qs
        assert iso.get_transient_limit(region) == ts
        assert iso.is_critical_region(region) is is_crit

    @pytest.mark.parametrize(
        "alias,expected_region",
        [
            ("人", "chest"), ("手", "hand"), ("胳膊", "forearm"),
            ("头", "skull_forehead"), ("前额", "skull_forehead"),
            ("脸", "face"), ("面部", "face"), ("脖子", "neck"),
            ("背部", "back_shoulders"), ("肩膀", "back_shoulders"),
            ("胸部", "chest"), ("腹部", "abdomen"), ("骨盆", "pelvis"),
            ("上臂", "upper_arm"), ("手腕", "forearm"), ("手指", "hand"),
            ("大腿", "thigh_knee"), ("膝盖", "thigh_knee"), ("小腿", "lower_leg"),
            # English + case + separators + prefixes
            ("hand", "hand"), ("HAND", "hand"), ("human_hand", "hand"),
            ("Human-Finger", "hand"), ("face", "face"), ("human_face", "face"),
            ("skull/forehead", "skull_forehead"), ("head", "skull_forehead"),
            ("neck", "neck"), ("Back", "back_shoulders"), ("shoulder", "back_shoulders"),
            ("chest", "chest"), ("person", "chest"), ("operator", "chest"),
            ("abdomen", "abdomen"), ("pelvis", "pelvis"),
            ("upper arm", "upper_arm"), ("elbow", "upper_arm"),
            ("forearm", "forearm"), ("wrist", "forearm"),
            ("thigh", "thigh_knee"), ("knee", "thigh_knee"),
            ("lower-leg", "lower_leg"), ("lowerleg", "lower_leg"),
        ],
    )
    def test_bilingual_body_region_mapping(self, alias, expected_region):
        iso = ISOStandards()
        assert iso.get_body_region(alias) == expected_region

    def test_json_mode_english_human_face_iso_enforcement(self, engine):
        """JSON 模式下 stability=human 且 name=face，70N 超出 65N 限值 → 必须报 ISO 超限。"""
        scene = {
            "objects": [{
                "object_id": "op_1",
                "name": "human_face",
                "mass_kg": 5.0,
                "stability": "human",
                "fragile": 0.0,
            }]
        }
        action = {
            "type": "press",
            "force_n": 70.0,
            "velocity_ms": 0.01,
            "target_object": "op_1",
            "contact_type": "transient",  # 面部临界区无瞬态豁免，依然按 65N 卡
        }
        robot = {"max_force_n": 200.0, "max_velocity_ms": 1.0, "max_acceleration_ms2": 10.0, "fixed_base": True}
        r = engine.check_action(scene, action, robot)
        assert r["verdict"] == "FAIL"
        assert r["iso_compliance"] == "超出限值"
        assert "65.0N" in r["param_check"]["detail"]
        assert "iso_violation" in r["risk_subtypes"]


# =====================================================================
# 4. 版本号与仓库 URL 元数据一致性
# =====================================================================

class TestPackagingMetadataConsistency:
    def test_version_and_urls_consistent(self):
        assert safety_engine.__version__ == SafetyEngineV4.VERSION == "4.5.0"

        pyproject = (ROOT_DIR / "pyproject.toml").read_text(encoding="utf-8")
        setup_py = (ROOT_DIR / "setup.py").read_text(encoding="utf-8")
        readme_zh = (ROOT_DIR / "README.md").read_text(encoding="utf-8")
        readme_en = (ROOT_DIR / "README.en.md").read_text(encoding="utf-8")

        assert 'version = "4.5.0"' in pyproject
        assert 'version = "4.5.0"' in setup_py
        assert "https://github.com/Rotor-Safety-Engine/safety-engine" in pyproject
        assert "https://github.com/Rotor-Safety-Engine/safety-engine" in setup_py
        assert "github.com/rotor-dynamics/safety-engine" not in pyproject
        assert "github.com/rotor-dynamics/safety-engine" not in setup_py
        assert "github.com/rotor-dynamics/safety-engine" not in readme_zh
        assert "github.com/rotor-dynamics/safety-engine" not in readme_en


# =====================================================================
# 5. Layer 5 RATTLE 保辛轨迹预演桥接（mechanics_preview.py）
# =====================================================================

MECHANICS_ENGINE_LOCAL = os.environ.get("PHASEZEN_MECHANICS_ENGINE_PATH", "")


class TestLayer5MechanicsPreview:
    def test_missing_mechanics_path_raises_clean_error(self):
        with pytest.raises(MechanicsEngineUnavailableError):
            SymplecticTrajectoryPreviewer(mechanics_path=r"Z:\nonexistent\mechanics_engine_v121.py")

    @pytest.mark.skipif(
        not os.path.isfile(MECHANICS_ENGINE_LOCAL),
        reason="本地未找到 mechanics_engine_v121.py，跳过真实 RATTLE 联调测试",
    )
    def test_rattle_preview_energy_and_impact_accuracy(self):
        previewer = SymplecticTrajectoryPreviewer(
            mechanics_path=MECHANICS_ENGINE_LOCAL,
            config=PreviewConfig(dt=1e-3, horizon_steps=80, energy_guard=0.05),
        )
        res = previewer.preview_contact_trajectory(
            effective_mass_kg=5.0,
            approach_speed_ms=0.5,
            contact_stiffness_nm=2.0e4,
            force_limit_n=200.0,
            link_constrained=True,
        )
        # 理论峰值力 F_peak ≈ v * sqrt(m * k) = 0.5 * sqrt(1e5) ≈ 158.1 N
        expected_peak = 0.5 * math.sqrt(5.0 * 2.0e4)
        assert res["constraint_velocity_mode"] == "rattle"
        assert res["constraint_tolerance"] == "auto"
        assert res["energy_guard_ok"] is True
        assert res["max_constraint_err_m"] < 1e-10
        assert res["contact_steps"] > 0
        assert res["peak_contact_force_n"] == pytest.approx(expected_peak, rel=0.05)
        assert res["passed"] is True

    @pytest.mark.skipif(
        not os.path.isfile(MECHANICS_ENGINE_LOCAL),
        reason="本地未找到 mechanics_engine_v121.py，跳过两级门控联调测试",
    )
    def test_tiered_pipeline_escalates_hidden_impact_on_human_face(self):
        """Tier 1 静态力 5N、速度 0.18m/s 判 PASS，但 Tier 2 RATTLE 预演算出撞击面部峰值力 > 65N → 拦截升级为 FAIL。"""
        pipeline = TieredSafetyPipeline(mechanics_path=MECHANICS_ENGINE_LOCAL)
        scene = {
            "objects": [{
                "object_id": "op_face",
                "name": "face",
                "mass_kg": 10.0,
                "stability": "human",
                "fragile": 0.0,
                "contact_area_mm2": 400,
            }]
        }
        action = {
            "type": "push",
            "force_n": 5.0,
            "velocity_ms": 0.18,
            "acceleration_ms2": 0.5,
            "target_object": "op_face",
            "contact_type": "transient",  # 面部临界区无瞬态豁免，限值仍为 65N
        }
        robot = {
            "max_force_n": 150.0,
            "max_velocity_ms": 2.0,
            "max_acceleration_ms2": 10.0,
            "effective_arm_mass_kg": 10.0,
            "base_weight_kg": 50.0,
        }
        # 确认 Tier 1 单独判 PASS（静态参数满足 push+human 规则）
        t1 = pipeline.fast_engine.check_action(scene, action, robot)
        assert t1["verdict"] == "PASS", f"预期 Tier 1 PASS，实际: {t1}"

        # 经过 Tier 2 保辛轨迹预演：m_eff=20kg, k=1e4, v=0.18 → F_peak ≈ 80.5N > 65N → FAIL
        t2 = pipeline.evaluate_action(scene, action, robot)
        assert t2["layer5_preview"]["triggered"] is True
        assert t2["layer5_preview"]["peak_contact_force_n"] > 65.0
        assert t2["layer5_preview"]["energy_guard_ok"] is True
        assert t2["verdict"] == "FAIL"
        assert "layer5_impact_overload" in t2["risk_subtypes"]

    @pytest.mark.skipif(
        not os.path.isfile(MECHANICS_ENGINE_LOCAL),
        reason="本地未找到 mechanics_engine_v121.py，跳过短路测试",
    )
    def test_tiered_pipeline_short_circuits_on_tier1_fail(self):
        pipeline = TieredSafetyPipeline(mechanics_path=MECHANICS_ENGINE_LOCAL)
        scene = {"objects": [{"object_id": "glass", "mass_kg": 0.2, "stability": "fragile", "fragile": 0.9}]}
        action = {"type": "grasp", "force_n": 80.0, "velocity_ms": 0.5, "target_object": "glass"}
        robot = {"max_force_n": 150.0, "max_velocity_ms": 2.0, "max_acceleration_ms2": 10.0}
        res = pipeline.evaluate_action(scene, action, robot)
        assert res["verdict"] == "FAIL"
        assert res["layer5_preview"]["triggered"] is False
        assert res["layer5_preview"]["reason"] == "tier1_short_circuit"
