# 更新日志

所有重要的版本更新都会记录在这个文件中。

格式基于 [Keep a Changelog](https://keepachangelog.com/zh-CN/1.1.0/)，
版本号遵循 [语义化版本](https://semver.org/lang/zh-CN/)。

## [4.5.0] - 2026-12-30

### 新增（合入线 A v5.1.0 五项力学修正 + 动载闭环）
- **P0-1 功率语义修正**：`safety_zone` 新增 `power_w = F·v` (W) 字段，区分瞬时功率与过程能量
- **P1-3 倾覆稳定性校验（几何置信度分级）**：计算 `SF = M_stable / M_overturn`；显式声明 `base_width_m` + `force_application_height_m` 时 `SF < 1.0` 硬 FAIL、`SF < 1.3` 扣分；未显式声明时以推断值完整输出 `param_check.mechanics.overturn` 与 `param_check.advisories`，不产生假阳性拦停
- **P1-4 竖直力耦合摩擦 + `payload·a` 动载反作用**：`normal_force = base_weight·g - force_vertical`（`< 0` 判机器人腾空硬 FAIL），移动底盘水平反作用力计入 `F + m·a`，同步校验物体加速度惯性动载 `m·a`
- **P1-5 Hertz 接触面积模型（显式 opt-in）**：`compute_contact_area` 支持 `model="hertz"`（`A ∝ F^(2/3)`），默认保持 `linear` 向后兼容
- **P2-6 过程能量校验**：规则表配置 `energy_max` 时自动校验 `work = F·|d|` 或 `P·t`
- **Layer 5 已接触态前向预演**：`mechanics_preview.py` 新增 `preview_active_contact`（Strang 对称指数阻尼 + `q̇ = dF/dt / k`），在 RH20T 真机轨迹上验证峰值力预测精度并消除跟随运动假阳性

## [4.4.0] - 2026-12-30

### 修复
- **JSON 模式冲量校验修复**：`check_action` 补齐 `props["mass_kg"]` 写入与非负有限值校验，修复 JSON 模式下冲量安全校验因 `mass_kg` 恒为 0 而失效的硬伤；同步修正 `check_action_target` 优先读取 `obj_props["mass_kg"]`
- **加速度约束接入判定**：`check_action` 透传 `acceleration_ms2`，`check_command` 同步支持 `acceleration` / `acceleration_ms2`；基于机器人 `max_accel` 与 `STABILITY_CONSTRAINTS × ACTION_PROFILES` 物体稳定性包络执行硬/软判定，并接入 `limits.accel_limit`、`risk_subtypes (accel_exceed)`、`over_ratio`、`recommended_params_v2`
- **ISO/TS 15066 Table A.2 / ISO 10218-2:2025 Annex M 对齐**：修正原准静态/瞬态力限值错位与数值偏差，补全 12 个标准身体区域及头/面临界区无瞬态豁免规则；补全中英文身体部位映射与大小写/分隔符/`human_` 前缀归一化；支持 `contact_type`（`quasi_static` / `transient`）透传与 JSON 模式 `body_region`/`name` 部位识别
- **打包元数据统一**：`pyproject.toml`、`setup.py`、`src/safety_engine.py`、`README.md`、`README.en.md` 版本号统一至 `4.4.0`，修复旧 `rotor-dynamics/safety-engine` 链接至 `Rotor-Safety-Engine/safety-engine`，补齐 `pyproject.toml` `py-modules` 配置

### 新增
- 可选 Layer 5 保辛力学轨迹预演扩展模块 `src/mechanics_preview.py`（默认零依赖，可插拔接入 `mechanics_engine_v121` 的 RATTLE + `energy_guard` + `constraint_tolerance="auto"` 做动作前轨迹预演）

## [4.3.0] - 2026-08-11

### 新增
- 全面的 typing 类型注解覆盖
- 外部 JSON 配置加载支持（`from_config`）
- 输入参数校验（NaN / 范围 / 类型检查）
- 公共结果构建逻辑抽取（`_build_result`）

### 修复
- 修复 `ROBOT_CAPABILITIES` 中文机器人条目 `base_weight_kg` 结构错误（之前被误放到 dict 外层成为顶层 key，导致反作用力计算只能用默认值 20.0）
- 移除 6 处重复的 `@staticmethod` 装饰器（`resolve_action`、`get_robot_cap`、`check_impossible`、`compute_safety_zone`、`recommend_params`、`map_risk_level_7`）
- 移除源码文件内嵌的 ~488 行测试代码，测试逻辑统一收敛至 `tests/test_engine.py`
- 修复 `tests/test_engine.py` 无条件 `import pytest` 导致无法直接 `python tests/test_engine.py` 运行的问题（改为条件导入）

### 变更
- 源码文件从 3021 行精简至 2533 行

## [4.2.3] - 2026-08-05

### 新增
- `over_ratio` 超标倍率字段，表示FAIL样本最严维度的实际值与限值之比
- 边界PASS样本 `retreat_params` 安全回退参数推荐

### 优化
- FAIL样本参数推荐升级为 v2 版本，智能推荐更精准的安全参数
- 语义合理性分数 `semantic_plausibility_score` 透传到最终输出
- margin分级规则细化，七级风险边界更合理

### 修复
- 若干边界场景判定精度修复

## [4.2.0] - 2026-07-28

### 新增
- 动态接触面积计算：软质物体受力后接触面积增大，压强更贴近真实物理
- 冲量安全校验：移动类动作增加质量×速度约束，高速移重物自动收紧
- 反作用力约束：牛顿第三定律校验，机器人本体稳定性自动评估
- 七级风险分级（L0~L6），更精细的风险程度划分
- 风险子类型标签（risk_subtypes）

### 性能
- JSON模式平均延迟从 ~20μs 优化到 ~15μs

## [4.1.0] - 2026-07-20

### 新增
- JSON 参数模式（check_action），生产环境零解析开销
- FAV 三维动作分类器（Force-Action-Velocity）
- 干扰等级评估模块

### 优化
- 11项评估改进与性能优化
- 测试覆盖扩展到 240+ 场景

## [4.0.0] - 2026-07-15

### 新增
- 首个公开发布版本
- 四层安全架构：语义解析 → 安全适配 → 动作分类 → 综合决策
- 35+ 中文动词支持
- 7种物体类型
- ISO 10218 / ISO/TS 15066 设计对齐
- 自然语言 + JSON 双输入模式
