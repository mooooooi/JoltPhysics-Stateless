# Jolt Stateless / ECS 原生层改造 TODO

本清单只覆盖仓库内的**原生模拟与 ECS 外部状态接口**。快照的存储、复制、版本管理与回滚调度由接入方 ECS 实现，不在 Jolt 实现另一套快照系统。设计与限制见 [Docs/ECSIntegration.md](Docs/ECSIntegration.md)。

- [x] 从 `PhysicsSystem::SaveState/RestoreState` 盘点真实持久状态：刚体、软体、接触缓存、约束、全局参数和上一帧 `dt`。
- [x] 提供 ECS 持有的 `PhysicsWorldState`，将 Body/Contact/Constraint 的持久数据与 `PhysicsSystem` 的锁、宽相、求解工作区分离；默认构造路径保持兼容。
- [x] 提供可选 `BodyStorage`，支持 ECS 稳定地址分配刚体/软体；每帧模拟直接读写外部状态，不做导入/导出。
- [x] 在求解器重绑及 ECS 批量恢复后重建宽相、活跃表等派生状态，不丢弃接触 warm-start 和约束冲量。
- [x] 添加重绑、不同 `dt` 重播、派生状态重建、ID 复用和刚体/软体生命周期测试；通过原有完整单测及单/双精度、Debug/Release 专项构建验证。
- [x] 写明 ECS 的对象生命周期、快照接入条件及当前限制，避免将不可拷贝的 C++ 状态误用作 POD 快照。

**接入工程仍需处理（不在本仓库任务内）：** 为具体 ECS 的非平凡组件提供快照/回滚策略，维护 entity↔BodyID/约束映射和 Shape 生命周期；CharacterVirtual、车辆等引擎外状态单独接入；按项目平台和真实场景进行性能、跨平台确定性验证。本改造不声称这些接入工作已完成，也不提供一个可 `memcpy` 的通用 ECS 快照。
