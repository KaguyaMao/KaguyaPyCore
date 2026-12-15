---
name: project-code-reuse
description: Find and reuse project infrastructure when implementing or refactoring features. Use when adding or extending methods, classes, services, or APIs in SuperbWarfare or KaguyaPyCore.
---

# 复用项目基建

1. 从功能的正常入口查找实现、调用方和相关测试。搜索同一职责及相近术语，先核对已有类型、工具、服务、生命周期入口和测试夹具。跨 SuperbWarfare 和 KaguyaPyCore 的功能同时检查两边的职责。
2. 根据合同选择复用位置。直接使用满足语义的实现。有明确新增需求且职责相同时，在现有入口扩展，检查原调用方依赖的行为。物理路径同时核对单位、精度、线程归属、所有权、回滚和校验。
3. 新增方法和类时，按真实调用需求定义输入、输出、适用范围和扩展点。把共用机制放在负责它的模块，把车型配置、策略和场景参数留给调用方。公共 API 和抽象的范围由当前调用及明确的后续需求决定。
4. 改动现有入口时验证正常路径、原调用方及相关回归。跨模块或改变行为的复用在实施记录中说明沿用了哪个入口及新增契约，以便后续调用方沿同一路径扩展。
