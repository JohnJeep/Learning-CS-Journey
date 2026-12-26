---
trigger: model_decision
description: Persist decisions to GLOSSARY.md and docs/adr/ after a /grill-me interview finishes.
---

# /grill-me 结论落盘规范

当用户在代码仓库内通过 `/grill-me` 完成方案访谈并确认结论后：

1. 读取 `.agents/skills/domain-modeling/SKILL.md`，遵循其目录结构与懒创建原则（`GLOSSARY.md` / `GLOSSARY-MAP.md` 与 `docs/adr/NNNN-<slug>.md`）。
2. 筛选值得长期沉淀的内容：仅保留新增或修订的领域术语、核心架构决策及其取舍理由；琐碎实现细节不落盘。
3. 先向用户展示待落盘清单（目标文件路径与条目摘要），经确认后写入；若用户发起 `/grill-me` 时已明确要求问完直接落盘，则收敛后直接写入并汇报变更路径。
