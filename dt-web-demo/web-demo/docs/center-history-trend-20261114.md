# 中心DT历史曲线与暂定指标修改报告

日期：2026-11-14。仓库：`D:\Master\dt-web-demo`。分支：`codex/ui-polish`。

## 完成范围

- “历史观测与当前推演对比”和“策略有效性”各六项性能指标名称后均添加“（待定）”，共12处。单位另起一行，保留放大按钮、完整名称提示和无障碍描述；空记录和有记录状态均适用。
- “历史态势与预测”增加蓝色实线历史DT推演曲线，绿色实线保留历史运行，未来预测统一为紫色虚线，与区域DT的颜色含义一致。新增图下图例，不恢复此前删除的评审图内说明。
- 数量、均速、流量和密度全部支持历史DT曲线，并跟随区域、方向层、场景、时域与源时刻更新。取消未来预测只隐藏未来曲线。
- 蓝线从可见历史窗口起点或此前5分钟边界的快照运行现有中心基线模拟器，按5秒采样，裁剪到历史窗口和当前源时刻。它是本地模拟推演，不是连接后端得到的真实数据；不使用未来观测拟合。
- 独立Worker进行增量计算；失败时按时间片降级。最多缓存两组，淘汰时取消计算，避免旧区域结果覆盖当前图。
- 手动策略推演仍使用原数据和模型；历史曲线保留在源时刻之前，未来曲线显示当前方案。原MAE/RMSE继续采用原固定提前量口径，不用于评价新增蓝线。

## 架构与变更文件

无需新增运行依赖、后端接口或算法；`center-projection.js`仅增加复用现有基线runner的紧凑采样入口。

- [center-projection.js](../center-projection.js)：新增区域及各层历史指标采样入口，保留现有模型计算。
- [center-trend-worker.js](../center-trend-worker.js)：后台增量计算，返回紧凑指标。
- [center-trend-ui.js](../center-trend-ui.js)：两组缓存、异步更新、降级计算及历史裁剪。
- [center.js](../center.js)：三曲线绘制、图例、当前选择及状态接入。
- [center.css](../center.css)：暂定指标、独立单位行与曲线图例样式。
- [center-projection-ui.js](../center-projection-ui.js)、[center-history-ui.js](../center-history-ui.js)：共用指标标题与可访问名称。
- [index.html](../index.html)：加载历史曲线模块。
- [verify-center-trend.cjs](../tests/verify-center-trend.cjs)：新增模型等价性、浏览器、布局及降级测试。
- [verify-center-projection-ui.cjs](../tests/verify-center-projection-ui.cjs)：空图断言兼容新增指标标记，保留原语义检查。
- [verify-review-details.cjs](../tests/verify-review-details.cjs)：桌面说明改为检查新增图下图例和起报线。
- [verify-center-layer-views.cjs](../tests/verify-center-layer-views.cjs)：窗口尺寸改变后等待一帧并重绘再执行坐标命中，修复异步重绘时序问题。
- [DESIGN.md](../DESIGN.md)及本报告。

## 已验证

本机Chrome与已有Playwright，实际运行：

| 命令 | 结果与证据 |
| --- | --- |
| `node web-demo/tests/verify-center-trend.cjs` | 32项通过：独立基线帧逐值比对、缺失/零值、各指标各层、蓝线实际绘制、图例、0/60分钟、手动推演、Worker构造/运行失败降级、暂定标签及放大标题 |
| `node web-demo/tests/verify-center-history-ui.cjs` | 8项通过：RMSE计算、策略/窗口、回退与缓存、布局、降级 |
| `node web-demo/tests/verify-center-history.cjs` | 通过：历史四组模拟、精确模型等价、累计RMSE和缺失样本 |
| `node web-demo/tests/verify-center-projection.cjs` | 10项模型检查通过 |
| `node web-demo/tests/verify-center-projection-ui.cjs` | 15项通过：真实策略记录、回放、数据不变、单位/图例与导航 |
| `node web-demo/tests/verify-desktop-ui.cjs` | 121项通过：中心及区域12组基础布局和6组有记录布局，无面板重叠 |
| `node web-demo/tests/verify-review-details.cjs` | 34项通过：中心/区域细节、曲线及约束图例 |
| `node web-demo/tests/verify-center-layer-views.cjs` | 44项通过：原显示与六层并列切换、选择、悬停、放大及真实回放 |
| `node --check`（所有新增或改动JS/CJS文件） | 语法检查通过 |
| Impeccable `detect --json`（5个界面脚本/样式） | 空数组，无检测项 |
| `git diff --check` | 通过 |

覆盖1920×1080、2560×1440、3840×2160。12个“（待定）”标记、单位及放大按钮均保持在各自图标题范围内。中心和区域主要卡片至少8逻辑像素间距，未发现重叠；浏览器回归无脚本错误。已目视检查2560×1440中心空策略及有记录截图。

截图与专项JSON记录：`output/playwright/center-history-trend-20261114/`，包含 `center-history-empty-2560.png` 与 `center-history-recorded-2560.png`。整页回归、细节回归及六层回归记录分别在同名前缀的 `-desktop/`、`-details/`、`-layers/` 目录。`output/`由Git忽略。

## 既有测试失败与验证边界

`node web-demo/tests/verify-center.cjs` 的前7项模型检查通过，随后在第23行旧UI断言失败：要求 `#cdHeat td button` 有216个，实际为0。该热力图此前已删除；提交前的HEAD也保留相同旧断言，故本次不修复整份过时脚本。现有拓扑与选择使用新 `verify-center-layer-views.cjs`、布局及手动推演脚本检查并通过。不得将此旧测试描述为通过。

本次没有真实后端数据，未验证移动端或其他浏览器。代码仅本地提交，不推送、不合并。
