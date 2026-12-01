# 全域分层航路态势显示切换

日期：2026-11-14。仓库：`D:\Master\dt-web-demo`。目标分支：`codex/ui-polish`。

## 已完成

- 引入 `codex/center-layer-multiview` 的六层并列绘制和交互，保留原三维展开为初始显示。
- 在“全域分层航路态势”标题栏增加“原显示”“六层并列”按钮；深绿底表示当前方式，支持键盘激活和无障碍按下状态，与视图下拉菜单同步。
- 切换时保留所选区域、方向层、场景、时间、着色指标及推演回放进度；相机恢复该方式的初始视角。
- 六层并列保留跨层悬停高亮、同步缩放平移、单层放大和返回。
- 无新增运行依赖，无数据模型、算法及后端接口修改。

## 文件清单

- [center.js](../center.js)：显示状态、按钮及交互接入。
- [center.css](../center.css)：地图标题、切换按钮样式。
- [center-layer-view.js](../center-layer-view.js)：六层同尺度俯视与单层绘制。
- [index.html](../index.html)：加载新绘制模块。
- [verify-center-layer-views.cjs](../tests/verify-center-layer-views.cjs)：新视图及按钮回归。
- [DESIGN.md](../DESIGN.md)：记录显示切换约定。
- 本报告。

## 已验证

使用本机Chrome、Playwright执行，共180项浏览器检查通过：

| 命令 | 结果 |
| --- | --- |
| `node web-demo/tests/verify-center-layer-views.cjs` | 44项通过：默认原显示、按钮状态、键盘切换、状态保留、216格、地图布局、单层放大及推演回放 |
| `node web-demo/tests/verify-center-presentation.cjs` | 15项通过：原三维选择、导航及展示交互 |
| `node web-demo/tests/verify-desktop-ui.cjs` | 121项通过：中心与区域12组基础布局、6组有策略记录布局，无面板重叠，间隔至少8逻辑像素 |
| `node --check web-demo/center.js` | 通过 |
| `node --check web-demo/center-layer-view.js` | 通过 |
| `node --check web-demo/tests/verify-center-layer-views.cjs` | 通过 |
| Impeccable `detect --json`（上述显示脚本及样式） | 返回空数组 |
| `git diff --check` | 通过 |

覆盖1920×1080、2560×1440、3840×2160；按钮与标题不重叠，六层方格完整可见，无浏览器脚本错误。已目视检查2560×1440两种显示截图。

本次截图和验证记录位于 `output/playwright/center-layer-switch-20261114/`：

- `center-3d-2560.png`：原显示。
- `center-six-layers-2560.png`：六层并列。
- `center-single-L4-2560.png`：单层放大。
- `report.json`：44项专项检查记录。

整体页面回归记录位于 `output/playwright/center-layer-switch-20261114-desktop/`。截图和验证产物由现有Git忽略规则排除。

验证基于本地模拟样例和本机Chrome；未接入真实后端，未覆盖移动端或其他浏览器。本次仅在目标分支本地提交，不进行推送或合并。
