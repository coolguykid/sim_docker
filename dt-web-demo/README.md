# 低空数字孪生 Web Demo

中心 DT 与区域 DT 的前端演示代码，支持桌面交互和 16:9 评审展示。

## 依赖

- 浏览器：新版 Chrome 或 Edge，支持 Canvas、Web Worker。
- 启动服务：Python 3（仅使用内置模块，无需安装 Python 包），或自行提供静态 HTTP 服务。
- 页面由 HTML、CSS 和原生 JavaScript 构成，无需 npm install、构建、数据库或后端服务，也不依赖外部 CDN。
- Node.js、Playwright 仅用于开发测试，运行页面不需要。

## 本地运行

在准备存放代码的目录中执行：

```powershell
git clone https://github.com/Linkaigithub/dt-web-demo.git
cd dt-web-demo
python -m http.server 8767 --bind 127.0.0.1 --directory web-demo
```

浏览器打开 **http://127.0.0.1:8767/**。按 `Ctrl+C` 停止服务。若端口被占用，将命令和访问地址中的 `8767` 同时替换。

请通过 HTTP 服务访问，以确保 Web Worker 正常加载；不推荐直接双击 HTML。服务只监听本机。如使用其他静态服务，将网站根目录指向 `web-demo/`，并保留全部脚本的相对路径。

## 如何使用

1. 默认进入中心 DT，可选择场景、区域和方向层，查看态势、历史曲线和策略对比。
2. 点击“查看区域”进入区域 DT；可旋转、缩放场景，点击对象或搜索 ID 查看详情。
3. 点击“切换到16:9全览”进入评审视图；全览中的“查看区域”和“查看中心”保持 16:9 模式。按 `Esc` 返回详情视图；图表放大时先退出图表放大。
4. 选择推演时域和策略，点击“从当前全域推演”或“从当前区域推演”，生成策略记录；使用时间轴播放或回看。

面向电脑端；目标显示分辨率为 1920×1080、2560×1440、3840×2160。首次进入历史对比时会在后台计算数据。

## 后端接入说明

当前为离线模拟演示：数值、需求、个体轨迹及推演结果均在浏览器生成，尚未调用真实后端接口。历史观测使用模拟替代值，页面结果不代表实际运行或算法验收结论。

- 页面入口：`web-demo/index.html`。
- 中心：`center.js` / `center.css`；模型和推演：`center-model.js`、`center-projection.js`。
- 区域：`regional.js` / `regional.css`；推演：`branch-simulation.js`、`region-projection.js`。
- 历史计算：`center-history*.js`、`region-history*.js`；评价：`region-evaluation.js`。
- 数据口径及接入参考：[区域 DT 评估与数据对接](web-demo/docs/区域DT评估与数据对接.md)。该文档是设计参考，实际接口需双方另行约定。

接入时需对齐区域/设施 ID、拓扑、时间戳、指标单位和缺失值语义，并替换对应的模拟数据入口。

## 协作说明

### 分工与分支

- `main` 保持可运行，作为双方共同的前端基线；每项任务从最新 `main` 创建独立分支，通过 PR 审查后合并，不直接向 `main` 提交。
- 前端负责人负责布局、样式、交互和图表显示；数据接入负责人负责接口请求、字段映射、历史数据及实时订阅；算法和指标口径由后端负责人提供并确认。
- 双方避免同时改动同一界面文件；接入逻辑尽量放在独立适配模块，必要的页面调用点通过 PR 协商。

以数据接入为例，在仓库根目录执行：

```powershell
git fetch origin
git switch main
git pull --ff-only origin main
git switch -c codex/region-data-integration
```

前端优化同样从最新 `main` 建分支，使用独立任务名称。工作区有未提交修改时先妥善保存，避免切换分支时混入其他任务。

### 数据接入约定

1. 先约定区域/设施 ID、拓扑坐标与单位、时间戳与时区、指标单位、缺失值与零值，以及策略/运行 ID；明确区分历史观测、历史 DT 推演和未来预测。
2. 保留可独立运行的离线演示模式；真实接口缺少数据时明确显示暂无数据，不静默混用模拟值。切换区域时关闭旧订阅，并处理断线与重新连接。
3. 建议分批提交 PR：拓扑与当前状态 → 历史/推演/预测曲线 → 实时订阅与策略结果，逐步验证字段映射和界面表现。

旧分支 `feat/region-dt-docker-frontend` 的接入改动曾合并后撤销，仅作为迁移参考。请从最新 `main` 新建分支迁移，不直接重新合并旧分支，也不要用旧版 `regional.js` 或 `index.html` 覆盖当前文件。需要复用适配模块时，可在新分支中按需取回：

```powershell
git restore --source=origin/feat/region-dt-docker-frontend -- web-demo/region-db-topology.js web-demo/region-simulation-results.js
```

取回后仍需按当前界面接入并验证；迁移完成前保留旧分支作为参考。

### 提交、审查与合并

修改完成后，只暂存本次任务的明确文件。例如仅修改区域界面时：

```powershell
git add web-demo/regional.js
git commit -m "feat: 接入区域DT数据"
git push -u origin codex/region-data-integration
gh pr create --base main --head codex/region-data-integration --title "feat: 接入区域DT数据" --body "说明接入范围、接口约定和验证结果"
```

按实际修改调整文件清单和提交说明。`push` 只上传分支；PR 用于对比和审查，合并后改动才进入 `main`。

- 如果 `main` 在开发期间更新，在自己的任务分支执行 `git fetch origin`、`git merge origin/main`，解决冲突并重新验证，再推送。冲突处理需保留双方的界面与接入改动。
- PR 写清变更范围、数据来源、已执行验证和未验证项。数据接入负责人核对数据正确性，前端负责人检查显示效果，审查通过后再合并。
- 涉及逻辑时运行对应模型测试；涉及界面时检查中心/区域 DT 的桌面交互、16:9 相互跳转、选择、图表与回放，并在 1920×1080、2560×1440、3840×2160 检查重叠、裁切和间距。
- 当前未配置 GitHub CI；本地测试结果需在 PR 中注明，不能以没有检查项视为验证通过。
- 合并后双方执行 `git switch main`、`git pull --ff-only origin main` 更新本地基线，再开始下一项任务；确认任务已合并后清理对应分支。

## 目录与测试

```text
web-demo/
  index.html       页面入口
  *.js / *.css     界面、模型、推演和后台计算
  docs/            设计、指标口径和历次验证记录
  tests/           模型与浏览器测试
  review/          历史截图
```

安装 Node.js 后，可在仓库根目录运行无第三方依赖的模型测试：

```powershell
node web-demo/tests/verify-branches.cjs
node web-demo/tests/verify-center-projection.cjs
```

浏览器测试另需 Playwright 和匹配的浏览器；部分历史回归还依赖原项目的基线或备份目录，不能作为独立仓库开箱即用的测试。`web-demo/serve-review.cjs` 是原项目双版本对照工具，不作为本仓库的推荐启动方式。`web-demo/README.md` 及 `docs/` 含历次记录；本仓库依赖与启动以本页为准。

## 版本来源

首次导出于 2026-11-06，来源为原项目 `main` 的 `b6d1dee5f1b76c605f775fd7f9143a3645b24bba`，仅包含该提交的 `web-demo/` 内容，以及本仓库新增的 README 和忽略规则；不包含原项目 Git 历史或未提交修改。

本仓库与原项目独立，后续更新需要显式同步。