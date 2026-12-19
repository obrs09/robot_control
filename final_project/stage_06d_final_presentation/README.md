# 阶段 6D：最终演示、实验结果与项目报告

本阶段整理已有实现和可追溯的实验记录，不改变阶段 2–6C 的控制算法。
英文 LaTeX 报告用于项目审阅；中文演示说明用于准备讲解。所有验证默认在后台运行。

## 文件入口

- [最终英文报告 PDF](output/Mobile_Lighting_Robot_Final_Report.pdf)：10 页，含 6 幅图、文内引用、4 项参考文献和实验结果。
- [可独立编译的 LaTeX 源码 ZIP](output/Mobile_Lighting_Robot_LaTeX.zip)：解压后以 `main.tex` 为主文件；也可上传 Overleaf，选择 pdfLaTeX。
- [中文演示流程和讲稿](demo/DEMO_GUIDE.md)：约 8 分钟，包含可执行命令、预期现象与结果解释。
- [正式精度对照 CSV](output/tracking_comparison.csv)、[导航场景 CSV](output/scenario_results.csv)、[完整结果 JSON](output/results.json)。
- [证据索引与 SHA-256](output/evidence_manifest.json)：指向各阶段保留的原始记录。

## 按职责分模块

| 目录 / 文件 | 内容 |
|---|---|
| `report/main.tex` | 报告主文件和排版 |
| `report/sections/` | 10 个独立正文模块：概述、架构、视觉、导航、照明/跟踪、实验、结果、曲线、限制/演示、复现 |
| `report/references.bib` | 参考文献 |
| `report/generated/` | 从实验记录生成的数字和表格 |
| `report/figures/` | 矢量 PDF 插图和 PNG 预览 |
| `demo/` | 中文演示流程 |
| `scripts/demo.sh` | 复用 6C 的普通后台会话和控制接口 |
| `scripts/rehearse.sh` | 三章节独立后台复演 |
| `scripts/build_report.sh` | 核算数据、生成插图并编译 PDF |
| `tools/export_evidence.py` | 审计既有数据，重新计算 6C RMS，生成结果表和文件摘要 |
| `tools/make_figures.py` | 系统/机器人/流程图和实验曲线，无窗口绘图 |
| `tools/summarize_rehearsal.py` | 新的 6D 复演汇总，与正式对照分开 |
| `tools/validate_artifacts.py` | 校验数据摘要、脚本、PDF 文本/引用和源码压缩包 |

## 后台运行

在 WSL 的 **Ubuntu 22.04** 执行：

```bash
cd /mnt/e/e/7730/final_project/stage_06d_final_presentation
bash scripts/rehearse.sh
```

依次运行原地升降、绕障并升降、输入中断/恢复与急停复位三个章节。每章启动新的 `gui:=false rviz:=false` 仿真，使用隔离 ROS 域 166，结束清理自己的进程。每次默认建立新目录，历史记录不会被覆盖；请勿同时启动两次复演。

普通手动会话仍可后台运行：

```bash
bash scripts/demo.sh start
bash scripts/demo.sh status
# 等待相机、雷达和控制器准备完成后
bash scripts/demo.sh point --right 0.15 --up 0.10
bash scripts/demo.sh mast --lift 0.25 --duration 4 --keep-aim
bash scripts/demo.sh stop
```

普通会话沿用 6C 的 ROS 域 64；详细的移动时升降步骤见中文演示流程，包含必要的 `--no-wait` 用法。

## 实验结论与边界

| 证据批次 | 结果 | 含义 |
|---|---|---|
| 6A，12 场景各 3 次 | 36/36 通过 | 21 次到达目标，15 次按预期停车；不是 36 次全部绕行成功 |
| 6B，照明功能验收 | 96/96 检查 | 偏移点、几何光束、运动和丢失恢复 |
| 6C，正式对照 | 9/9 试验，373/373 检查 | 两模式、两运动场景、各两次，再加一次保护试验 |
| 6D，本次新复演 | 3/3 章节，123/123 检查 | 当前优化模式的演示流程，没有合并进正式对照 |

正式对照中，移动绕障并升降的 RMS 从 **11.05 cm → 1.45 cm**，降低 **86.85%**；原地升降从 **2.62 cm → 0.40 cm**，降低 **84.80%**。RMS 是每种模式两次运行的 RMS 均值，按仿真时间加权；峰值分别由 21.80 → 8.17 cm、4.03 → 0.72 cm。

本次 6D 复演的移动 RMS 为 1.476 cm，原地升降 RMS 为 0.365 cm，定位输入中断至停车约 0.394 s。三个章节都未启动查看器，且已清理测试进程。另验证了新 `demo.sh` 入口的启动、照明点设置、升降、状态查询和停止。

报告明确披露单面固定标签、有限角度、两次重复、闭环路径差异、几何光束、lift 仿真速度峰值，以及尚未完成硬件选型/标定/实物测试。软件使用实际配置的 **Navfn A* + Regulated Pure Pursuit**，不是提案中的 DWA 或 TEB。

## 重新生成报告

当前 WSL 已安装 pdfLaTeX、BibTeX、latexmk 和 Poppler。使用系统 Python，避免用户目录里的 NumPy 环境影响 ROS：

```bash
bash scripts/build_report.sh
/usr/bin/python3 -s tools/validate_artifacts.py --package
```

这会重新读取固定的正式验收批次、生成图表、编译 PDF 并更新 ZIP；不会重新运行完整 6A/6C 实验。报告快照解压后仅需 LaTeX，不需要 ROS 或 Python：

```bash
latexmk -pdf main.tex
```

本次后台复演见 [summary.json](artifacts/rehearsal-final/summary.json)，文档与数据检查见 [artifact_validation.json](artifacts/artifact_validation.json)。页面检查记录在 `artifacts/visual_review.json`；独立解压编译记录在 `artifacts/source_archive_check.json`。
