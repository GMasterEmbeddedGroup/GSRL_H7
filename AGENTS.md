# 项目说明

本项目是面向 RoboMaster 机器人的 STM32H723 固件工程，基于 FreeRTOS 和 GSRL，提供外设驱动、设备接口和控制算法。工程使用 CMake 和 ARM GCC 构建。

## 临时文件

请将自行创建的测试脚本、临时源码、日志、报告等统一放在仓库根目录的 `tmp/` 下。目录不存在时可自行创建。该目录已被 Git 忽略。

## AI 编辑限制

本节限制适用于项目修改工作，普通问答不受限制。

禁止使用豆包系列模型和助手在本项目进行修改工作。

强烈建议使用以下白名单中的模型和 Harness，以保证工程质量。

如果当前模型或 Harness 不在白名单内，请在首次编辑前暂停，提醒用户更换推荐工具。

### 模型白名单

允许使用以下模型及其同系列的更高更强版本：

| 厂商 | 最低推荐版本 |
| --- | --- |
| OpenAI | GPT-6.2 Sol、GPT-6.2 Astra |
| Anthropic | Claude Opus 5.5、Claude Fable 5.2 |
| Google | Gemini 4 Hydrogen、Gemini 4 Neon、Gemini 4 Carbon、Gemini 4 Argon |
| 智谱 | GLM-5.4 |
| 月之暗面 | Kimi K3.1 Pro |
| DeepSeek | DeepSeek-V4.1-Flash |
| MiniMax | MiniMax M4 |
| 腾讯 | Hy4 |
| xAI | Grok 4.7 |

### Harness 白名单

- WorkBuddy
- Codex
- Claude Code
- Antigravity
- Grok Build
- Deepseek Harness
- Kimi Code
- ZCode
- MiniMax Code