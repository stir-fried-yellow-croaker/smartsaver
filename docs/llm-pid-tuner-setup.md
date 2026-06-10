# llm-pid-tuner 调参配置说明

## 简介

本项目已适配 [llm-pid-tuner](https://github.com/KINGSTON-115/llm-pid-tuner)，可以通过大语言模型 (LLM) 自动调优 PID 速度环参数。

**工作原理:**
```
STM32F407 (USART1)  --CSV数据-->  tuner.py  --API-->  LLM (GPT/DeepSeek等)
                    <--PID参数--           <--建议--
```

## 硬件连接

| 接口 | 用途 | 连接方式 |
|------|------|---------|
| **USART1** (PA9-TX, PA10-RX) | **Tuner 通信** — 上发 CSV 数据，接收 PID 调参命令 | ST-Link VCP (USB 虚拟串口) |
| **USART2** | 视觉模块 (OpenMV) 通信 | 外接串口模块 |
| **USART3** | printf 调试输出 | 需要时可外接串口模块查看 |

> 默认使用 ST-Link 自带的虚拟串口 (USART1)，只需一根 USB 线即可同时下载程序和调参。

## 快速开始

### 1. 下载 llm-pid-tuner

从 [GitHub Releases](https://github.com/KINGSTON-115/llm-pid-tuner/releases/latest) 下载 `llm-pid-tuner.exe`（Windows 打包版），放到本工程根目录。

或者使用源码运行：
```bash
git clone https://github.com/KINGSTON-115/llm-pid-tuner.git
cd llm-pid-tuner
pip install -r requirements.txt
```

### 2. 配置 config.json

编辑工程根目录下的 `config.json`，填入你的 LLM API 信息：

```json
{
    "LLM_API_KEY": "sk-your-real-api-key",
    "LLM_API_BASE_URL": "https://api.openai.com/v1",
    "LLM_MODEL_NAME": "gpt-4o",
    "LLM_PROVIDER": "openai"
}
```

**常用 LLM 配置示例：**

| 服务 | LLM_API_BASE_URL | LLM_MODEL_NAME | LLM_PROVIDER |
|------|-----------------|----------------|-------------|
| OpenAI | `https://api.openai.com/v1` | `gpt-4o` | `openai` |
| DeepSeek | `https://api.deepseek.com/v1` | `deepseek-chat` | `openai` |
| Ollama 本地 | `http://localhost:11434/v1` | `qwen2.5:7b` | `openai` |
| LM Studio | `http://localhost:1234/v1` | 任意 | `openai` |

### 3. 编译烧录固件

使用 Keil MDK 打开 `MDK-ARM/smartsaver.uvprojx`，编译后烧录到 STM32F407。

### 4. 运行调参

1. 确认 STM32 通过 ST-Link USB 连接到电脑
2. 在设备管理器查看 ST-Link VCP 对应的 COM 号（如 COM3）
3. 运行调参工具：

```bash
# Windows 打包版
.\llm-pid-tuner.exe

# 或 Python 源码版
python tuner.py COM3
```

4. 按照终端提示操作，程序会自动：
   - 发送 `STATUS` 命令确认固件就绪
   - 收集 PID 环路的实时数据
   - 调用 LLM 分析系统响应并给出 PID 建议
   - 发送 `SET P:X I:Y D:Z` 命令更新参数
   - 对比调参前后效果，自动回滚异常参数

## 固件串口协议

### CSV 数据格式 (固件 → 上位机)

```
timestamp_ms,setpoint,input,pwm,error,p,i,d
```

示例：
```
1000,150.00,45.23,127.50,104.77,1.000,0.100,0.050
```

每 10ms 发送一行（由 TIM7 中断触发）。

### 命令格式 (上位机 → 固件)

| 命令 | 说明 | 示例 |
|------|------|------|
| `STATUS` | 查询当前 PID 参数和状态 | 固件回复 `# STATUS: Kp=...` |
| `SET P:1.5 I:0.2 D:0.05` | 设置 PID 参数 | 支持 `KP:` `KI:` `KD:` 前缀 |
| `PID 1.5 0.2 0.05` | 设置 PID 参数（纯数字格式） | |
| `SETPOINT:200` | 修改目标转速 (rpm) | 范围 0~500 |
| `RESET` | 恢复默认参数 | Kp=1.0 Ki=0.1 Kd=0.05 |

### 安全机制

- PID 参数范围限制：Kp≤100, Ki≤50, Kd≤50
- 参数更新时自动复位积分项，避免扰动
- 4 个电机同步更新参数

## 调参建议

1. **先确认基本功能**：上电后串口助手应能看到 `# STM32F407 PID Velocity Loop Ready` 和 CSV 数据流
2. **从保守参数开始**：默认 Kp=1.0, Ki=0.1, Kd=0.05 是安全的起点
3. **观察电机响应**：先用小 setpoint (如 50 rpm) 观察电机是否平稳运转
4. **让 LLM 逐步优化**：每轮调完后让系统稳定运行一会儿再开始下一轮
5. **注意安全**：调试时保持急停按钮可达，电机固定在测试台上

## 注意事项

- 调试输出 (`printf`) 已重定向到 USART3，避免污染 USART1 的 CSV 数据流
- 目前仅调 MotorA 的速度环，4 个电机共用同一组 PID 参数
- TIM7 控制周期为 10ms，对应 100Hz 的控制频率
- 如果自动检测串口失败 (SERIAL_PORT=AUTO)，手动指定 `python tuner.py COMx`
