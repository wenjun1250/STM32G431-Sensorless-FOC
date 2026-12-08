# FOC-G431 实操笔记（强拖对齐、自动辨识与全链路调试经验）

> **硬件平台**：STM32G431RBT6（170 MHz + 硬件 FPU + 硬件 CORDIC） / 浩盛单路电机开发板 V2.0（4×EG2104 半桥驱动）  
> **测试电机**：4006 KV380（实测表 KV360，12N14P = **7 极对**，线电阻 `170 mΩ` / 相电阻约 `0.085 Ω`，电感 `80 µH`）  
> **传感器与调试**：KTH7823 磁编码器（CN2 增量 AB 模式，`1024 PPR × 4 = 4096 CPR`）+ VOFA+ `JustFloat`（USART1，`1,152,000 bps`）

---

## 一、强拖对齐与自动极性/零偏辨识设计（核心重点）

### 1. 底层物理原理：为什么开环要人工推角度，而校准必须用 `Ud`？

很多初学者容易混淆“开环电压 FOC”、“强拖零点对齐”与“有感电压 FOC”，对照逆 Park 变换公式可以一眼看透：

$$U_\alpha = U_d \cos\theta - U_q \sin\theta, \qquad U_\beta = U_d \sin\theta + U_q \cos\theta$$

| 运行模式 | 传入逆 Park 的角度 $\theta$ | 给定电压 $(U_d, U_q)$ | 物理效果 |
| :--- | :--- | :--- | :--- |
| **强拖零点锁定** | 固定 $\theta_{\text{cmd}} = 0$ | $U_d > 0,\ U_q = 0$ | 定子磁场静止指向 $0^\circ$（d 轴），把转子 N 极死死吸在 $0^\circ$ 电角度位置 |
| **开环电压强拖** | 软件人工匀速递增 $\theta_{\text{cmd}}$ | $U_d > 0$（或 $U_q > 0$） | 类似步进电机，定子磁场自己画圈硬拖着转子转；光给 $U_q$ 而 $\theta$ 不变，转子只会卡死在 $90^\circ$ |
| **有感电压 FOC** | 编码器实时电角度 $\theta_e$ | $U_d = 0,\ U_q \neq 0$ | **“驴追胡萝卜”**：定子磁场始终超前转子 $+90^\circ$（$U_q > 0$ 正转）或滞后 $-90^\circ$（$U_q < 0$ 反转），持续产生最大转矩 |

> **关键注意点**：
> 1. 零点校准必须施加 **$U_d > 0,\ U_q = 0,\ \theta = 0$**（把转子吸在 d 轴 $0^\circ$）；若误用 $U_q > 0$，转子会被吸在 $90^\circ$，导致电角度整体偏置 $90^\circ$。
> 2. 增量式 AB 编码器（未接 Z 相）每次断电重启 `TIM3->CNT` 都会归零，因此每次上电必须重新执行自动校准写入 `dir` 与 `zero_offset`。

---

### 2. 编码器极性判定规则

FOC 算法内部统一规定：**指令电角度 $\theta_{\text{cmd}}$ 递增带动电机旋转的方向 = FOC 正方向**（与三相 UVW 线序带来的肉眼顺/逆时针无关）。极性校准的本质是让**编码器读数增减方向与 $\theta_{\text{cmd}}$ 变化方向严格同号**：

| 指令电角度 $\theta_{\text{cmd}}$ 变化 | 编码器原始计数变化 | 两者关系 | 极性结论（`enc->dir`） |
| :---: | :---: | :---: | :---: |
| **递增**（`0 -> +2π`） | **递增**（`diff > 0`） | 同向 | **`FOC_ENC_DIR_NORMAL (+1)`** |
| **递增**（`0 -> +2π`） | **递减**（`diff < 0`） | 反向 | **`FOC_ENC_DIR_REVERSE (-1)`** |
| **递增**（`0 -> +2π`） | 几乎不动（`\|diff\| < 阈值`） | 异常 | **报错停机**（编码器断线 / 电机堵转 / 未上电） |

> **附带参数自检**：7 极对 + `4096 CPR` 编码器，拖转 1 个电周期（$2\pi$）理论脉冲位移为 $\frac{4096}{7} \approx 585$ 步。实测 `|diff|` 若落在 585 附近，即可同时确认极对数、四倍频配置与硬件接线均正常。

---

### 3. 20 kHz 非阻塞自动校准状态机（`foc_align.c/.h`）

为避免在 20 kHz 中断中死等阻塞，校准采用**非阻塞状态机**，全程约 `2.2 s`，并加入**同磁极齿双向逼近圆周平均**以消除齿槽转矩与轴承静摩擦引起的单向滞后误差：

```text
LOCK_START (400ms: Ud 0->0.8V 缓升吸稳 0°)
    │
    ▼
SWEEP_FWD  (500ms: 虚拟电角度 0 -> +2π 正向拖转 1 电周期)
    │
    ▼
CHECK_DIR  (200ms: 停稳测位移 diff -> 判极性 +1/-1，位移不足则转 ERROR 急停)
    │
    ▼
SWEEP_REV  (500ms: 虚拟电角度 +2π -> 0 拖回同一 0° 磁极齿)
    │
    ▼
SETTLE_POS (200ms: 停稳记录正向逼近零点 zero_from_pos)
    │
    ▼
SWEEP_NEG_OUT -> SWEEP_NEG_BACK (150ms + 150ms: 0 -> -π/2 -> 0 从负侧回到同一 0° 齿)
    │
    ▼
SETTLE_NEG (200ms: 记录 zero_from_neg -> 圆周平均写入 zero_offset -> 清零累计计数)
    │
    ▼
DONE (无缝切入有感电压 FOC)
```

> **双向平均防坑要点**：
> - 绝不能把 `+2π` 位置的机械计数与 `0` 位置的机械计数直接求平均——两者相差 $\frac{1}{7}$ 机械圈（约 585 步），直接平均会引入 $180^\circ$ 电角度错误！
> - 必须先从 `+2π` 回到 `0` 记 `zero_from_pos`，再轻退 `-π/2` 并回到**同一个 `0°` 磁极齿**记 `zero_from_neg`，最后做跨 `4095 <-> 0` 边界的圆周平均。

#### 关键代码实现（圆周平均 + 极性翻转重同步）

```c
/* 在 [0, 4095] 圆周上对两个单圈计数值求中点（自动处理 4095 <-> 0 跨零回绕） */
static int32_t FOC_AlignCircularAverage(int32_t cnt_a, int32_t cnt_b)
{
    int32_t diff = cnt_b - cnt_a;

    if (diff > FOC_ENC_HALF_CPR)
    {
        diff -= (int32_t)FOC_ENC_CPR;
    }
    else if (diff < -FOC_ENC_HALF_CPR)
    {
        diff += (int32_t)FOC_ENC_CPR;
    }

    return (int32_t)((uint32_t)(cnt_a + (diff / 2)) & FOC_ENC_CPR_MASK);
}

/* 切换编码器极性时必须立即重同步 last_mech_cnt，防止累计计数 total_cnt 出现虚假跳变 */
void FOC_Encoder_SetDir(FOC_Encoder_t *enc, FOC_EncDir_t dir)
{
    if ((enc == NULL) || (enc->htim == NULL))
    {
        return;
    }

    enc->dir           = (dir == FOC_ENC_DIR_REVERSE) ? FOC_ENC_DIR_REVERSE : FOC_ENC_DIR_NORMAL;
    enc->raw_cnt       = (uint16_t)__HAL_TIM_GET_COUNTER(enc->htim);
    enc->mech_cnt      = FOC_EncApplyDir(enc->raw_cnt, enc->dir);
    enc->last_mech_cnt = enc->mech_cnt;
    enc->delta_cnt     = 0;
}
```

#### 实测效果对比（4006 电机，12.47 V 供电）

| 阶段 | 控制模式 | 参数与结果 | VOFA+ 实测波形表现 |
| :--- | :--- | :--- | :--- |
| 阶段 1 | 纯开环强拖 | `Uq = 0.20 V` | **电机不动**（脉宽摆动仅 `±1.35%`，全部被 `EG2104` 约 `500~700 ns` 内部死区吃光） |
| 阶段 2 | 纯开环强拖 | `Uq = 0.60 V, ωe = 15 rad/s` | **起转但剧烈抖动**：转速在 `0 ~ -45 RPM` 间每电周期精确抖动 6 次（步进共振 + 死区 6 次谐波）；同时从波形反推出 `dir = -1` |
| 阶段 3 | 自动校准 + 有感电压 FOC | `Ud_align = 0.80 V` $\to$ `Uq = 0.65 V` | 自动辨识 **`dir = -1`**、**`zero_offset = 145`**；切入有感后转速稳如直线 **`~220 RPM`**，电角度呈笔直丝滑锯齿波 |

---

## 二、增量式 AB 编码器封装（`foc_encoder.c/.h`）

### 1. 硬件参数与换算公式

| 参数 | 配置值 | 说明 |
| :--- | :--- | :--- |
| 接口引脚 | `PB4 (TIM3_CH1 = A)` / `PB5 (TIM3_CH2 = B)` | 插小板 `CN2`；`PB3 (Z)` 非 `TIM3_ETR`，暂不用 Z 相 |
| 计数模式 | `TIM_ENCODERMODE_TI12`（双边沿 4 倍频） | KTH7823 默认 `1024 PPR × 4 = 4096 CPR` |
| 重装载值 | `ARR = 4095`（`0x0FFF`） | 4096 为 $2^{12}$，取模可用位与 `& 0x0FFF` 单周期完成 |
| 电机极对数 | `pole_pairs = 7` | 4006 电机为 14 极（7 对极） |

- **单圈机械角度**：$\theta_m = \text{mech\_cnt} \times \frac{2\pi}{4096} \in [0, 2\pi)$
- **对齐后电角度**：
  $$\text{elec\_cnt} = \big((\text{mech\_cnt} - \text{zero\_offset}) \times P_n\big) \bmod 4096, \qquad \theta_e = \text{elec\_cnt} \times \frac{2\pi}{4096}$$
- **多圈跨零累计**：相邻采样差值 `delta = mech_cnt - last_mech_cnt`，当 `delta > 2048` 减 `4096`，当 `delta < -2048` 加 `4096`，累加至 64 位 `total_cnt` 供位置环与测速使用。

### 2. 实操避坑：为什么测速必须降频到 1 kHz？

- 若在 20 kHz（$dt = 50\ \mu\text{s}$）下直接做 M 法脉冲差分，200 RPM 时平均每 `50 µs` 仅走 `0.68` 个脉冲，差分结果只在 `0` 和 `1` 之间剧烈跳变，量化噪声极大。
- **工程做法**：`FOC_Encoder_Update()` 在 **20 kHz** 高速刷新角度；`FOC_Encoder_CalcSpeed()` 经 20 分频在 **1 kHz（`dt = 0.001f`）** 执行，并叠加一阶低通滤波（`alpha = 0.1f`）。

### 3. 核心更新代码

```c
void FOC_Encoder_Update(FOC_Encoder_t *enc)
{
    int32_t  mech_cnt;
    int32_t  delta;
    uint32_t elec_cnt;

    /* 1. 单周期读取硬件计数器 TIM3->CNT 并做方向极性映射 [0, 4095] */
    enc->raw_cnt = (uint16_t)__HAL_TIM_GET_COUNTER(enc->htim);
    mech_cnt     = FOC_EncApplyDir(enc->raw_cnt, enc->dir);

    /* 2. 处理 4095 <-> 0 过零回绕，累加多圈总脉冲 */
    delta = mech_cnt - enc->last_mech_cnt;
    if (delta > FOC_ENC_HALF_CPR)       { delta -= (int32_t)FOC_ENC_CPR; }
    else if (delta < -FOC_ENC_HALF_CPR) { delta += (int32_t)FOC_ENC_CPR; }

    enc->mech_cnt       = mech_cnt;
    enc->last_mech_cnt  = mech_cnt;
    enc->delta_cnt      = delta;
    enc->total_cnt     += (int64_t)delta;

    /* 3. 换算单圈机械角、多圈累计角与对齐后的电角度 [0, 2*pi) */
    enc->mech_angle_rad  = (float)mech_cnt * FOC_ENC_CNT_TO_RAD;
    enc->total_angle_rad = (float)enc->total_cnt * FOC_ENC_CNT_TO_RAD;

    /* 4096 = 2^12，补码转无符号后按位与 0x0FFF 一步得到严格 [0, 4095] 正余数 */
    elec_cnt = ((uint32_t)((mech_cnt - enc->zero_offset) * (int32_t)enc->pole_pairs)) & FOC_ENC_CPR_MASK;
    enc->elec_angle_rad = (float)elec_cnt * FOC_ENC_CNT_TO_RAD;
}
```

---

## 三、母线电压采样与防除零设计（`foc_vbus.c/.h`）

### 1. 硬件链路与公式

- **电路链路**：`DCBUS` $\to$ `R83 (100 kΩ / 1%)` 与 `R56 (4.7 kΩ / 1%)` 分压 + `D15` 钳位 + `U24A (COS722MR)` 电压跟随 $\to$ `PC5 (ADC2_IN11)`，注入组 **Rank 3 (`ADC2->JDR3`)**。
- **换算系数**（编译期折叠为常量，运行时零除法）：
  $$U_{dc} = \text{raw\_adc} \times \frac{3.3}{4095.0} \times \frac{100.0 + 4.7}{4.7} \approx \text{raw\_adc} \times 0.01795184\ \text{V}$$
- **防除零与免除法设计**：对滤波后的 `vbus_filt_v` 做下限钳位（`UDC_MIN = 5.0f`），并预计算倒数 **`inv_vbus_safe = 1.0f / vbus_safe_v`**，供 20 kHz SVPWM 直接做乘法。

### 2. STM32G4 ADC 两大实操避坑点

1. **上电必须做硬件自校准**：STM32G4 在 ADC 未使能前调用 `HAL_ADCEx_Calibration_Start(hadc, ADC_SINGLE_ENDED)`，否则原始码值存在数十 LSB 零偏。
2. **注入组多通道轮询必须等 `ADC_FLAG_JEOS`**：CubeMX 默认 `EOCSelection = ADC_EOC_SINGLE_CONV`，而 `ADC2` 注入组配置了 4 通道（`JDR1=IA, JDR2=IC, JDR3=VBUS, JDR4=POT`）。若直接调用 `HAL_ADCEx_InjectedPollForConversion()`，会在 Rank 1 完成（`JEOC`）时提前返回，读到 `JDR3` 的旧值！必须显式等待整序列结束标志 **`ADC_FLAG_JEOS`**。

```c
HAL_StatusTypeDef FOC_Vbus_SampleBlocking(FOC_Vbus_t *vbus)
{
    HAL_StatusTypeDef status = HAL_ADCEx_InjectedStart(vbus->hadc);
    if (status != HAL_OK) { return status; }

    /* 等待 4 通道注入序列全部结束标志 JEOS（42.5 MHz 下约 1.5 us） */
    uint32_t tick_start = HAL_GetTick();
    while (__HAL_ADC_GET_FLAG(vbus->hadc, ADC_FLAG_JEOS) == RESET)
    {
        if ((HAL_GetTick() - tick_start) > FOC_VBUS_POLL_TIMEOUT_MS) { return HAL_TIMEOUT; }
    }

    __HAL_ADC_CLEAR_FLAG(vbus->hadc, (ADC_FLAG_JEOC | ADC_FLAG_JEOS));
    CLEAR_BIT(vbus->hadc->State, HAL_ADC_STATE_INJ_BUSY);
    if ((vbus->hadc->State & HAL_ADC_STATE_REG_BUSY) == 0UL)
    {
        SET_BIT(vbus->hadc->State, HAL_ADC_STATE_READY);
    }

    uint16_t raw_val = (uint16_t)HAL_ADCEx_InjectedGetValue(vbus->hadc, vbus->injected_rank);
    FOC_Vbus_UpdateFromRaw(vbus, raw_val);
    return HAL_OK;
}
```

---

## 四、七段式 SVPWM 与功率级驱动（`foc_svpwm.c/.h` + `foc_pwm.c/.h`）

### 1. TIM1 与硬件功率桥关键核对

| 项目 | 实操配置 / 硬件事实 | 工程意义与避坑要点 |
| :--- | :--- | :--- |
| TIM1 计数模式 | `Center Aligned mode 1`，`ARR = 4250`，`RCR = 1` | 170 MHz 下 $f_{\text{PWM}} = 20\text{ kHz}$，$T_s = 2 \cdot ARR = 8500$，每完整周期进 1 次更新中断 |
| TIM1 输出模式 | `PWM Mode 2`，高极性，`OC Preload = Enable` | `CNT >= CCR` 输出高电平，占空比 $= 1 - \frac{CCR}{ARR}$；预装载防半周期波形撕裂 |
| 通道使用 | 仅开启 `CH1/CH2/CH3` (`PC0/PC1/PC2`) + `SD1/SD2/SD3` | 板载第 4 路 `CH4/SD4` 是为步进电机兼容预留的半桥，三相无刷 FOC 将 **`SD4 (PA0)` 恒拉低关断** |
| **下桥采样点** | **三角波波谷（`CNT = 0`）** | `PWM Mode 2` 下，波峰（`CNT = ARR`）为 `111`（下桥全断，采不到电流），**波谷才是 `000`（三下桥全通）**！后续硬件触发 ADC 必须设在波谷（`TRGO2 = OC4REF`, `CCR4 ≈ 1`, 下降沿） |
| **最大调制比** | 默认 `max_mod = 0.94f` | 预留 6%（`3 µs`）波谷 `000` 零矢量窗口，确保 `EG2104` 自举电容每周期可靠充电，并保障双下桥电流采样窗口 |
| **片内 `COMP`** | 未启用（走软件过流保护） | `COMP1~4` 挂在 `TIM1 BRK` 做纳秒级硬件刹车，但本板 `PA6 (IA)` 无片内 `COMP` 路由，无法不飞线启用 |
| **频率选型** | 推荐 `20 ~ 30 kHz`，不强冲 `50 kHz` | G431 算力够跑 50 kHz，但 `EG2104` 死区（~600 ns）在 50 kHz 下开关损耗与死区畸变放大 2.5 倍，下桥采样窗口过窄 |

### 2. 安全启停时序（`foc_pwm.c`）

- **安全使能顺序**：先写 `CCR1 = CCR2 = CCR3 = ARR / 2`（50% 中性零矢量，线电压 0 V）$\to$ 开启 `TIM1 CH1~CH3` 与 `MOE` $\to$ 保持 `SD4 = LOW` 并拉高 `SD1~SD3`。
- **双层急停保护（`FOC_PWM_Disable`）**：第一时间拉低全部 `SD1~SD4`（硬件高阻关断）+ 立即清除 `TIM1 MOE`（`PC0~PC2` 强制拉低），同时**不关闭 `TIM1` 计数器 `CEN`**，保持 20 kHz 中断节拍与编码器监测在线。

### 3. 马鞍波实测验证技巧

- 打印 `g_svpwm.duty_a` / `duty_b` / `duty_c`（或 `ccr1~ccr3`）即可观察标准七段式**马鞍波**；
- 同步打印 **`duty_a - duty_b`**（AB 线电压等效波），可直观验证共模零序分量相互抵消、还原为**标准纯正弦波**，母线电压利用率较 SPWM 提升 **`15.47%`**；
- 220 RPM 时电频率约 `25.7 Hz`，VOFA+ 上报周期设为 **`1 ms (1000 Hz)`** 时每电周期约 39 个采样点，1,152,000 bps 下发 6 通道（28 字节）仅耗时 `0.24 ms`，波形圆润无锯齿。

### 4. 硬件踩坑专题：`EG2104` 内部死区压降与 6 次谐波畸变

- **死区来源**：CubeMX 里 `DeadTime = 0`，但板载 `EG2104` 半桥驱动芯片硬件内部自带固定 **`500 ~ 700 ns`（典型 ~640 ns）** 防直通死区，软件无法关闭。
- **等效压降公式**：死区期间电感电流通过体二极管续流，产生与电流方向相反的等效电压损失：
  $$\Delta U_{\text{dead}} \approx U_{dc} \cdot \frac{T_d}{T_{\text{PWM}}} \approx 12.47 \times \frac{0.64}{50} \approx 0.16\text{ V/桥臂} \quad (\text{叠加上下管延时与线阻，实际等效吃掉 } 0.20 \sim 0.30\text{ V})$$
- **两个实测踩坑现象**：
  1. **低压不起转**：开环给 `Uq = 0.20 V` 时，占空比半幅摆动仅 `±1.35%`（合 `±0.68 µs`），几乎 100% 被 `EG2104` 死区吃光，电机纹丝不动；提高到 `0.60 V` 跨过死区门槛后立刻起转。
  2. **6 次谐波脉动与过零畸变**：三相电流每电周期过零 6 次，每次过零死区压降方向突然翻转，导致纯开环 `0.60 V` 时每电周期转速精确抖动 6 下、且相电流过零处出现轻微平缓畸变。
- **工程对策**：开环/对齐电压留足余量（`Ud_align = 0.80 V`）；合上 20 kHz 电流环 PI 后由积分项自动补偿绝大部分死区压降；高阶可按 $\text{sign}(I_a/I_b/I_c)$ 做软件死区前馈补偿。

---

## 五、VOFA+ `JustFloat` 串口调试封装（`vofa_uart.c/.h`）

- **协议帧格式**：`[float ch0][float ch1]...[float chN-1][0x00, 0x00, 0x80, 0x7F]`（STM32 原生小端字节序，`memcpy` 直拷即可）。
- **兼容设计**：内部自动检测 `huart->hdmatx != NULL`——开启 TX DMA 时走非阻塞 DMA（若上一帧未发完自动丢帧防踩缓冲区）；未开 DMA 时自动退化为单次阻塞发送，便于前期快速调通。

---

## 六、双下桥相电流采样与波谷同步实操（`foc_current.c/.h`）

### 1. 硬件采样链路与正负号物理推导

- **双电阻拓扑**：仅 A 相（`R28 = 5 mΩ` $\to$ `PA6 / ADC2_IN3 = JDR1`）和 C 相（`R29 = 5 mΩ` $\to$ `PA4 / ADC2_IN17 = JDR2`）带下桥采样电阻，B 相直接接 `PGND`，由基尔霍夫定律重建 $I_b = -(I_a + I_c)$，并直接送入 `FOC_Clark_AC(Ia, Ic)`。
- **反相差分运放极性妙处**：`U25 (COS722MR)` 将 `I_A` 接 `-IN1`、`PGND` 接 `+IN1`，增益 $G = 10\text{ k}\Omega / 1\text{ k}\Omega = 10$，偏置 `VREF1.65 = 1.65 V`。约定**电流流入电机绕组为正**时，下管导通期间电流从 `PGND` 向上流过 `R28` 进下管，使 `I_A` 端呈负压（$-I_a \cdot R_{28}$）；经反相放大后负负得正：
  $$V_{\text{out}} = 1.65 + I \cdot 0.005 \cdot 10 \quad \Longrightarrow \quad I = \text{polarity} \cdot (\text{raw} - \text{offset}) \cdot \frac{3.3}{4095 \times 0.05} \quad (\approx 16.117\text{ mA/LSB，量程 } \pm 33\text{ A})$$

### 2. 采样时机判定与 4 大实操避坑点

1. **波峰 vs 波谷判定铁律**：不死记波峰或波谷，**只认 `000`（三下桥全通）零矢量在哪**。本板 `TIM1` 为 **`PWM Mode 2` + High**，因此 **`CNT = 0`（三角波波谷）** 才是 `000` 全下桥导通的唯一干净采样点（波峰 `CNT = ARR` 为 `111` 下桥全断，采不到电流）。
2. **`ADC_EOC_SINGLE_CONV` 引发 80 kHz 4 倍中断坑（重大避坑！）**：
   - CubeMX 默认 `hadc2.Init.EOCSelection = ADC_EOC_SINGLE_CONV`，直接调 `HAL_ADCEx_InjectedStart_IT()` 会开启 `ADC_IT_JEOC`，导致 4 通道注入组每 50 µs 进 **4 次（80 kHz）** 中断，且第 1 次进中断时 `JDR2/JDR3` 尚未转换完成！
   - **解法**：在 `FOC_Current_Init()` 中显式改写 `hadc->Init.EOCSelection = ADC_EOC_SEQ_CONV;`，开启 `ADC_IT_JEOS`，保证 4 通道全采完每周期严格只进 **1 次 20 kHz 中断**。
3. **严格 1024 次静止零偏校准**：在 `FOC_App_Init()` 功率桥关断（保证 0 A）时连采 **1024 次**（注意 `for (i = 0; i < 1024; i++)`，避免写成 `<= 1024` 多加 1 次引入偏移），以浮点均值 `sum / 1024.0f` 保存 `offset_a / offset_c`，保留亚 LSB 精度。
4. **先在有感电压模式下人工验极性，再合电流环**：
   - 保持 `Uq = +0.65 V` 正转，对比 VOFA+ 波形：`I0 (Ia)` 与 `I5 (duty_a - 0.5)` 完全同相、`I4 (Iq_filt) ≈ +0.23 A`（与 4006 空载标称 `0.3 A` 吻合）、`I3 (Id_filt) ≈ 0.00 A`、三相电流互差 $120^\circ$ 对称 $\implies$ 确认 **`FOC_CUR_POLARITY_NORMAL (+1.0f)` 无需取反**。

```c
/* 20 kHz TIM1 波谷更新中断：第一时间触发 ADC2 注入采样 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM1)
    {
        HAL_ADCEx_InjectedStart_IT(&hadc2);
    }
}

/* 20 kHz ADC2 注入序列完成回调 (JEOS)：单次 CORDIC 复用供 Park + InvPark */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance != ADC2) { return; }

    uint16_t raw_ia   = (uint16_t)(ADC2->JDR1 & 0x0FFFUL);
    uint16_t raw_ic   = (uint16_t)(ADC2->JDR2 & 0x0FFFUL);
    uint16_t raw_vbus = (uint16_t)(ADC2->JDR3 & 0x0FFFUL);

    FOC_Vbus_UpdateFromRaw(&g_vbus, raw_vbus);
    FOC_Encoder_Update(&g_encoder);
    FOC_CORDIC_SinCos(g_encoder.elec_angle_rad, &elec_sc);      /* 一次算完 sin/cos */
    FOC_Current_UpdateFromRaw(&g_current, raw_ia, raw_ic, &elec_sc); /* Clark_AC + Park_Fast */
    /* ... 1kHz 位置/速度外环 -> 20kHz 电流内环 -> InvPark_Fast -> SVPWM -> CCR1~3 ... */
}
```

---

## 七、通用抗饱和 PID 与电流 / 速度 / 位置三环实操（`foc_pid.c/.h` + `foc_app.c/.h`）

### 1. PMSM $d\text{-}q$ 电压方程与前馈解耦开关

表贴式永磁同步电机（$L_d = L_q = L_s$）的正确 $d\text{-}q$ 电压方程（注意反电动势 $\omega_e \psi_f$ 在 **$U_q$** 方程里，不在 $U_d$ 里）：

$$U_d = R_s i_d + L_s \frac{di_d}{dt} - \omega_e L_s i_q, \qquad U_q = R_s i_q + L_s \frac{di_q}{dt} + \omega_e L_s i_d + \omega_e \psi_f$$

- **工程策略**：4006 电感很小（`80 µH`），中低速耦合弱，起步默认关闭前馈（`enable_ff = 0`，纯 PI 即可跑稳，防速度噪声灌入）；代码已预留 `enable_ff = 1` 开关（由 `KV = 360, Pn = 7` 反推 $\psi_f \approx 0.0022\text{ Wb}$），可供高速对比实验。

### 2. 三环物理整定法（拒绝盲猜调参！）

核心原则：**内环带宽比外环快 3 ~ 10 倍**，且全系统统一使用国际物理单位（`V / A / RPM / deg / s`）：

$$\text{PWM 采样 (20 kHz)} \;\gg\; \text{电流环 (~200 Hz)} \;\gg\; \text{速度环 (~6–8 Hz)} \;>\; \text{位置环 (~2.4 Hz)}$$

| 闭环层级 | 频率 & 周期 | 物理整定公式与依据 | 本机定稿参数（4006） | 实测效果 |
| :--- | :---: | :--- | :--- | :--- |
| **内环：电流环 PI** | `20 kHz` (`50 µs`) | **极点对消法（带宽法）**：$K_p = \omega_c L_s,\ K_i = \omega_c R_s$（取 $f_c \approx 200\text{ Hz}$） | `Kp = 0.10`, `Ki = 100.0`, `Kd = 0` | 静止/加载锁定误差 **`< 5 mA`**，`Id ≈ 0.00 A`，零振铃 |
| **中环：速度环 PI** | `1 kHz` (`1 ms`) | **编码器噪声上限法**：1 kHz 滤波后约 `2–3 RPM` 抖动，限其引起电流抖动 `< 0.02 A` 得 $K_p \le 0.0067$；按 0.1 s 补力矩定 $K_i$ + `1500 RPM/s` 斜坡 | `Kp = 0.006`, `Ki = 0.08`, `Kd = 0` | `1900 RPM` 阶跃超调仅 **`2.3%`**，稳态 **`±0.1%`**（`±2 RPM`），`Uq = 5.86 V` |
| **外环：位置环 P** | `1 kHz` (`1 ms`) | **单位换算带宽法**：`1 RPM = 6 deg/s`，带宽 $f_p \approx 0.955 K_p$ 取速度环 1/3（`~2.4 Hz`）；速度→位置自带积分器故 **`Ki = 0`** | `Kp = 2.5`, `Ki = 0`, `Kd = 0` | `0° → 360°` **0% 超调**，稳态 **`359.91°`**（误差 `0.09°` = **1 个编码器脉冲**） |

### 3. 三大闭环模式电压限幅与踩坑实录

1. **最大不失真电压矢量与动态圆形限幅**：
   - 七段式 SVPWM 最大内切圆半径 $U_{\text{circle}} = \frac{U_{dc}}{\sqrt{3}} \cdot \text{max\_mod}$（12.47 V 下约 **`6.77 V`**）。
   - `FOC_AppRunCurrentLoop()` 对 `Ud / Uq` 执行**标准圆形限幅**（若 $\sqrt{U_d^2 + U_q^2} > U_{\lim}$，按比例缩放）并配合 `FOC_PID_UpdateFF()` 的**条件积分抗饱和**。
2. **纯力矩模式“空载冲不到 `1.4 A` / 一拨跑飞到 `562 RPM`”物理复盘**：
   - 纯电流环 = 恒油门力矩控制，空载维持转动只需 `~0.28 A`，而 4006 静止齿槽阻力约 `0.5~0.6 A`：
     - 给 `0.40 A` 时静止锁死在 `0.400 A` 不动，手拨破静摩擦后因 `0.40 > 0.25 A` 自动加速至安全锁上限；
     - 给 `1.40 A` 时直接自启冲到 `562 RPM`，此时反电动势 + 死区压降已顶到纯力矩模式防飞车电压锁 **`cur_loop_v_max = 2.00 V`**（`Uq = 1.9995 V`），空载稳态物理上必然回落至 `0.28 A`；**用手捏轴减速/堵转**后反电动势消失，`Iq` 瞬间锁定 `1.40 A`！
   - **三模式电压策略分家**：
     - **模式 1（力矩/电流环）**：保留 `cur_loop_v_max = 2.00 V` 防空载飞车（工业关节电机常用**软限速阻尼 / MIT 阻尼 $K_d$ + 硬超速保护**替代）；
     - **模式 2（速度双闭环） & 模式 3（位置三闭环）**：转速/位置已受外环闭环管控，**自动放开至母线完整内切圆（`~6.77 V`）**，同时启用 **`8.0 A` 过流保护（200 µs 消抖）** 与 **`3500 RPM` 超速保护**。
3. **位置环手掰松手回弹过冲分析**：
   - 正常指令阶跃（`0° → 360°`）0% 超调；但用手强行掰偏并长时间按住时，内层速度环 `pid_speed.i_term` 会蓄满 `+3.0 A`，松手瞬间把低惯量转子甩过头再快速阻尼收平。若需更硬朗的松手刹停手感，可适当提高 `FOC_APP_SPD_KP`（`0.006 -> 0.012`）与 `FOC_APP_POS_KP`（`2.5 -> 3.5`）。

---

## 八、完整工程模块化分层与 20 kHz 中断调度架构（`foc_app.c/.h`）

### 1. `MDK-ARM\APP\` 12 大模块总览

| 模块文件 | 职责 | 调用频率 |
| :--- | :--- | :--- |
| `foc_cordic.c/.h` | LL 硬件 CORDIC 6 周期（~35 ns）单写双读算 $\cos/\sin$ | 20 kHz |
| `foc_clark.c/.h` | 等幅值正/逆 Clark 变换（含双下桥 `FOC_Clark_AC`） | 20 kHz |
| `foc_park.c/.h` | 正/逆 Park 变换（复用 CORDIC 结果的 `Fast` 版本） | 20 kHz |
| `foc_encoder.c/.h` | TIM3 4 倍频读取、跨零多圈累计、电角度解算与 M 法测速 | 20 kHz / 1 kHz |
| `foc_vbus.c/.h` | ADC2 `JDR3` 母线采样、自校准、一阶滤波与安全倒数供给 | 20 kHz |
| `foc_current.c/.h` | ADC2 `JDR1/JDR2` 双下桥电流采样、1024 次静止零偏校准与 `Id/Iq` 解算 | 20 kHz |
| `foc_pid.c/.h` | 通用条件抗积分饱和 PID（支持动态输出限幅与前馈叠加） | 20 kHz / 1 kHz |
| `foc_svpwm.c/.h` | 6 步七段式 SVPWM 解算与过调制限幅（`max_mod = 0.94`） | 20 kHz |
| `foc_pwm.c/.h` | TIM1 `CH1~CH3` 与 `EG2104 SD1~SD3` 安全使能/双层急停 | 事件 / 20 kHz |
| `foc_align.c/.h` | 开机 20 kHz 非阻塞自动极性辨识 + 双向零偏校准状态机 | 20 kHz（开机 2.2 s） |
| `vofa_uart.c/.h` | VOFA+ `JustFloat` 多通道波形发送（`1000 Hz`） | 1 kHz（主循环） |
| **`foc_app.c/.h`** | **三大闭环模式调度、保护逻辑、`TIM1 + ADC2` 中断回调与遥测** | 20 kHz / 1 kHz + 主循环 |

### 2. 完整 20 kHz 中断流水线与 `main.c` 极简接入

```text
TIM1 20 kHz 波谷 (CNT = 0, 000 零矢量) 更新事件
  └─> stm32g4xx_it.c :: TIM1_UP_TIM16_IRQHandler()
        └─> foc_app.c :: HAL_TIM_PeriodElapsedCallback() -> 触发 HAL_ADCEx_InjectedStart_IT(&hadc2)
              └─> (~1.5 us 后 JEOS) stm32g4xx_it.c :: ADC1_2_IRQHandler()
                    └─> foc_app.c :: HAL_ADCEx_InjectedConvCpltCallback()
                          ├─ 1. 读 JDR1(IA) / JDR2(IC) / JDR3(VBUS)，更新母线与编码器角度
                          ├─ 2. 1 kHz 分频：测速 + 超速保护 + 位置环 P / 速度环 PI
                          ├─ 3. CORDIC 算一次 sin/cos -> Clark_AC + Park_Fast 解算 Id/Iq
                          ├─ 4. 20 kHz 软件过流保护 (8A × 4次) -> 电流内环 PI + 圆形电压限幅
                          └─ 5. InvPark_Fast -> 七段式 SVPWM -> 写入 TIM1 CCR1~CCR3
```

`main.c` 中仅保留 3 行用户代码（CubeMX 重新生成代码零冲突）：
- `USER CODE BEGIN Includes`：`#include "foc_app.h"`
- `USER CODE BEGIN 2`：`FOC_App_Init();`
- `USER CODE BEGIN 3`：`FOC_App_LoopTask();`
