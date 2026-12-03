# `MCC6DLL.dll` 反编译结构、CIL 证据与黄金测试样本

- **二进制来源**：`新平台控制sdk/二次开发资料-MC600/MCC6DEMO_20200112/Debug/MCC6DLL.dll`（PE32 `.NET` 程序集，52,224 字节，编译时间 `2020-01-11`）
- **内部版本常量**：`SerialPortLibrary.SPLibClass.DLL_VER = 0x20200111`
- **整理者**：Gemini 4 Carbon (High)（直接解析 ECMA-335 `#~` 元数据表、`ClassLayout/FieldLayout` 与方法体 CIL 字节码；因 DC 未启用 `create_directory`，暂存于 `docs/MCC6DLL_decompile.md`，可按需移入 `docs/vendor_notes/`）

---

## 1. 对 Opus 5.5 三个交叉核实问题的字节码级答复

### Q1：`ChangeMotionPara` 内部是否确实只发 `0xF4 / 0x07`？有无 `0x05` 兼容分支？
**答：100% 只发 `0xF4 / 0x07`，整个 DLL 内没有任何 `0x05` 改速分支。**
- `SPLibClass` 常量元数据表（Table `0x0B`）：
  `MANOP_MOVEINNERDIST=0x00`, `MANOP_MOVERELDISTNOPARA=0x01`, `MANOP_MOVEABSDISTNOPARA=0x02`, `MANOP_MOVERELDIST=0x03`, `MANOP_MOVEABSDIST=0x04`, **`MANOP_SPDMOVENOPARA=0x05`**, **`MANOP_SPDMOVE=0x06`**, **`MANOP_MOVECHAGEVEL=0x07`**, `MANOP_SPDMOVEWITHINTIME=0x08`, `MANOP_MOVEABS_SYNCEXIN=0x09`, `MANOP_MOVEREL_SYNCEXIN=0x0A`, `MANOP_UPDATECOMPENSATE=0x20`。
- CIL 反汇编对照：
  - `Method[53] MoCtrCard_MCrlAxisMoveAtSpd(byte AxisId)`（RVA `0x4E68`）：`u8SpDt_CmndType = 0xF4`, `stManualOp.SubCmnd = 5 (ldc.i4.5)`。
  - `Method[54] MoCtrCard_MCrlAxisMoveAtSpd(byte AxisId, float fSpd, float fAcc)`（RVA `0x4F4C`）：`u8SpDt_CmndType = 0xF4`, `stManualOp.SubCmnd = 6 (ldc.i4.6)`, `VelCmd = fSpd`, `AccCmd = fAcc`。
  - `Method[57] MoCtrCard_ChangeMotionPara(byte AxisId, float fSpd, float fAcc)`（RVA `0x5120`，全长无分支）：
    ```text
    000e: ldc.i4 244 (0xF4) -> stfld u8SpDt_CmndType
    0023: ldc.i4.7          -> stfld stManualOp.SubCmnd
    0034: ldarg.1           -> stfld stManualOp.AxisID
    0067: ldc.r4 0.0        -> stfld stManualOp.PosCmd
    007c: ldarg.2           -> stfld stManualOp.VelCmd
    008d: ldarg.3           -> stfld stManualOp.AccCmd
    ```
  - **文档冲突溯源**：M4 版 Word（2020-06）在 2015 年 4 轴文档上增补了 M4 帧头和 `0x8C`，但手动子指令表直接照搬了 2015 旧文字，漏掉了 6 轴版插入的 `0x05/0x06` 速度模式。你的“协议层显式命名、探底默认不跑改速、全项目禁自动发 `0x05/0x06`”方案完全稳妥。

### Q2：`SendPara(uint)` 重载在 IL 里是否真的存在？
**答：真实存在，且 `ReadPara` 也有对应的 `uint[]` 重载。**
- `Type[12] stMcCmnd_SetParaTyp` 显式字段偏移（`FieldLayout` 表）：
  ```csharp
  [StructLayout(LayoutKind.Explicit)]
  public struct stMcCmnd_SetParaTyp {
      [FieldOffset(0)] public byte AxisId;      // Field[284]
      [FieldOffset(1)] public byte ParaIndex;   // Field[285]
      [FieldOffset(2)] public byte dummy1;      // Field[286]
      [FieldOffset(3)] public byte dummy2;      // Field[287]
      [FieldOffset(4)] public float fVal;       // Field[288] sig=06 0C (ELEMENT_TYPE_R4)
      [FieldOffset(4)] public uint IVal;        // Field[289] sig=06 09 (ELEMENT_TYPE_U4)
  }
  ```
- 两个 `SendPara` 与两个 `ReadPara` 重载的真实 RVA：
  - `Method[44] MoCtrCard_SendPara(byte, byte, float)`（RVA `0x46FC`）：`0046: stfld stMcCmnd_SetParaTyp::fVal`
  - `Method[45] MoCtrCard_SendPara(byte, byte, uint)`（RVA `0x47AC`）：`0046: stfld stMcCmnd_SetParaTyp::IVal`
  - `Method[66] MoCtrCard_ReadPara(byte, byte, float[])`（RVA `0x581C`）：`0091: ldfld stReturnValType::fVal; stelem.r4`
  - `Method[67] MoCtrCard_ReadPara(byte, byte, uint[])`（RVA `0x58D4`）：`0091: ldfld stReturnValType::IUVal; stelem.i4`

### Q3：群组帧 `CmndMode = 0x30` 是否对所有在线 GCode 模式都固定？
**答：对所有在线群组与 MDI 模式均固定为 `0x30`（仅外部同步输入触发时或上 `0x80` 变为 `0xB0`；单轴脱机表才用 `1..6`）。**
- `Method[114] MCrlGroupRelMovePTP`：`GCode = 0x80`, `CmndMode = 0x30`
- `Method[115] MCrlGroupAbsMovePTP`：`GCode = 0x00`, `CmndMode = 0x30`
- `Method[116] MCrlGroupRelMove`：`GCode = 0x81`, `CmndMode = 0x30`
- `Method[117] MCrlGroupAbsMove`：`GCode = 0x01`, `CmndMode = 0x30`
- `Method[122] MCrlGroupSpdMove`：`GCode = 0x8A`, `CmndMode = 0x30`（内部 `new float[6]` 全 0 作 `fPos`）
- `Method[29] SendMDICommand(string)`：`CmndIndx = 0`, `CmndMode = 0x30`
- `Method[93] SetGrpOfflineMovePara`：`CmndIndx = arg2`, `CmndMode = 0x30`
- `Method[94] SetAxisOfflineMovePara`：`CmndIndx = arg2`, `CmndMode = (byte)(axis + 1)`（仅脱机单轴程序使用 `1..6`）
- `Method[118..121] *SyncInput`：`CmndMode = (byte)(GroupMoveModeMask_SyncExIn | 0x30)` = `0xB0`

---

## 2. `stGCodeCmmndTyp` 显式结构体与 `FillGCodeCmndByCmndInfo` 反编译等价代码

```csharp
[StructLayout(LayoutKind.Explicit)]
public struct stGCodeCmmndTyp {                 // Type[23], Marshal.SizeOf = 84 bytes
    [FieldOffset(0)]  public byte GCode;
    [FieldOffset(1)]  public byte AxisEn;
    [FieldOffset(2)]  public byte CmndIndx;
    [FieldOffset(3)]  public byte CmndMode;
    [FieldOffset(4)]  public float TargtPosX;
    [FieldOffset(4)]  public uint WaitInputs;   // MDI 等待输入指令复用偏移 +4
    [FieldOffset(8)]  public float TargtPosY;
    [FieldOffset(12)] public float TargtPosZ;
    [FieldOffset(16)] public float TargtPosA;
    [FieldOffset(20)] public float TargtPosB;
    [FieldOffset(24)] public float TargtPosC;
    [FieldOffset(28)] public float CmmndVelX;
    [FieldOffset(32)] public float CmmndVelY;
    [FieldOffset(36)] public float CmmndVelZ;
    [FieldOffset(40)] public float CmmndVelA;
    [FieldOffset(44)] public float CmmndVelB;
    [FieldOffset(48)] public float CmmndVelC;
    [FieldOffset(52)] public float TargtAccX;
    [FieldOffset(56)] public float TargtAccY;
    [FieldOffset(60)] public float TargtAccZ;
    [FieldOffset(64)] public float TargtAccA;
    [FieldOffset(68)] public float TargtAccB;
    [FieldOffset(72)] public float TargtAccC;
    [FieldOffset(76)] public float Radius;
    [FieldOffset(80)] public float DelayTime;
}

// Method[113] RVA=0x73F4 反编译等价逻辑：
ushort MoCtrCard_FillGCodeCmndByCmndInfo(
    byte gcode, byte[] bAxisEn, float[] fPos, float[] fSpd, float[] fAcc, byte cmndMode)
{
    Clear_stPCDownToMCUCmmndTyp();
    stMcCmnd.u8SpDt_CmndType = 0xF3;
    stMcCmnd.stGCode.GCode = gcode;
    stMcCmnd.stGCode.CmndIndx = 0;
    stMcCmnd.stGCode.CmndMode = cmndMode;   // 常规群组固定 0x30
    stMcCmnd.stGCode.AxisEn = 0;
    for (ushort i = 0; i < 6; i++)
        if (bAxisEn[i] > 0) stMcCmnd.stGCode.AxisEn |= (byte)(1 << (i & 0x1F));
    // 依次拷入 fSpd[0..5], fPos[0..5], fAcc[0..5]，Radius=0f, DelayTime=0f
    stMcCmnd.u8SpDt_Len = (byte)(4 + Marshal.SizeOf(stMcCmnd.stGCode)); // 4 + 84 = 88 (0x58)
    DtLenWanted = 0;
    FillCommSendBuffer();
    return MoCtrCard_SendCmmndBufViaComm();
}
```

---

## 3. SDK 抓包样例原文与黄金测试字节向量（可直接入 `test_mc600_protocol.py`）

### 3.1 厂家 `二次开发/DLL数据样例_C#定义结构体样例.txt` 原文抓包
```text
查询x位置:        AA 06 00 F9 16 F6 06 1A 00 00
X轴正向运动:      AA 14 00 EB 0A F4 14 01 00 00 01 00 00 00 00 00 00 00 00 00 00 00 00 00
X轴负向运动:      AA 14 00 EB 09 F4 14 02 00 00 FF 00 00 00 00 00 00 00 00 00 00 00 00 00
修改X轴第距离参数: AA 0C 00 F3 0A F2 0C 09 00 04 FF 00 00 00 00 00
```
> 注：第 4 条为 Legacy 帧 `cmd_no=0x09`、写 `Axis=0, Para=4, fVal=0.0`，其中 `FF 00` 是未清零的 2 字节对齐填充（故校验和含 `FF`），证实在旧版帧下 `0xF2` 同样为 8 字节数据区（`len=0x0C`）。

### 3.2 按 `MCC6DLL.dll` 结构体生成的黄金字节向量
- **`0xF3` 六轴独立 PTP 绝对运动**（使能 X=0, A=3 → `AxisEn=0x09`；`pos=[1.5,0,0,-2.0,0,0]`, `vel=[10,0,0,5,0,0]`, `acc=[50,0,0,20,0,0]`）：
  - Legacy (`cmd_no=1`)：`AA 58 00 A7 F0 F3 58 01 00 09 00 30 00 00 C0 3F 00 00 00 00 00 00 00 00 00 00 00 C0 00 00 00 00 00 00 00 00 00 00 20 41 00 00 00 00 00 00 00 00 00 00 A0 40 00 00 00 00 00 00 00 00 00 00 48 42 00 00 00 00 00 00 00 00 00 00 A0 41 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00`
  - M4：`AA 55 EA 00 F3 00 54 00 00 09 00 30 00 00 C0 3F 00 00 00 00 00 00 00 00 00 00 00 C0 00 00 00 00 00 00 00 00 00 00 20 41 00 00 00 00 00 00 00 00 00 00 A0 40 00 00 00 00 00 00 00 00 00 00 48 42 00 00 00 00 00 00 00 00 00 00 A0 41 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00`
- **`0xF2` `SendPara(uint32)`**（`axis=2, para=7(SIGNAL_LEVEL), IVal=0x00000047`）：
  - Legacy (`cmd_no=5`)：`AA 0C 00 F3 53 F2 0C 05 02 07 00 00 47 00 00 00`
  - M4：`AA 55 49 00 F2 00 08 00 02 07 00 00 47 00 00 00`
- **`0xFB` `EnableCompensateFunction`**（`axis=2, FunType=3, bEnOrNot=1`）：
  - Legacy (`cmd_no=6`)：`AA 08 00 F7 0F FB 08 06 02 03 01 00`
  - M4：`AA 55 07 00 FB 03 04 00 02 03 01 00`
- **`0xF4 / 0x07` `ChangeMotionPara`**（`axis=0, vel=25.0, acc=100.0`）：
  - Legacy (`cmd_no=3`)：`AA 14 00 EB 25 F4 14 03 07 00 00 00 00 00 00 00 00 00 C8 41 00 00 C8 42`
  - M4：`AA 55 24 00 F4 07 10 00 07 00 00 00 00 00 00 00 00 00 C8 41 00 00 C8 42`
