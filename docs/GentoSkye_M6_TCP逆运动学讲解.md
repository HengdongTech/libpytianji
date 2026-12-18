# GentoSkye M6：从夹爪 TCP 位姿求七轴关节角

## 总结：给定一个目标 TCP，SDK 怎么得到 J1～J7？

**输入是夹爪抓取中心（TCP）的目标位置、朝向和一组参考关节角，输出是左臂或右臂的七个关节角。** 位置和朝向决定腕心必须到哪里；参考关节帮助决定手肘往哪边摆、选哪组解。`inverse_kinematics()` 只计算，不驱动机械臂。

以左臂为例，目标 TCP 在单臂基座系 `(595, 0, 174.5) mm`，工具 `+Z` 水平向右。已知腕心到法兰为 95 mm，假设法兰到抓取中心沿同一方向再延伸 100 mm。一次完整逆解如下：

1. **准备输入**：把目标位姿装进 4×4 矩阵，参考关节取 `[0, -30, 0, -100, 0, 45, 0]°`。
2. **倒推腕心**：从目标沿工具方向退回 100 mm 到法兰，再退回 95 mm 到腕心。此例 X 坐标依次为 `595 → 495 → 400 mm`。
3. **算肘角**：肩腕距为 400 mm。用余弦定理得到两个 J4 候选 `89.99°`、`−103.73°`。
4. **算肩和腕**：用参考姿态确定肘平面，解 J1～J3，再用目标法兰朝向解 J5～J7。
5. **选解并检查限位**：本例 SDK 产生 4 组候选，最终返回 `[0, -35.091, 0, -103.732, 0, 48.823, 0]°`。如果保持位置不变、把夹爪改为竖直向下，则在第 3 步就因腕心太远而失败。

> **数据来源**：使用厂家 [GentoSkye V3.0 M6SC-696 默认配置](https://github.com/splendidsummer/tianji_gento_skye_sdk/blob/main/%E6%8E%A7%E5%88%B6%E5%99%A8/00040701/cfg_default_040701/GentoSkye-V3.0_M6SC-696-V4.0_00040701.ini) 和 SDK `00040701` 离线计算。`6.6.7.100` 的 SDK 连接返回 `-2`，未读取实机参数。100 mm 是示例值，不是夹爪标定值。下文按调用顺序拆解核心代码；第 6 节可整段离线运行。

```mermaid
flowchart TD
    T["目标 TCP 位姿：单臂基座系下的 4×4 矩阵"] --> F["去掉工具偏移，得到法兰位姿"]
    F --> W["去掉法兰偏移，得到腕心位置"]
    W --> D["计算肩腕距，检查臂展，求 J4 候选"]
    D --> E["确定肘平面，求肩部 J1～J3"]
    R["参考关节角与零空间策略"] --> E
    E --> H["求腕部 J5～J7，补偿前段旋转"]
    F -->|"目标法兰朝向"| H
    H --> Q["比较候选与参考关节的角度差"]
    R --> Q
    Q --> C["检查关节限位及 J6/J7 联合限制"]
    C --> V["成功返回 J1～J7，否则返回错误码"]
```

## 1. 准备目标 TCP 和参考关节，调用 Python 入口

单臂入口是 `robot.inverse_kinematics(arm_idx, params)`，`0` 为左臂，`1` 为右臂。参数结构见 [GentoRobot.py：FX_InvKineSolverParams](https://github.com/splendidsummer/tianji_gento_skye_sdk/blob/main/SDK/00040701/PYTHON_SDK/GentoRobot.py#L499)。

| 字段 | 含义 |
|---|---|
| `m_Input_IK_TargetTCP` | 4×4 目标矩阵，Python 按行展开成 16 个数 |
| `m_Input_IK_RefJoint` | 7 个参考关节角，通常取当前反馈或上一帧成功解 |
| `m_Input_IK_ZSPType` / `m_Input_IK_ZSPPara` | 如何确定手肘所在平面的参考方向 |
| `m_Output_RetJoint` | 成功时选中的 7 个关节角 |
| `m_OutPut_Result_Num` / `m_OutPut_AllJoint` | 当前策略下的候选数量和候选缓冲区，不代表所有姿态都满足限位 |

### 1.1 目标矩阵怎样读？

以工具水平指向单臂基座 `+X` 的姿态为例：

```text
          工具 X  工具 Y  工具 Z   位置
基座 X      0       0       1      595.0
基座 Y      0       1       0        0.0
基座 Z     -1       0       0      174.5
            0       0       0        1.0
```

最后一列的前三个数是 TCP 的位置 `(595, 0, 174.5)`。左上角 3×3 是旋转矩阵，**按列**读出工具三个坐标轴在基座系中的方向。第三列 `(1, 0, 0)` 表示工具 `+Z` 指向基座 `+X`。矩阵按行存储和按列理解坐标轴并不矛盾。

### 1.2 如果目标来自躯干坐标系，先换到单臂基座系

约定 `T_A_B` 表示 B 坐标系在 A 坐标系中的位姿，可把 B 系坐标变换到 A 系。若目标在躯干系中，先求对应手臂的基座位姿，再换系：

```text
T_arm_tcp = inverse(T_body_arm) @ T_body_tcp
```

`@` 表示矩阵乘法。这里的 `arm` 是单臂基座 B，不是三角形的肩点 S。**换到单臂基座系后，不需要预先再减 174.5 mm**，求解器会用自己的肩点计算距离。若目标原本就在单臂基座系，直接使用。

厂家 [Skye 双臂示例](https://github.com/splendidsummer/tianji_gento_skye_sdk/blob/main/SDK/00040701/PYTHON_EXAMPLE/example_kine_BasicKinematics_withGentoSkyeBody.py#L159) 对两只手臂分别执行这个变换。左、右臂必须各用自己的基座矩阵。

### 1.3 哪几行真正把目标送给求解器？

假设 `robot` 已按 M6 参数初始化，且已设置本文的 100 mm 工具。下面是每次换目标时需要执行的部分：

```python
target = np.array([
    [ 0, 0, 1, 595.0],
    [ 0, 1, 0,   0.0],
    [-1, 0, 0, 174.5],
    [ 0, 0, 0,   1.0],
])
params = FX_InvKineSolverParams()
params.m_Input_IK_TargetTCP[:] = target.ravel(order="C").tolist()
params.m_Input_IK_RefJoint[:] = [0, -30, 0, -100, 0, 45, 0]
params.m_Input_IK_ZSPType = 0
result = robot.inverse_kinematics(0, params)
```

`ravel(order="C")` 把矩阵逐行展开，位置对应数组下标 `3、7、11`。参考角是选解依据，不是要求求解器原样返回的答案。失败时 `result` 是整数，不能直接取关节角，第 5 节给出判断方法。

沿源码追踪这一次调用：

1. [GentoRobot.py](https://github.com/splendidsummer/tianji_gento_skye_sdk/blob/main/SDK/00040701/PYTHON_SDK/GentoRobot.py#L3275) 用 `byref(ik_structure_params)` 把同一个输入输出结构体传给动态库。
2. [L1Robot.cpp](https://github.com/splendidsummer/tianji_gento_skye_sdk/blob/main/SDK/00040701/C_SDK/L1Robot/L1Robot.cpp#L8235) 检查运动学句柄，[L0KineMotion.cpp](https://github.com/splendidsummer/tianji_gento_skye_sdk/blob/main/SDK/00040701/C_SDK/Kinematics/L0KineMotion.cpp#L228) 根据臂编号找到对应的运动学对象。
3. [OnSolveArmIK](https://github.com/splendidsummer/tianji_gento_skye_sdk/blob/main/SDK/00040701/C_SDK/Kinematics/ArmKinematics/FXArmKinematics.cpp#L140) 调用 [FX_Robot_Kine_IK](https://github.com/splendidsummer/tianji_gento_skye_sdk/blob/main/SDK/00040701/C_SDK/Kinematics/ArmKinematics/FXKinematics.cpp#L2925)。M6 默认 `Type=1017`，进入 `FX_InvKine_Pilot_CCS`，先调 `FX_InvKine_Pilot` 做几何逆解，再检查 CCS 限位。

## 2. 从目标 TCP 倒推法兰和腕心

法兰 F 是安装夹爪的接口，腕心 W 是腕部关节的运动学参考点。已知的是夹爪抓取中心的目标位姿，求肩肘三角形需要的是腕心位置。因此按安装顺序的反方向，依次去掉两个固定变换：

```text
T_B_F = T_B_TCP @ inverse(T_F_TCP)
T_B_W = T_B_F   @ inverse(T_W_F)
```

这正是 [FX_InvKine_Pilot 中的两次矩阵乘法](https://github.com/splendidsummer/tianji_gento_skye_sdk/blob/main/SDK/00040701/C_SDK/Kinematics/ArmKinematics/FXKinematics.cpp#L1394)：

```cpp
FX_MMM44(solve_para->m_Input_IK_TargetTCP, pRobot->m_KineBase.m_InvTool, m_flan);
FX_MMM44(m_flan, pRobot->m_KineBase.m_InvFlange, m_wrist);
```

`FX_MMM44(A, B, C)` 表示 `C = A @ B`。第一行得到 `m_flan`，第二行得到 `m_wrist`。后面要用 **`m_wrist` 最后一列的前三个数**求肩腕距，同时保留 **`m_flan` 左上角 3×3 旋转矩阵**给腕部求朝向。两者不能混用。

未设置工具时，SDK 的工具矩阵为单位阵，输入目标就是法兰位姿。若已经用 `set_tool()` 设置了法兰到夹爪中心的变换，就传夹爪中心位姿，**不要在外面再扣一次夹爪长度**。

### 对照实验：TCP 位置相同，只改朝向

沿用示例工具，腕心到法兰 95 mm，法兰到 TCP 100 mm，两段沿同一方向。此时可以用 `腕心位置 = TCP 位置 − 195 × 工具 Z 轴方向` 快速验算。有侧向偏移或额外旋转时应使用上面的完整矩阵。

![同一 TCP 位置改朝向：水平时肩腕距 400 mm，向下时 626.14 mm 超出外边界](data:image/svg+xml;base64,PHN2ZyB4bWxucz0iaHR0cDovL3d3dy53My5vcmcvMjAwMC9zdmciIHdpZHRoPSIxMDgwIiBoZWlnaHQ9IjQwNiIgdmlld0JveD0iMCAwIDEwODAgNDA2IiByb2xlPSJpbWciIGFyaWEtbGFiZWxsZWRieT0idGl0bGUiPgogIDx0aXRsZSBpZD0idGl0bGUiPiYjMjE1MTY7JiMxOTk2ODsmIzIwMzAxOyYjMzI2MjI7JiM2NTI5MjsmIzIwMDA0OyYjMjAwMTA7JiMyNjM5NzsmIzIxNTIxOzwvdGl0bGU+CiAgPHJlY3Qgd2lkdGg9IjEwODAiIGhlaWdodD0iNDA2IiByeD0iMTIiIGZpbGw9IiNmN2ZhZmMiLz4KICA8ZyBmb250LWZhbWlseT0iTm90byBTYW5zIENKSyBTQywgTWljcm9zb2Z0IFlhSGVpLCBzYW5zLXNlcmlmIiBmaWxsPSIjMTYzNDRkIiBmb250LXNpemU9IjE5Ij4KICAgIDxwYXRoIGQ9Ik01NDAgMjZWMzQyIE0zMCAzNTFIMTA1MCIgc3Ryb2tlPSIjYzlkNmUwIiBzdHJva2Utd2lkdGg9IjIiLz4KICAgIDxnIGZvbnQtc2l6ZT0iMjQiIGZvbnQtd2VpZ2h0PSJib2xkIj4KICAgICAgPHRleHQgeD0iMzUiIHk9IjQ2Ij4mIzIyODQxOyYjMjkyMjY7JiMyNzcwMDsmIzI0MTc5OyYjMjE1MjE7JiMyMTQ5MTsgKCtYKSAmIzE4MzsgJiMyMTQ4NzsmIzM2Nzk4OzwvdGV4dD4KICAgICAgPHRleHQgeD0iNTc1IiB5PSI0NiI+JiMyMjg0MTsmIzI5MjI2OyYjMzE0NDY7JiMzMDQ1MjsmIzIxNTIxOyYjMTk5Nzk7ICgtWikgJiMxODM7ICYjMTk5ODE7JiMyMTQ4NzsmIzM2Nzk4OzwvdGV4dD4KICAgIDwvZz4KICAgIDx0ZXh0IHg9IjM1IiB5PSI4MSIgZmlsbD0iIzE4NjQ5NCI+JiMzMjkzNzsmIzMzMTA5OyYjMzYzMTc7IDQwMCBtbSAmbHQ7IDYwMi4wOCBtbTwvdGV4dD4KICAgIDx0ZXh0IHg9IjU3NSIgeT0iODEiIGZpbGw9IiNhYjQ1MTkiPiYjMzI5Mzc7JiMzMzEwOTsmIzM2MzE3OyA2MjYuMTQgbW0gJmd0OyA2MDIuMDggbW08L3RleHQ+CiAgICA8ZyBmaWxsPSJub25lIiBzdHJva2UtbGluZWpvaW49InJvdW5kIj4KICAgICAgPHBhdGggZD0iTTUyIDI4NUgzMjQgTTU5MiAyODVIOTk2LjYiIHN0cm9rZT0iIzllYWZiZSIgc3Ryb2tlLXdpZHRoPSIyIiBzdHJva2UtZGFzaGFycmF5PSI2IDYiLz4KICAgICAgPHBhdGggZD0iTTUyIDI4NUwxNzQuMiAxMzIuMzVMMzI0IDI4NSIgc3Ryb2tlPSIjMTg2NDk0IiBzdHJva2Utd2lkdGg9IjExIi8+CiAgICAgIDxwYXRoIGQ9Ik0zMjQgMjg1SDM4OC42IE0zODguNiAyNjRWMzA2IE0zODguNiAyNzNINDU2LjYgTTM4OC42IDI5N0g0NTYuNgogICAgICAgICAgICAgICBNOTk2LjYgMTUyLjRWMjE3IE05NzUuNiAyMTdIMTAxNy42IE05ODQuNiAyMTdWMjg1IE0xMDA4LjYgMjE3VjI4NSIKICAgICAgICAgICAgc3Ryb2tlPSIjMDg3NzZjIiBzdHJva2Utd2lkdGg9IjUiLz4KICAgICAgPHBhdGggZD0iTTU5MiAyODVMOTk2LjYgMTUyLjQiIHN0cm9rZT0iI2FiNDUxOSIgc3Ryb2tlLWRhc2hhcnJheT0iOSA2IiBzdHJva2Utd2lkdGg9IjMiLz4KICAgICAgPHBhdGggZD0iTTk2MC45IDEwNy41IEE0MDkuNDEgNDA5LjQxIDAgMCAxIDEwMDEuNDEgMjg1IiBzdHJva2U9IiM1OTczOGEiIHN0cm9rZS13aWR0aD0iMiIgc3Ryb2tlLWRhc2hhcnJheT0iNCA1Ii8+CiAgICAgIDxwYXRoIGQ9Ik04NzIgMTE5SDk2NCBNNDExIDIyN1YyNTEiIHN0cm9rZT0iIzU5NzM4YSIgc3Ryb2tlLXdpZHRoPSIxLjUiLz4KICAgIDwvZz4KICAgIDxnIHN0cm9rZT0iIzE2MzQ0ZCIgc3Ryb2tlLXdpZHRoPSIzIiBmaWxsPSIjZmZmIj4KICAgICAgPGNpcmNsZSBjeD0iNTIiIGN5PSIyODUiIHI9IjkiLz48Y2lyY2xlIGN4PSIxNzQuMiIgY3k9IjEzMi4zNSIgcj0iOSIvPgogICAgICA8Y2lyY2xlIGN4PSIzMjQiIGN5PSIyODUiIHI9IjkiLz48Y2lyY2xlIGN4PSI1OTIiIGN5PSIyODUiIHI9IjkiLz4KICAgICAgPGNpcmNsZSBjeD0iOTk2LjYiIGN5PSIxNTIuNCIgcj0iOSIgc3Ryb2tlPSIjYWI0NTE5Ii8+CiAgICA8L2c+CiAgICA8ZyBmaWxsPSIjMDg3NzZjIj4KICAgICAgPGNpcmNsZSBjeD0iNDU2LjYiIGN5PSIyODUiIHI9IjYiLz48Y2lyY2xlIGN4PSI5OTYuNiIgY3k9IjI4NSIgcj0iNiIvPgogICAgPC9nPgogICAgPGcgdGV4dC1hbmNob3I9Im1pZGRsZSI+CiAgICAgIDx0ZXh0IHg9IjUyIiB5PSIzMjkiPiYjMzI5Mzc7IFM8L3RleHQ+PHRleHQgeD0iMTc0IiB5PSIxMTAiPiYjMzI5MjA7IEU8L3RleHQ+CiAgICAgIDx0ZXh0IHg9IjMxNSIgeT0iMzI5Ij4mIzMzMTA5OyBXPC90ZXh0Pjx0ZXh0IHg9IjM4NyIgeT0iMzI5Ij4mIzI3ODYxOyYjMjA4NDg7IEY8L3RleHQ+CiAgICAgIDx0ZXh0IHg9IjQ2MCIgeT0iMzI5IiBmaWxsPSIjMDg3NzZjIj5UQ1A8L3RleHQ+CiAgICAgIDx0ZXh0IHg9IjE4NCIgeT0iMjY3Ij40MDAgbW08L3RleHQ+CiAgICAgIDx0ZXh0IHg9IjQwNiIgeT0iMjE1IiBmaWxsPSIjMDg3NzZjIj45NSArIDEwMCBtbTwvdGV4dD4KICAgICAgPHRleHQgeD0iNTkyIiB5PSIzMjkiPiYjMzI5Mzc7IFM8L3RleHQ+PHRleHQgeD0iOTk2IiB5PSIzMjkiIGZpbGw9IiMwODc3NmMiPlRDUDwvdGV4dD4KICAgICAgPHRleHQgeD0iMTAwNSIgeT0iMTMwIiBmaWxsPSIjYWI0NTE5Ij4mIzMzMTA5OyBXPC90ZXh0PgogICAgICA8dGV4dCB4PSI5MjgiIHk9IjIyNSI+JiMyNzg2MTsmIzIwODQ4OyBGPC90ZXh0PgogICAgICA8dGV4dCB4PSI3NzYiIHk9IjEyNSIgZmlsbD0iIzUwNjc3YiI+JiMyMjgwNjsmIzM2NzkzOyYjMzAwMjg7IDYwMi4wOCBtbTwvdGV4dD4KICAgICAgPHRleHQgdHJhbnNmb3JtPSJ0cmFuc2xhdGUoNzY4IDIwOCkgcm90YXRlKC0xOC4xNSkiIGZpbGw9IiNhYjQ1MTkiPjYyNi4xNCBtbTwvdGV4dD4KICAgICAgPHRleHQgeD0iNTQwIiB5PSIzODYiIGZpbGw9IiM0MjVmNzYiPlggJiMyMTUyMTsmIzIxNDkxOyYjNjUyOTI7WiAmIzIxNTIxOyYjMTk5Nzg7JiMxMjI5MDsmIzIwMDA0OyYjMjIyNzA7JiMzMDM0MDsgVENQICYjMjAzMDE7JiMzMjYyMjsmIzIyMzQzOyYjMjAwMjY7ICg1OTUsIDAsIDE3NC41KSBtbTwvdGV4dD4KICAgIDwvZz4KICA8L2c+Cjwvc3ZnPgo=)

两次的肩点都是 `S = (0, 0, 174.5)`，TCP 都是 `(595, 0, 174.5)`，坐标单位均为 mm。

| 工具 +Z 指向 | 目标腕心 W | 肩腕距 `‖W − S‖` | 原厂 SDK 离线结果 |
|---|---|---:|---|
| 水平向右 `(1, 0, 0)` | `(400, 0, 174.5)` | 400 mm | IK 成功，选中 `J4 ≈ −103.73°` |
| 竖直向下 `(0, 0, -1)` | `(595, 0, 369.5)` | 626.14 mm | `-1010`，`m_Output_IsOutRange = 1` |

第二种姿态下，腕心必须在抓取点上方 195 mm，肩腕距变成 `√(595² + 195²)`。虽然抓取点没动，腕心已经超过几何外边界。反过来，**在外边界以内只是必要条件**，关节限位或奇异位形仍可能使 IK 失败。

## 3. 检查腕心能否到达，再算肘关节 J4

### 3.1 SDK 拿什么距离判断？

[求解器](https://github.com/splendidsummer/tianji_gento_skye_sdk/blob/main/SDK/00040701/C_SDK/Kinematics/ArmKinematics/FXKinematics.cpp#L1407) 把肩点记作 `pa`，腕心记作 `pb`，两点间的距离记作 `ablen`。下面将原代码中三个坐标分量的重复赋值写成循环：

```cpp
for (int i = 0; i < 3; ++i) {
    pa[i] = pRobot->m_KineBase.m_JointPG[1][i][3];  // 肩点 S
    pb[i] = m_wrist[i][3];                         // 腕心 W
    va2b[i] = pb[i] - pa[i];
}
ablen = FX_Sqrt(va2b[0] * va2b[0] + va2b[1] * va2b[1] + va2b[2] * va2b[2]);
if (ablen + 0.001 >= SPC->cart_len) {
    solve_para->m_Output_IsOutRange = FX_TRUE;
    // 省略标记奇异、回填参考关节和日志
    return FX_FALSE;
}
```

水平目标得到 `va2b = (400, 0, 0)`，通过这一关。竖直目标得到 `va2b = (595, 0, 195)`，在这里提前返回，**还没有求出任何 J4 候选**。

### 3.2 为什么比较的是 602.08 mm，而不是 696 mm？

在 [M6 默认配置](https://github.com/splendidsummer/tianji_gento_skye_sdk/blob/main/%E6%8E%A7%E5%88%B6%E5%99%A8/00040701/cfg_default_040701/GentoSkye-V3.0_M6SC-696-V4.0_00040701.ini) 中，`R.A0` 和 `R.A1` 分别对应左、右臂。下面以 `R.A0` 为例：

| 参数 | 值（mm） | 对应的几何量 |
|---|---:|---|
| `R.A0.L0.DH.D` | 174.5 | 基座 B 到肩点 S 的轴向偏移 |
| `R.A0.L2.DH.D` | 287 | 上臂轴向参数 |
| `R.A0.L3.DH.A` | 18 | 肘部横向偏移 |
| `R.A0.L4.DH.D` | 314 | 前臂轴向参数 |
| `R.A0.FLANGE.D` | 95 | 腕心到法兰的偏移长度 |

零位时，肘点 E 不在肩腕连线上。把偏移放大来看：

```text
                       E
                     / | \
                 L₁ /  |18\ L₂
                   /   |   \
                  S----P----W
                   287   314
```

P 是肘点在肩腕轴上的投影。零位的 `SW = 287 + 314 = 601 mm`，而两段斜边才是参与余弦定理的有效长度。按 [CCS 初始化源码](https://github.com/splendidsummer/tianji_gento_skye_sdk/blob/main/SDK/00040701/C_SDK/Kinematics/ArmKinematics/FXKinematics.cpp#L240)：

$$
L_1 = \sqrt{287^2 + 18^2} \approx 287.56,\qquad
L_2 = \sqrt{314^2 + 18^2} \approx 314.52
$$

$$
d_{\max}=L_1+L_2\approx 602.08\ \mathrm{mm}
$$

这里的 `SPC->cart_len` 是**肩点到腕心**的外边界。容易混淆的 696 mm 是零位时**肩点到法兰**的距离 `287 + 314 + 95`。那 95 mm 在第 2 步已扣除，不能再算进肩腕距。到理论边界时肩、肘、腕三点共线，肘平面不再唯一，所以 SDK 会在边界处拒绝求解。

### 3.3 三角形内角为什么不等于关节角？

设 `d = ‖W − S‖`。三条边已知，先求肘部内角 $\theta=\angle SEW$：

$$
\theta=\arccos\left(\frac{L_1^2+L_2^2-d^2}{2L_1L_2}\right)
$$

在源码中，`ang` 是三角形内角，`FXARM_R2D` 将弧度换成度。数组名虽然叫 `Jv3`，这里存放的是第 **4** 个关节的两个候选角：

```cpp
t = SPC->L1 * SPC->L1 + SPC->L2 * SPC->L2 - ablen * ablen;
ang = FX_ACOS(t / (2.0 * SPC->L1 * SPC->L2)) * FXARM_R2D;
Jv3[0] = SPC->Angt - ang;
Jv3[1] = SPC->Angt + ang - 360;
```

水平示例中 `d = 400 mm`，得到 `θ ≈ 83.14°`。关节编码器的零位与三角形内角的零位不同。SDK 先把偏移换成角度，再求两个分支：

```text
Ang1 = atan2(18, 287) ≈ 3.59°
Ang2 = atan2(18, 314) ≈ 3.28°
Angt = 180° − Ang1 − Ang2 ≈ 173.13°

候选 1：J4 = Angt − θ        ≈   89.99°
候选 2：J4 = Angt + θ − 360° ≈ −103.73°
```

M6 默认配置的 J4 范围是 `[-145°, 60°]`，所以第一组超限，第二组在范围内。这个例子使用接近第二组的参考姿态，实际返回 `J4 ≈ -103.73°`。参见 [J4 求解分支](https://github.com/splendidsummer/tianji_gento_skye_sdk/blob/main/SDK/00040701/C_SDK/Kinematics/ArmKinematics/FXKinematics.cpp#L1447)。

## 4. 确定肘平面，解肩部 J1～J3 和腕部 J5～J7

把手掌贴在桌上，保持手掌的位置和朝向不变，仍能把手肘略微向外抬起。七轴手臂也有类似的自由度。一般非奇异情况下，末端的三个位置约束和三个旋转约束只占用六个自由度，七个关节还剩一个冗余自由度。

从几何上看，肘点到肩点的距离必须是 $L_1$，到腕心的距离必须是 $L_2$。两个球面通常相交成一个圆，圆轴就是肩腕连线。忽略关节限位与碰撞，肘点可以沿圆移动。固定同一个 J4 分支时，肩腕距和肘内角不变。

![固定目标 TCP：侧视图中肘点投影变化，沿肩腕轴看，肘点在圆上移动](data:image/svg+xml;base64,PHN2ZyB4bWxucz0iaHR0cDovL3d3dy53My5vcmcvMjAwMC9zdmciIHdpZHRoPSIxMDgwIiBoZWlnaHQ9IjQwMCIgdmlld0JveD0iMCAwIDEwODAgNDAwIiByb2xlPSJpbWciIGFyaWEtbGFiZWxsZWRieT0idGl0bGUiPgogIDx0aXRsZSBpZD0idGl0bGUiPiYjMjE1MTY7JiMxOTk2ODsgVENQICYjMjAzMDE7JiMyMzAzOTsmIzIzNTQ1OyYjMjQyMTI7JiMxOTk4MTsmIzIxNTE2OyYjMzAzNDA7JiMzMjkyMDsmIzM3MDk2OyYjMjMwMzk7JiMyNDU3Nzs8L3RpdGxlPgogIDxyZWN0IHdpZHRoPSIxMDgwIiBoZWlnaHQ9IjQwMCIgcng9IjEyIiBmaWxsPSIjZjdmYWZjIi8+CiAgPGcgZm9udC1mYW1pbHk9Ik5vdG8gU2FucyBDSksgU0MsIE1pY3Jvc29mdCBZYUhlaSwgc2Fucy1zZXJpZiIgZmlsbD0iIzE2MzQ0ZCIgZm9udC1zaXplPSIxOSI+CiAgICA8cGF0aCBkPSJNNjA2IDI0VjMzNyBNMzAgMzQ4SDEwNTAiIHN0cm9rZT0iI2M5ZDZlMCIgc3Ryb2tlLXdpZHRoPSIyIi8+CiAgICA8ZyBmb250LXdlaWdodD0iYm9sZCIgZm9udC1zaXplPSIyMyI+CiAgICAgIDx0ZXh0IHg9IjMyIiB5PSI0NCI+JiMyMDM5MTsmIzM1MjcwOyYjMjUyMzc7JiMyNDQzMzsgJiMxODM7ICYjMjIyNjY7JiMyMzQ1MDsgVENQJiM2NTI5MjsmIzM2NzE2OyYjMjExNjA7JiMyNTE2MzsmIzMyOTIwOzwvdGV4dD4KICAgICAgPHRleHQgeD0iNjM0IiB5PSI0NCI+JiMyMDE3NDsmIzMzMTA5OyYjMjQ1MTU7JiMzMDQ3NTsmIzIxNTIxOyYjMzI5Mzc7JiMyODg1Nzs8L3RleHQ+CiAgICA8L2c+CiAgICA8ZyBzdHJva2UtbGluZWpvaW49InJvdW5kIiBmaWxsPSJub25lIj4KICAgICAgPHBhdGggZD0iTTQ4IDI4MkgzODQiIHN0cm9rZT0iIzk3YWFiYyIgc3Ryb2tlLXdpZHRoPSIyIiBzdHJva2UtZGFzaGFycmF5PSI2IDYiLz4KICAgICAgPHBhdGggZD0iTTQ4IDI4MkwxOTguOTYgOTMuNDNMMzg0IDI4MiBNODQwIDIwOVYxMDYiIHN0cm9rZT0iIzY0N2Q5MyIgc3Ryb2tlLXdpZHRoPSI0IiBzdHJva2UtZGFzaGFycmF5PSI4IDYiLz4KICAgICAgPHBhdGggZD0iTTQ4IDI4MkwxOTguOTYgMTE4LjdMMzg0IDI4MiIgc3Ryb2tlPSIjMTg2NDk0IiBzdHJva2Utd2lkdGg9IjkiLz4KICAgICAgPHBhdGggZD0iTTM4NCAyODJINDYzLjggTTQ2My44IDI2MVYzMDMgTTQ2My44IDI3MEg1NDcuOCBNNDYzLjggMjk0SDU0Ny44IiBzdHJva2U9IiMwODc3NmMiIHN0cm9rZS13aWR0aD0iNSIvPgogICAgICA8cGF0aCBkPSJNMjEzIDExOUgzMDMgTTIxMiA5M0gzMDMiIHN0cm9rZT0iIzgxOTVhNSIgc3Ryb2tlLXdpZHRoPSIxLjQiLz4KICAgICAgPGNpcmNsZSBjeD0iODQwIiBjeT0iMjA5IiByPSIxMDMiIHN0cm9rZT0iIzY0N2Q5MyIgc3Ryb2tlLXdpZHRoPSIyIiBzdHJva2UtZGFzaGFycmF5PSI3IDUiLz4KICAgICAgPHBhdGggZD0iTTg0MCAyMDlMNzg4LjUgMTE5LjgiIHN0cm9rZT0iIzE4NjQ5NCIgc3Ryb2tlLXdpZHRoPSI1Ii8+CiAgICAgIDxwYXRoIGQ9Ik04NDAgMTU3QTUyIDUyIDAgMCAwIDgxNCAxNjMuOTciIHN0cm9rZT0iIzE4NjQ5NCIgc3Ryb2tlLXdpZHRoPSIyIi8+CiAgICA8L2c+CiAgICA8ZyBzdHJva2U9IiMxNjM0NGQiIGZpbGw9IiNmZmYiIHN0cm9rZS13aWR0aD0iMyI+CiAgICAgIDxjaXJjbGUgY3g9IjQ4IiBjeT0iMjgyIiByPSI5Ii8+PGNpcmNsZSBjeD0iMzg0IiBjeT0iMjgyIiByPSI5Ii8+CiAgICAgIDxjaXJjbGUgY3g9Ijg0MCIgY3k9IjIwOSIgcj0iNyIvPgogICAgICA8Y2lyY2xlIGN4PSIxOTguOTYiIGN5PSI5My40MyIgcj0iNyIgc3Ryb2tlPSIjNjQ3ZDkzIi8+PGNpcmNsZSBjeD0iODQwIiBjeT0iMTA2IiByPSI3IiBzdHJva2U9IiM2NDdkOTMiLz4KICAgIDwvZz4KICAgIDxnIGZpbGw9IiMxODY0OTQiPgogICAgICA8Y2lyY2xlIGN4PSIxOTguOTYiIGN5PSIxMTguNyIgcj0iOCIvPjxjaXJjbGUgY3g9Ijc4OC41IiBjeT0iMTE5LjgiIHI9IjgiLz4KICAgICAgPHRleHQgeD0iMzE0IiB5PSIxMjYiPiYjMzY3MTY7JiMyMTE2MDsmIzIxNTE4OyYjMzAzNDA7JiMzMjkyMDsmIzI4ODU3OzwvdGV4dD4KICAgICAgPHRleHQgeD0iNzYyIiB5PSIxMTYiIHRleHQtYW5jaG9yPSJlbmQiPiYjMzI5MjA7IDMwJiMxNzY7PC90ZXh0PgogICAgPC9nPgogICAgPHRleHQgeD0iMzE0IiB5PSI5OSIgZmlsbD0iIzUyNmI4MSI+JiMyMTQ0MjsmIzMyNzcxOyYjMzI5MjA7JiMyODg1Nzs8L3RleHQ+CiAgICA8Y2lyY2xlIGN4PSI1NDcuOCIgY3k9IjI4MiIgcj0iNiIgZmlsbD0iIzA4Nzc2YyIvPgogICAgPGcgdGV4dC1hbmNob3I9Im1pZGRsZSI+CiAgICAgIDx0ZXh0IHg9IjQ4IiB5PSIzMjciPiYjMzI5Mzc7IFM8L3RleHQ+PHRleHQgeD0iMzg0IiB5PSIzMjciPiYjMzMxMDk7IFc8L3RleHQ+CiAgICAgIDx0ZXh0IHg9IjQ2NCIgeT0iMzI3Ij4mIzI3ODYxOyYjMjA4NDg7IEY8L3RleHQ+PHRleHQgeD0iNTQ4IiB5PSIzMjciIGZpbGw9IiMwODc3NmMiPlRDUDwvdGV4dD4KICAgICAgPHRleHQgeD0iMjEwIiB5PSIyNTciPjQwMCBtbTwvdGV4dD4KICAgICAgPHRleHQgeD0iODQwIiB5PSI4NSIgZmlsbD0iIzUyNmI4MSI+JiMyMTQ0MjsmIzMyNzcxOyYjMzI5MjA7JiMyODg1NzsgMCYjMTc2OzwvdGV4dD4KICAgICAgPHRleHQgeD0iODc0IiB5PSIxNjgiIGZpbGw9IiMxODY0OTQiPjMwJiMxNzY7PC90ZXh0PgogICAgICA8dGV4dCB4PSI4NDAiIHk9IjI0NCI+JiMzMjkzNzsmIzEyMjg5OyYjMzMxMDk7JiMzNzMyNTsmIzIxNTEyOzwvdGV4dD4KICAgICAgPHRleHQgeD0iNTQwIiB5PSIzODIiIGZpbGw9IiM0MjVmNzYiPiYjMjUxNjM7JiMzMjkyMDsmIzMyNDY5OyYjMzI5Mzc7JiMzMzEwOTsmIzM2NzI0OyYjMzY3MTY7JiMyMTE2MDsgMzAmIzE3NjsgJiMxODM7IEo0ICYjMjA4NTE7JiMzMzQxMDsmIzM1MjgyOyYjMTk5ODE7JiMyMTQ2NDsgKC0xMDMuNzMmIzE3NjspPC90ZXh0PgogICAgPC9nPgogIDwvZz4KPC9zdmc+Cg==)

左图灰色虚线是参考姿态，蓝色是转动后的姿态。右图沿肩腕轴观察，肩、腕投影重合，肘点绕它们转动。下面两组角度按本例 CCS 几何推导，对应同一 TCP 位姿，单位为度。它们展示的是**不同肘平面**，并非一次调用返回的两行候选：

| 肘绕肩腕轴的示意转角 | J1 | J2 | J3 | J4 | J5 | J6 | J7 |
|---|---:|---:|---:|---:|---:|---:|---:|
| 0° | 0.00 | -35.09 | 0.00 | -103.73 | 0.00 | 48.82 | 0.00 |
| 30° | -35.44 | -44.88 | 45.12 | -103.73 | -41.25 | 40.68 | 29.75 |

这里的 30° 是几何示意角，不是让 J4 增加 30°，也不是直接写进 `m_Input_IK_ZSPType` 的值。

### 4.1 参考关节决定什么？

`m_Input_IK_RefJoint` 有两个用途：默认情况下帮助确定肘平面；在比较不同候选时，提供希望靠近的关节姿态。

- `ZSPType = 0`（`NEAR_REF`）：由参考 J1～J3 确定第三关节坐标系的 X 轴，作为参考方向。
- `ZSPType = 1`（`NEAR_DIR`）：使用 `m_Input_IK_ZSPPara` 的前三个数作为参考方向。它不是肘点的绝对坐标。

令 `z` 为从肩指向腕心的单位向量，`r` 为参考方向。SDK 用 `y = normalize(z × r)`、`x = normalize(y × z)` 建立参考平面。若 `r` 与 `z` 近似平行，叉积接近零，不能稳定确定平面。参见 [肘平面与零空间策略](https://github.com/splendidsummer/tianji_gento_skye_sdk/blob/main/SDK/00040701/C_SDK/Kinematics/ArmKinematics/FXKinematics.cpp#L1514)。

```cpp
FX_VectCross(va2b_norm, ref_vx, NSP_vy);
FX_VectNorm(NSP_vy);
FX_VectCross(NSP_vy, va2b_norm, NSP_vx);
FX_VectNorm(NSP_vx);
```

本例 `va2b_norm` 指向基座 `+X`。参考关节的前三个角 `[0, -30, 0]°` 使参考方向处在 XZ 平面内，所以手肘也在这个平面中选取。此时还需要比较不同的肩、肘分支。

### 4.2 肩部：把大臂方向分解为 J1～J3

以普通非奇异的 A 分支为例。[构造方向矩阵的代码](https://github.com/splendidsummer/tianji_gento_skye_sdk/blob/main/SDK/00040701/C_SDK/Kinematics/ArmKinematics/FXKinematics.cpp#L2075) 根据肩腕距、两段有效臂长和肘部偏移求出上臂、前臂的轴向，再与肘平面参考方向做叉乘，构造正交坐标轴。三根轴按列组成 `A_M123` 和 `A_M567`。前者描述肩部需要产生的旋转，后者作为腕部补偿的参考。

```cpp
if (FX_Matrix2ZYZ_DGR(A_M123, solve_para->m_DGR1, solve123) == FX_TRUE) {
    FX_DOUBLE j1_a = solve123[0];
    FX_DOUBLE j2_a = -solve123[1];
    FX_DOUBLE j3_a = solve123[2];
    FX_DOUBLE j1_b = j1_a + 180;
    FX_DOUBLE j2_b = -j2_a;
    FX_DOUBLE j3_b = j3_a + 180;
    // 后续比较两组肩角与参考关节的角差
}
```

注意 J2 的负号是这套机械臂的关节方向约定。不同角度组合可能描述同一个旋转。本例选中的肩部角为 `[0, -35.091, 0]°`。

### 4.3 腕部：补足目标法兰朝向

大臂和前臂已经产生了一部分旋转。求解器将 `A_M567` 转置得到 `A_M567_inv`，再乘第 2 步保留的法兰旋转矩阵 `flange`，求出腕部还差多少旋转。下面合并展示 [剩余旋转计算](https://github.com/splendidsummer/tianji_gento_skye_sdk/blob/main/SDK/00040701/C_SDK/Kinematics/ArmKinematics/FXKinematics.cpp#L2233) 和 M6 的 CCS 分支：

```cpp
FX_MMM33(A_M567_inv, flange, A_M567_tran);
// CCS 分支使用 ZYX 分解
FX_Matrix2ZYX(A_M567_tran, solve567);
FX_DOUBLE j5_a = solve567[0];
FX_DOUBLE j6_a = -solve567[1];
FX_DOUBLE j7_a = solve567[2];
```

本例选中的腕部角为 `[0, 48.823, 0]°`。即使 TCP 朝向不变，改变肘平面也会改变前段旋转，所以 J5～J7 往往要一起变。

## 5. 从多组候选中选解，判断返回值

SDK 用 `FX_MinDif_Circle` 计算角度的最短圆周差，例如 `179°` 与 `−179°` 只差 `2°`。肩部和腕部各自比较后，再把它们的角差与 J4 的角差相加，比较 A、B 分支。以下为选解逻辑的等价简写：

```cpp
solve_para->m_OutPut_Result_Num = result_num + result_num_b;
const double errA = min_err123_A + min_err4_A + min_err567_A;
const double errB = min_err123_B + min_err4_B + min_err567_B;
// errA < errB 时把 A 分支写入 m_Output_RetJoint，否则写入 B 分支
```

水平示例产生的 4 组候选中，有的 J1 和 J3 达到 `−180°`，有的 J4 为 `89.99°`。**候选数不是合法解数。** CCS 在选解之后检查各关节上下限和 J6/J7 联合限制，不能假定它会自动回退到另一组可行解。

```python
if not isinstance(result, FX_InvKineSolverParams):
    raise RuntimeError(f"IK 失败，错误码 {result}")
joints = result.m_Output_RetJoint[:]  # 按 J1、J2、…、J7 排列，单位为度
```

此版 Python 接口成功时返回原参数结构，失败时返回整数错误码。不要写 `if result:`，负数也是真值。尤其是竖直向下的例子：底层把参考角复制回输出缓冲区后返回失败；这七个数不能当作逆解。

源码：[肩部角分解](https://github.com/splendidsummer/tianji_gento_skye_sdk/blob/main/SDK/00040701/C_SDK/Kinematics/ArmKinematics/FXKinematics.cpp#L2166) · [腕部角分解](https://github.com/splendidsummer/tianji_gento_skye_sdk/blob/main/SDK/00040701/C_SDK/Kinematics/ArmKinematics/FXKinematics.cpp#L2331) · [候选比较](https://github.com/splendidsummer/tianji_gento_skye_sdk/blob/main/SDK/00040701/C_SDK/Kinematics/ArmKinematics/FXKinematics.cpp#L2633) · [CCS 限位检查](https://github.com/splendidsummer/tianji_gento_skye_sdk/blob/main/SDK/00040701/C_SDK/Kinematics/ArmKinematics/FXKinematics.cpp#L2774)。

## 6. 完整示例：给两个目标 TCP，直接读 IK 结果

先将 [tianji_gento_skye_sdk](https://github.com/splendidsummer/tianji_gento_skye_sdk) 克隆到当前目录（或将下方 `root` 改为本地 SDK 路径），再运行下面的 Python 代码。需要与系统匹配的 `libGentoSDKPY.so`（Linux）以及 NumPy。示例读取默认 INI，调用 `init_single_arm_manual()` 初始化左臂，不调用 `link()`，也不发送任何控制指令。动力学项用零占位，仅用于几何逆解。

```python
import configparser
from pathlib import Path
import sys

import numpy as np

root = Path("tianji_gento_skye_sdk")
sys.path.insert(0, str((root / "SDK/00040701").resolve()))
from PYTHON_SDK.GentoRobot import FX_InvKineSolverParams, GentoRobot

ini = root / "控制器/00040701/cfg_default_040701/GentoSkye-V3.0_M6SC-696-V4.0_00040701.ini"
cfg = configparser.ConfigParser(interpolation=None)
with ini.open(encoding="utf-8-sig") as stream:
    cfg.read_file(stream)


def row(section, keys):
    return [cfg.getfloat("R.A0." + section, key) for key in keys]


def check(code):
    if code != 0:
        raise RuntimeError(f"SDK 初始化或工具设置失败：{code}")


dh_keys = ["Alpha", "A", "D", "Theta"]
dh = [row(f"L{i}.DH", dh_keys) for i in range(7)] + [row("FLANGE", dh_keys)]
limits = ["LimitPos", "LimitNeg", "VelMax", "AccMax"]
pnva = [row(f"L{i}.BASIC", limits) for i in range(7)] + [[0] * 4]
bound = [row("CTRL", [f"BD67{q}{i}" for i in range(3)]) for q in ("PP", "NP", "NN", "PN")]

robot = GentoRobot()
try:
    check(robot.init_single_arm_manual(
        0, cfg.getint("R.A0.BASIC", "Type"), dh, pnva, bound,
        [0] * 3, [0] * 7, [[0] * 3 for _ in range(7)], [[0] * 6 for _ in range(7)],
    ))
    # 初始化后设置法兰到抓取中心的变换。下面两个目标共用同一把夹爪。
    tool = np.eye(4)
    tool[2, 3] = 100.0  # 教学假设，非实机标定
    check(robot.set_tool(0, tool.tolist()))

    rotations = {
        "水平向右": [[0, 0, 1], [0, 1, 0], [-1, 0, 0]],
        "竖直向下": [[-1, 0, 0], [0, 1, 0], [0, 0, -1]],
    }
    for name, rotation in rotations.items():
        target = np.eye(4)
        target[:3, :3] = rotation
        target[:3, 3] = [595, 0, 174.5]
        params = FX_InvKineSolverParams()
        params.m_Input_IK_TargetTCP[:] = target.ravel(order="C").tolist()
        params.m_Input_IK_RefJoint[:] = [0, -30, 0, -100, 0, 45, 0]
        params.m_Input_IK_ZSPType = 0
        result = robot.inverse_kinematics(0, params)
        if not isinstance(result, FX_InvKineSolverParams):
            print(name, "IK 失败:", result, "超范围标志:", params.m_Output_IsOutRange)
            continue
        joints = [round(q, 3) for q in result.m_Output_RetJoint[:]]
        print(name, "候选数:", result.m_OutPut_Result_Num, "关节角(°):", joints)
finally:
    robot.cleanup()
```

预期结果：

```text
水平向右 候选数: 4 关节角(°): [0.0, -35.091, 0.0, -103.732, 0.0, 48.823, 0.0]
竖直向下 IK 失败: -1010 超范围标志: 1
```

第二个目标故意放在工作空间外，出现不可达日志是预期现象。替换成自己的目标时，改 `target[:3, :3]`（朝向）、`target[:3, 3]`（位置，mm）和 `m_Input_IK_RefJoint`（参考角，度），并确认 `tool` 与实际抓取中心一致。

## 7. 解不出来或关节角突变时查什么？

1. **同一位置换朝向后失败**：先按第 2 节算腕心，再判断肩腕距。检查是否错把躯干系当作单臂基座系、错把米当作毫米，或重复扣除了工具偏移。
2. **连续目标之间跳解**：第一帧通常用当前反馈角，下一帧用上一帧成功且检查通过的解。失败时停止沿用该帧的输出。参见 [MoveL 逐点选参考角](https://github.com/splendidsummer/tianji_gento_skye_sdk/blob/main/SDK/00040701/C_SDK/Kinematics/MotionPlanner/FXAxisPln.cpp#L817)。

| 错误码 | 含义与排查方向 |
|---|---|
| `-2` | SDK 建立连接失败。网络可达不代表控制器已应答；这不是 IK 失败。 |
| `-1010` | 目标不可达或奇异。核对基座系、工具偏移、肩腕距和 `m_Output_IsDeg`。 |
| `-1011` | 选中解超限。检查 `m_Output_JntExdTags`、参考姿态及 J6/J7 联合限制。 |

错误码定义见 [FXErrorCode.h](https://github.com/splendidsummer/tianji_gento_skye_sdk/blob/main/SDK/00040701/C_SDK/Common/FXErrorCode.h#L104)。若要确认具体实机是否与默认配置一致，应在控制器连接成功后对照 [SDK 在线初始化读取的参数](https://github.com/splendidsummer/tianji_gento_skye_sdk/blob/main/SDK/00040701/C_SDK/L1Robot/L1Robot.cpp#L7854)，核对 `R.BASIC.SubName`、两臂的 `BASIC.Type`、DH、法兰与限位，并另行确认应用设置的工具变换。
