# 朝向约束与贴地约束的相容性分析

## 1. 符号与约束建模

右手世界系，$z$ 轴为竖轴。单位向量：

- $\mathbf n$：地面法线（水平地面时 $\mathbf n=(0,0,1)$）
- $\mathbf d$：目标方向
- $\mathbf f_0,\mathbf u_0$：角色初始前向与上向（足底法线方向），$\mathbf f_0\perp\mathbf u_0$
- 允许的运动只有绕竖轴的偏航 $R(\theta)=\mathrm{Rot}(z,\theta)$

两条约束：

$$
\begin{aligned}
C_1\;(\text{朝向}) &: R(\theta)\mathbf f_0 = \mathbf d \\
C_2\;(\text{贴地}) &: R(\theta)\mathbf u_0 = \mathbf n
\end{aligned}
$$

## 2. 一般不相容性证明

旋转保持点积。若 $C_1$ 成立，则

$$
\mathbf d\cdot R(\theta)\mathbf u_0
= R(\theta)\mathbf f_0\cdot R(\theta)\mathbf u_0
= \mathbf f_0\cdot\mathbf u_0 = 0 .
$$

再施加 $C_2$，得必要条件

$$
\boxed{\;\mathbf d\cdot\mathbf n = 0\;}
\quad\Longleftrightarrow\quad
\beta := \angle(\mathbf d,\mathbf n) = 90^\circ .
$$

**水平地面、直立角色**（$\mathbf u_0=\mathbf n=\mathbf z$，$\mathbf f_0$ 水平）时该条件也是充分的：

- $C_1$ 两边点乘 $\mathbf z$：$\mathbf d\cdot\mathbf z = (R(\theta)\mathbf f_0)\cdot\mathbf z = \mathbf f_0\cdot\mathbf z = 0$，即 $\mathbf d$ 必须水平；
- 一旦 $\mathbf d$ 水平，$\mathbf f_0$ 与 $\mathbf d$ 同在水平面内，必存在一个平面内旋转角同时满足 $C_1$，而 $R(\theta)\mathbf u_0=R(\theta)\mathbf z=\mathbf z=\mathbf n$ 使 $C_2$ 自动成立。

设目标仰角为 $\varepsilon$（$\mathbf d$ 与水平面的夹角），则 $\beta=90^\circ-\varepsilon$，故

$$
\boxed{\text{两约束相容}\iff \beta=90^\circ\iff \varepsilon=0}
$$

目标带任何非零仰角时 $\mathbf d\cdot\mathbf z=\sin\varepsilon\neq0$，方程对 $\theta$ 无解。$\beta=90^\circ$ 是零测集条件，**两约束一般不相容，相容性只取决于 $\beta=\angle(\mathbf d,\mathbf n)$**。

注意一个对偶事实：贴地约束本身在 yaw 下恒成立（$R(\theta)\mathbf z=\mathbf z$）——正是"yaw 不动上向"保证了脚不离地，也正是它使角色无法向带仰角的目标倾斜对齐。

### 通用情形（斜坡 / 非直立）

yaw 保持向量与 $\mathbf z$ 的夹角，故可行性还要求：

1. $\angle(\mathbf u_0,\mathbf z)=\angle(\mathbf n,\mathbf z)$（贴地方程有解的必要条件）；
2. $\mathbf d\cdot\mathbf z=\mathbf f_0\cdot\mathbf z$（朝向方程有解的必要条件）；
3. $\mathbf d\cdot\mathbf n=0$（正交性保持）。

直立角色上斜坡时 $\mathbf u_0=\mathbf z$ 而 $\mathbf n\neq\mathbf z$，条件 1 直接失败：**任何 yaw 都无法贴地**，必须引入足踝 IK 或骨盆倾斜。脚本对 20° 斜坡做全周扫描，最小残差平方和 $3.64\times10^{-3}>0$，贴地偏差恒等于坡度 20°，数值上确认无解。

## 3. 相容时的解

$\beta=90^\circ$ 时，

$$
\boxed{\theta^* =
\operatorname{atan2}(d_y,d_x)-\operatorname{atan2}(f_{0y},f_{0x})}
$$

归一化到 $[0,360^\circ)$。此时朝向偏差 $\delta^*=0$，贴地误差为 0。

## 4. 不相容时的最小偏离折中角

策略：**贴地约束严格保留**（yaw 下它本就恒成立），最小化朝向偏差
$\delta(\theta)=\angle(R(\theta)\mathbf f_0,\mathbf d)$。取 $\mathbf f_0=(1,0,0)$，令目标方位角为 $\alpha$，则

$$
\cos\delta = R(\theta)\mathbf f_0\cdot\mathbf d
= \cos\theta\,d_x+\sin\theta\,d_y
= \cos\varepsilon\cos(\theta-\alpha),
$$

在 $\theta=\alpha$ 处取最大。一般形式与相容式同形：

$$
\boxed{\theta^* =
\operatorname{atan2}(d_y,d_x)-\operatorname{atan2}(f_{0y},f_{0x})}
$$

即把前向转到**目标方向的水平投影**方向（水平投影为零，即 $\mathbf d\parallel\mathbf z$ 时退化为任意角皆最优，偏差恒为 $90^\circ$）。

### 偏离量

$$
\cos\delta^* = \cos\varepsilon = |\sin\beta|
\quad\Longrightarrow\quad
\boxed{\delta^* = |\varepsilon| = |90^\circ-\beta|}
$$

折中角保证贴地误差为 0，代价是朝向残留偏差 $\delta^*$。

### 反向选择：强行精确对齐时的贴地偏离

若要求 $\delta=0$，任何满足 $R'\mathbf f_0=\mathbf d$ 的旋转都使上向落到与 $\mathbf d$ 垂直的锥面上，其相对 $\mathbf n$ 的最小倾角同样是 $\delta^*$。设髋高 $H$（格），足底法线倾斜 $\delta^*$ 造成的最小离地高度为

$$
h = H\bigl(1-\cos\delta^*\bigr).
$$

$H=4$ 格时，超两格的判据：

$$
h>2\iff \cos\delta^*<\tfrac12\iff \delta^*>60^\circ
\iff |\varepsilon|>60^\circ\iff \beta<30^\circ .
$$

## 5. 参考朝向比对（数值结果）

场景：$\mathbf n=\mathbf u_0=(0,0,1)$，$\mathbf f_0=(1,0,0)$，$H=4$ 格；剩余角
$\rho=(\theta^*-r)\bmod 360^\circ$，单位度，严格落在 $[0,360^\circ)$。

### A 组：水平目标（相容，$\beta=90^\circ$）

| 参考 yaw $r$ | 方位 $\alpha$ | 仰角 $\varepsilon$ | $\beta$ | 相容性 | 折中角 $\theta^*$ | 剩余角 $\rho$ | 偏差 $\delta^*$ | 精确对齐离地 |
|---:|---:|---:|---:|:---:|---:|---:|---:|---:|
| 10° | 0° | 0° | 90.00° | 相容 | 0.00° | 350.00° | 0.00° | 0.000 格 |
| 90° | 215° | 0° | 90.00° | 相容 | 215.00° | 125.00° | 0.00° | 0.000 格 |
| 180° | 330° | 0° | 90.00° | 相容 | 330.00° | 150.00° | 0.00° | 0.000 格 |
| 300° | 90° | 0° | 90.00° | 相容 | 90.00° | 150.00° | 0.00° | 0.000 格 |

### B 组：带仰角目标（不相容）

| 参考 yaw $r$ | 方位 $\alpha$ | 仰角 $\varepsilon$ | $\beta$ | 相容性 | 折中角 $\theta^*$ | 剩余角 $\rho$ | 偏差 $\delta^*$ | 精确对齐离地 |
|---:|---:|---:|---:|:---:|---:|---:|---:|---:|
| 0° | 40° | +30° | 60.00° | 不相容 | 40.00° | 40.00° | 30.00° | 0.536 格 |
| 150° | 120° | −45° | 135.00° | 不相容 | 120.00° | 330.00° | 45.00° | 1.172 格 |
| 100° | 250° | +60° | 30.00° | 不相容 | 250.00° | 150.00° | 60.00° | 2.000 格（临界，不标） |
| 300° | 300° | +75° | 15.00° | 不相容 | 300.00° | 0.00° | 75.00° | **2.965 格 ★超两格** |

标注规则：精确对齐的最小离地严格超过 2 格才标出；$\varepsilon=60^\circ$ 恰好 2.000 格属临界不标，$\varepsilon=75^\circ$（$\beta=15^\circ$）为唯一超标朝向。脚本中所有闭式结果均通过 0.05° 步长全周暴力扫描交叉校验。
