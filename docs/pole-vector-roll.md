# 两骨 IK 的滚动自由度与极向量

## 0. 记号与几何设定

| 符号 | 含义 |
|---|---|
| $S$ | 肩关节（链根）世界坐标 |
| $T$ | 目标点（腕/末端）世界坐标 |
| $E$ | 肘关节世界坐标，待求 |
| $a=\lVert E-S\rVert$ | 上臂长，固定 |
| $b=\lVert T-E\rVert$ | 前臂长，固定 |
| $d=\lVert T-S\rVert$ | 肩到目标距离 |
| $\mathbf n=(T-S)/d$ | 连线 $ST$ 的单位方向 |
| $P$ | 极向量（pole vector，世界空间方向，锚定在 $S$） |

可达条件：$\lvert a-b\rvert\le d\le a+b$。本文只讨论严格内部 $\lvert a-b\rvert<d<a+b$；边界情形在第 4 节单独说明。

---

## 1. 证明一：给定目标点后恰剩一个绕连线的自由度

### 1.1 约束计数

未知量是肘点 $E\in\mathbb R^3$，共 3 个自由度。两根骨长给出两个标量约束：

$$
\lVert E-S\rVert^2=a^2,\qquad \lVert T-E\rVert^2=b^2.
$$

两个约束独立（在可达内部，两球心距 $d>0$ 且两球面既不重合也不内切/外切），故解流形维数为

$$
3-2=1.
$$

即解是一条一维曲线，而不是离散点。

### 1.2 这条曲线是一个圆，参数是绕连线的转角

两式相减消去 $\lVert E\rVert^2$（把 $S$ 平移到原点不损失一般性）：

$$
\lVert E-T\rVert^2-\lVert E\rVert^2=b^2-a^2
\;\Longrightarrow\;
-2E\cdot T+d^2=b^2-a^2.
$$

代入 $T=d\mathbf n$，得到 $E$ 在连线方向上的投影被唯一钉死：

$$
E\cdot\mathbf n=h,\qquad
h=\frac{a^2-b^2+d^2}{2d}.
$$

所以 $E$ 必落在过点 $C=S+h\mathbf n$、垂直于 $\mathbf n$ 的平面内。再代回球方程：

$$
\lVert E-S\rVert^2=\underbrace{h^2}_{(E\cdot\mathbf n)^2}+\lVert E-(E\cdot\mathbf n)\mathbf n\rVert^2=a^2,
$$

于是平面内到 $C$ 的距离也被钉死：

$$
\lVert E-C\rVert=R,\qquad R=\sqrt{a^2-h^2}.
$$

**结论：肘点的全部可行解构成一个圆**——圆心 $C=S+h\mathbf n$ 在连线 $ST$ 上，圆面垂直于连线，半径 $R$。该圆的自然参数就是绕轴 $\mathbf n$ 的转角 $\varphi$：

$$
E(\varphi)=C+R\bigl(\cos\varphi\,\mathbf e_1+\sin\varphi\,\mathbf e_2\bigr),
$$

其中 $(\mathbf e_1,\mathbf e_2,\mathbf n)$ 是任一右手正交基（$\mathbf e_1\times\mathbf e_2=\mathbf n$）。目标点只确定了这个圆，**转多少由 $\varphi$ 决定，目标点本身不提供任何关于 $\varphi$ 的信息**——这正是"肘部能绕目标轴转一圈，转多少没人定"的数学表述。

### 1.3 极向量唯一确定该自由度

极向量是一个世界空间方向 $P$。把它分解为沿轴和垂直于轴两部分：

$$
P=P_\parallel+P_\perp,\qquad
P_\parallel=(P\cdot\mathbf n)\mathbf n,\qquad
P_\perp=P-(P\cdot\mathbf n)\mathbf n.
$$

沿轴部分 $P_\parallel$ 与圆平面正交，对"选圆周上哪个点"毫无作用；真正承载方向信息的是 $P_\perp$。只要 $P_\perp\ne 0$，它就在圆平面内给出**唯一的一个方向** $P_\perp/\lVert P_\perp\rVert$，从而在圆周上指出唯一一点。因此在非退化情形下，一个极向量唯一确定剩下的这一个自由度。

---

## 2. 证明二：极向量与肘部滚动角一一对应

### 2.1 滚动角的定义与正、反映射

约定滚动角 $\varphi$ 为绕 $\mathbf n$（$S\to T$ 方向）的右手螺旋转角，零滚动对应 $\mathbf e_1$ 方向，范围 $(-180°,180°]$。

- **正向（滚动角 → 方向）**：圆平面内的横向方向为
  $$\mathbf u(\varphi)=\cos\varphi\,\mathbf e_1+\sin\varphi\,\mathbf e_2.$$
- **反向（方向 → 滚动角）**：对圆平面内任一非零向量 $\mathbf d$，利用 $\mathbf e_1,\mathbf e_2$ 的正交性，
  $$\mathbf d\cdot\mathbf e_1=\lVert\mathbf d\rVert\cos\varphi,\qquad
    \mathbf d\cdot\mathbf e_2=\lVert\mathbf d\rVert\sin\varphi.$$

### 2.2 由极向量算滚动角的式子

先剥掉轴向分量，再用双参数反正切：

$$
\boxed{\;\mathbf d=P-(P\cdot\mathbf n)\mathbf n,\qquad
\varphi=\operatorname{atan2}\!\bigl(\mathbf d\cdot\mathbf e_2,\ \mathbf d\cdot\mathbf e_1\bigr)\;}
$$

输出弧度，换算成度乘 $180/\pi$。`atan2` 同时给出正弦与余弦，自动落在 $(-\pi,\pi]$ 且无需先归一化 $\mathbf d$（缩放不影响两参数的比值）。

等价地，它就是把 $\mathbf d$ 与 $\mathbf e_1$ 的有向夹角绕轴 $\mathbf n$ 量出来：

$$
\varphi=\operatorname{atan2}\bigl((\mathbf e_1\times\mathbf d)\cdot\mathbf n,\ \mathbf e_1\cdot\mathbf d\bigr).
$$

### 2.3 一一对应

非退化时 $\mathbf d\ne 0$，记其极角为 $\beta=\operatorname{atan2}(\mathbf d\cdot\mathbf e_2,\mathbf d\cdot\mathbf e_1)$。

- **极向量 → 滚动角**：上式直接给出 $\varphi=\beta$。
- **滚动角 → 极向量**：给定 $\varphi$，取 $P=\cos\varphi\,\mathbf e_1+\sin\varphi\,\mathbf e_2$（再加任意轴向分量不影响结果）即可还原。

两个方向互为逆映射，且 $\beta\mapsto(\cos\beta,\sin\beta)$ 是角度模 $2\pi$ 与单位圆之间的标准双射：不同的滚动角（模 $360°$）给出不同的平面方向，不同的平面方向给出不同的角。故**极向量的横向方向与肘部滚动角一一对应**。极向量的长度、以及沿连线的分量都不参与映射——只有横向方向有意义。

测试 `TestRollBijection` 对 $(-180°,180°]$ 做 360 点扫描，验证往返误差为零且反算单调无重复。

### 2.4 由肘点反算滚动角（独立的第二条路径）

实际肘点 $E$ 满足 $E-C\perp\mathbf n$，故直接取

$$
\boxed{\;\varphi_E=\operatorname{atan2}\!\bigl((E-C)\cdot\mathbf e_2,\ (E-C)\cdot\mathbf e_1\bigr).\;}
$$

两条路径用的是同一个 `atan2` 公式，只是输入向量的来源不同：一个来自极向量投影，一个来自实际几何位置。这正是第 5 节交叉比对的基础。

---

## 3. 退化情形

### 3.1 极向量与连线平行（题目指定的退化）

当 $P\parallel\mathbf n$（同向或反向，即夹角 $0°$ 或 $180°$）时，

$$
\mathbf d=P-(P\cdot\mathbf n)\mathbf n=\mathbf 0,
$$

横向分量消失，$\mathbf d\cdot\mathbf e_1=\mathbf d\cdot\mathbf e_2=0$，`atan2(0,0)` 无定义。几何上，极向量完全躺在转轴上，对绕轴的转动不提供任何参考方向——**滚动角在该点不可定义**，任何 $\varphi$ 都与这个极向量相容，一一对应破裂。

工程上不会只等严格平行才处理。用横向相对能量

$$
\rho=\frac{\lVert P_\perp\rVert}{\lVert P\rVert}=\sqrt{1-(P\cdot\mathbf n)^2/\lVert P\rVert^2}
$$

度量平行程度，设阈值 $\varepsilon$（实现取 $\rho\le\varepsilon$ 即判退化并返回 `NaN`）。数值上还有放大关系：若横向分量被幅度为 $\delta$ 的噪声污染，则滚动角误差约为

$$
\Delta\varphi\sim\frac{\delta}{\lVert P_\perp\rVert},
$$

$\lVert P_\perp\rVert$ 越小误差越大，趋近平行时发散。这解释了第 5 节组 3 为何在同样噪声下失稳。测试 `TestStrictParallelIsDegenerate` 覆盖严格平行，`TestNearParallelThresholdGuard` 覆盖阈值守卫。

### 3.2 边界几何：完全伸直与完全对折（附带说明）

当 $d=a+b$（伸直）或 $d=\lvert a-b\rvert$（对折）时，$R=\sqrt{a^2-h^2}=0$，肘圆缩成连线 $ST$ 上的一个点。此时连"绕连线转"的载体都不存在，滚动自由度本身退化，`ElbowGeometry` 直接报错。这与极向量无关：任何极向量都救不回一个零半径的圆。

---

## 4. 参考基 $(\mathbf e_1,\mathbf e_2)$ 怎么定

滚动角的数值依赖零滚动参考方向。实现中取一个不与 $\mathbf n$ 平行的世界轴（默认 $z$ 轴，$\lvert\mathbf n\cdot z\rvert>0.9$ 时改用 $y$ 轴），Gram–Schmidt 正交化：

$$
\mathbf e_1=\frac{\mathbf r-(\mathbf r\cdot\mathbf n)\mathbf n}
{\lVert\mathbf r-(\mathbf r\cdot\mathbf n)\mathbf n\rVert},
\qquad
\mathbf e_2=\mathbf n\times\mathbf e_1.
$$

基一旦固定，滚动角在整条求解过程中保持确定且可复现；更换参考基只相当于给所有滚动角加一个常数偏置，不影响一一对应关系。

---

## 5. 三组极向量比对实验

### 5.1 实验设置

- 肩 $S=(0,0,0)$，目标 $T=(0,0,1.6)$，$a=b=1.0$（可达内部，$d=1.6<2$）。
- 解得圆心 $C=(0,0,0.8)$，半径 $R=0.6$，$\mathbf n=(0,0,1)$；参考基 $\mathbf e_1=(0,1,0)$、$\mathbf e_2=(-1,0,0)$。
- 三个目标滚动角：$35°$、$-120°$、$60°$。
- 三组极向量（横向方向按各自目标滚动角在 $\mathbf e_1/\mathbf e_2$ 平面内构造）：
  1. **组 1**：纯横向，与连线夹角 $90°$；
  2. **组 2**：横向为主、带小轴向分量，夹角 $73.3°$；
  3. **组 3**：横向分量仅 $10^{-6}$ 量级、轴向 $O(1)$，与连线夹角约 $0.00006°$，**近平行**。
- 每条路径独立计算：极向量路径 $\varphi_P$ 用第 2.2 节式子；肘点路径 $\varphi_E$ 先由目标滚动角生成肘点再用第 2.4 节式子反算。
- 第二段给极向量与肘点各加 $10^{-7}$ 量级确定性扰动，模拟测量/求解误差；一致性容差 $0.1°$。

### 5.2 精确构造结果（无噪声）

| 组 | 极向量与连线夹角 | 极向量滚动角 | 肘点反算滚动角 | 真值 | 差值 |
|---|---|---|---|---|---|
| 1 | 90.00000° | 35.000000° | 35.000000° | 35° | 0 |
| 2 | 73.30076° | −120.000000° | −120.000000° | −120° | 0 |
| 3 | 0.00006° | 60.000000° | 60.000000° | 60° | 0 |

三组在机器精度内完全一致，公式的等价性与一一对应得到验证（对应 `TestPoleRollThreeGroups` 第一段、`TestRollBijection`）。

### 5.3 带噪声结果（扰动幅度 $10^{-7}$）

| 组 | 退化标志 | 极向量滚动角 | 肘点反算 | 两路径差 | 对真值误差 | 判定 |
|---|---|---|---|---|---|---|
| 1 | 否 | 35.0000° | 35.0000° | 0.0000° | 0.0000° | 一致 |
| 2 | 否 | −120.0000° | −120.0000° | 0.0000° | 0.0000° | 一致 |
| 3 | 否（阈值 1e-9 下） | 58.7099° | 60.0000° | **1.2900°** | **1.2901°** | **不一致，标记** |

- 组 1、2 横向分量 $O(1)$，$10^{-7}$ 扰动被压到 $10^{-7}\,\text{rad}$ 量级，远在容差内。
- **组 3 被标记**：横向分量只有 $10^{-6}$，同样的 $10^{-7}$ 噪声带来约 $1.29°$ 的滚动角误差，放大倍数与 $\delta/\lVert P_\perp\rVert$ 的预测吻合。它在严格数学意义上尚未退化（$\rho\approx10^{-6}>0$，精确数据下仍能还原 $60°$），但数值上已不可用；把工程阈值提到 $\varepsilon=10^{-5}$ 时该组被 `RollFromPole` 直接判为退化（见 `TestNearParallelThresholdGuard`）。
- 完全平行（$\rho=0$）时函数返回 `NaN` 与退化标志，不产生任何角度。

---

## 6. 代码对应

| 数学对象 | 实现位置 |
|---|---|
| 肘圆参数 $C,R,\mathbf n,\mathbf e_1,\mathbf e_2$ | `ElbowGeometry`（`internal/ik/pole.go`） |
| 肘点参数化 $E(\varphi)$ | `ElbowCircle.ElbowAt` |
| 统一反算 $\operatorname{atan2}(\mathbf d\cdot\mathbf e_2,\mathbf d\cdot\mathbf e_1)$ | `ElbowCircle.RollFromDir` |
| 极向量 → 滚动角（含投影与退化阈值） | `ElbowCircle.RollFromPole` |
| 肘点 → 滚动角 | `ElbowCircle.RollFromElbow` |
| 平行程度 | `ElbowCircle.PoleAngle` |
| 三组比对 / 双射 / 退化测试 | `internal/ik/pole_test.go` |
