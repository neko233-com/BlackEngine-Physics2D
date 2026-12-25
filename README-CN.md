# BlackEngine-Physics2D

面向游戏可玩性的 2D 刚体物理库，纯 Wang 实现，不依赖引擎。定位是「愤怒的小鸟级手感」：
鸟、猪、木板、木箱、斜坡、跷跷板、地面，够用就好。软体、布料、带马达的关节不属于这里。

## 能力

- **两种形状**：圆 + 带旋转的矩形（真旋转，不是 AABB 近似）。
- **顺序冲量求解器**，库仑摩擦 + 弹性恢复。
- **顶点推导的接触流形**：平面接触给两个接触点，箱子才真的能叠，而不是单点摇晃。
- **分离式位置修正**（带穿透容差）：不下沉，也不会像 Baumgarte 那样给系统注能。
- **位移判定的休眠**：静止的堆叠约 0.6 s 后彻底不耗 CPU。
- **X 轴扫掠宽相** + 稳定插入排序，完全确定性。
- **完整刚体旋转**，按形状算转动惯量（圆盘 ½mr²，矩形 m(w²+h²)/12）。
- **固定步长 + 累加器**：30 / 60 / 144 fps 物理结果一致。
- **游戏查询**：射线、点选、AABB 查询、径向爆炸、动能探针、每个接触的撞击速度（打击强度）。
- **距离关节**：绳子 / 弹弓锚点 / 单摆。
- **弹道工具**：`PredictArc` 瞄准预览、`AimAt` 直接算出命中目标的发射速度、`SlingshotVelocity` 拉弓释放。
- **关卡工具**：`SpawnStack`、`SpawnPyramid`。

## 快速上手

```wang
import "BlackEngine-Physics2D/src/Lib.wang" as phys;

fn main() {
    let w = phys.NewWorld();          // 重力 (0, -9.81)，Y 轴向上
    w.AddGround(0.0, 50.0);           // 地面顶面在 y = 0

    let pig = w.AddCircle(6.0, 3.0, 0.4, 2.0);
    w.SetBodyRestitution(pig, 0.3);
    let bird = w.AddCircle(-8.0, 3.0, 0.35, 1.5);

    let v = phys.SlingshotVelocity(-8.0, 3.0, -10.0, 2.5, 9.0, 2.0);
    w.SetVelocity(bird, v.Get(0), v.Get(1));

    var t = 0;
    while (t < 240) {
        w.Step(1.0 / 60.0);           // 内部有累加器
        t += 1;
    }
    Io.Println("猪在 " + ToString(w.PosX(pig)) + ", " + ToString(w.PosY(pig)));
}
```

刚体用整数 id 访问。`Body` 引用不能从世界里带出来（Wang 禁止借用逃逸），所以读写都走 World：

```wang
w.PosX(id); w.PosY(id); w.VelX(id); w.VelY(id); w.AngleOf(id); w.SpeedOf(id);
w.SetVelocity(id, vx, vy); w.SetPosition(id, x, y); w.ApplyImpulseTo(id, ix, iy);
w.SetBodyFriction(id, 0.9); w.SetBodyRestitution(id, 0.6); w.IsSleeping(id);
```

## 接触就是玩法数据

每步重建接触表，`Impact` 是首次接触时的接近速度，可直接用来选撞击音效、喷灰尘、算伤害：

```wang
var i = 0;
while (i < w.ContactCount()) {
    let c = w.ContactAt(i);
    if (c.Impact > 6.0) { PlayCrash(c.PX, c.PY); }
    i += 1;
}
```

## 接引擎（`src/Adapter.wang`）

| 函数 | 输出 |
| --- | --- |
| `PackTransforms(w)` | 每个刚体 5 个 float：`x,y,angle,awake,static`，下标 = 刚体 id |
| `PackVelocities(w)` | 每个刚体 3 个 float：`vx,vy,angVel` |
| `PackImpacts(w, minImpact)` | 撞击强度超过阈值的接触：`A,B,nx,ny,depth,impact` |

## 实测开销（AOT，Apple 芯片，`bench/Bench.wang`）

60 Hz 固定步长、8 次迭代、每场景 300 步：

| 场景 | 刚体数 | 活跃接触 | ms/步 |
| --- | --- | --- | --- |
| 金字塔 10 层 | 56 | 93 | 0.17 |
| 金字塔 12 层 | 79 | 200 | 0.30 |
| 40×8 木箱墙，正在沉降 | 321 | 1,244 | 1.75 |
| 40×8 木箱墙，全部旋转 | 321 | 1,215 | 1.71 |
| 900 个圆/箱混合 | 901 | 2,631 | 5.84 |

真实关卡 80–150 个刚体，即 **0.2–0.5 ms/步**，约占 60 fps 单帧的 3%。
超过 12 层的深堆叠能稳住但不会休眠，因为求解器还没做 warm starting —— 这是 0.1.0 的已知边界。

复现：

```
wang build-bin -o /tmp/bp bench/Bench.wang && /tmp/bp/blackengine-physics2d
```

## 可调参数（`pub let`，调用侧可覆盖）

| 常量 | 默认 | 含义 |
| --- | --- | --- |
| `SLOP` | 0.005 | 允许的穿透量，超过才修正 |
| `CORRECTION` | 0.35 | 每步修正的穿透比例 |
| `REST_THRESHOLD` | 0.6 | 低于该接近速度不再弹跳 |
| `SLEEP_TIME` | 0.6 | 静止多少秒后休眠 |
| `SLEEP_MOVE` | 0.08 | 该时间窗内允许的总位移 |
| `WAKE_SPEED` | 0.6 | 邻居多快才能唤醒沉睡刚体 |
| `MAX_SPEED` / `MAX_ANGVEL` | 120 / 40 | 防穿透上限 |

每个世界还可调：`w.Iterations`、`w.FixedDt`、`w.MaxSubSteps`、`w.SleepEnabled`。

## 测试

```
wang test      # 21 个用例：自由落体、静止、弹跳、堆叠、摩擦、静态体、
               # 旋转矩形接触、射线命中/未命中、查询、爆炸、撞击强度、
               # 距离关节、弹道、弹弓、金字塔、帧率无关、确定性重放、移除
```

## 这个库踩到的 Wang 约束

- 函数参数是只读借用，改状态只能走 `self`：冲量写入做成 `Body.ContactImpulse(...)`，
  而不是一个同时写两个刚体的自由函数。
- 列表元素不能从持有者里返回（`E_BORROW_ESCAPE`），所以对外只给 id 访问器。
- `let` 不可重新赋值，所有可变局部变量用 `var`。
- `Math.Cos/Sin` 如果在每个接触里算会吃满宽相；姿态在刚体上缓存 `CA`/`SA`。

## 许可

MIT。

## 网络同步 / 确定性

`src/Net.wang` 与 3D 层对齐：`Snapshot(w)` / `Restore(w, snap)` 每个刚体 8 个值（`x, y, angle, vx, vy, angVel, sleeping, sleepTimer`），`StateHash(w)` 基于 1e-4 量化网格，`CmdQueue` 提供 `PushImpulse` / `PushHit` 与 `ApplyAt(w, step)`，以及 `Resim(w, snap, cmds, from, to)`。

契约与 3D 相同：固定 `dt`、刚体 id 稳定、步进里没有 wall clock 与 RNG、接触顺序稳定。

2D 多一条注意：求解器每步会调 `Math.Sin/Cos` 刷新旋转缓存，arm64 native 与 wasm 的末位可能不同。要做到跨平台逐位一致，应改成存 `cos/sin` 做增量旋转，不再从角度重新求三角——挂点在 `src/Lib.wang` 的旋转缓存。在此之前：同二进制同平台可复现，`StateHash` 会在双方分叉的那一刻告诉你。
