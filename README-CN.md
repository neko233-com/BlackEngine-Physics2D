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

空间层也在这个表里（渲染与玩法挂在同一个 world 上）：

| `ApplyBroadphase(w, kind, cell)` | -：按玩法配置选 SAP（`0`）或网格（`1`）；`cell <= 0` 按场景范围自动推 |
| `PackAOI(ao, viewer, near, far)` | 单观察者可见集合，`id, lod` 对（`STRIDE_AOI_VIEW = 2`），直接喂渲染 |
| `PackRange(ao, x, y, r)` | 半径内 id（`STRIDE_RANGE = 1`），按 id 排序——联机取「前 N 个」每端一致 |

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


## 空间索引 / AOI / broadphase 选择

`src/Spatial.wang` 与 `src/AOI.wang` 是割草类万人同屏能扛住的原因：均匀网格 + 半邻域配对、松散四叉树、以及增量 enter/leave 的 AOI 服务。

- `Grid2D`：每步重建，CSR 布局（计数排序两趟）。每个刚体只登记在**质心所在的那一格**，`Build` 会把格边长放大到不小于最大的非巨型体 extent；`Pairs()` 只扫**半邻域**（本格 `j > i`，加上右、上左、上、上右共 5 组），因此一对只可能由唯一格对产出，无需去重。`extent > 8 x cell` 的巨型体（地面、墙）进 `Big` 列表显式配对：Big 对每个接触的 small、Big 对 Big 只算一次。
- `QuadTree2D`：在 fat AABB 上的松散四叉树，提供 `QueryRect` / `QueryCircle` / `Nearest(x, y, k)`，用于嘲讽半径、连锁闪电、最近敌人选取这类范围查询。
- `AOI2D`：实体 + 观察者。`UpdateViewer` 用两个 stamp 数组维护 `Visible / Enter / Leave`，一 tick 的代价是 O(可见数) 而不是 O(实体数 log 实体数)；`LodOf(v, id, near, far)` 返回 2/1/0 表示近/远/剔除，可直接驱动渲染降级。

`src/Lib.wang` 把 broadphase 做成可选：

```wang
w.SetBroadphase(p.BROAD_GRID);   // 默认是 BROAD_SAP
w.SetBroadphaseCell(1.0);        // 0 或负数 = 按场景自动
```

网格**故意不做默认**：它会改变接触顺序，从而改变 `Net.wang` 的 lockstep 结果。切换本身是确定性决定，开局设一次，所有端结果一致。

实测（AOT，Apple 芯片，`bench/Spatial.wang`，`wang build-bin`）：

| 场景 | 结果 |
| --- | --- |
| 10k 单位，r 0.5，1 m 间距 | 10201 格，build 2 ms，pairs 5 ms，39402 对 |
| 50k 单位，同间距 | 50624 格，build 9 ms，pairs 15 ms，198659 对 |
| 10k 单位，稀疏（10 m） | build 1 ms，pairs 2 ms |
| 四叉树 10k 插入 | 10 ms；1000 次矩形查询 10 ms（47410 命中） |
| AOI 10k 实体 x 200 观察者，r 20 m | 索引 1 ms，首 tick 14 ms，稳定 16 ms，平均可见 1099 |
| AOI 50k 实体 x 200 观察者，r 20 m | 索引 3 ms，首 tick 14 ms，稳定 17 ms，平均可见 1220 |

AOI 那两行要按「每个可见实体」读，而不是「每个实体」：代价是 `观察者数 x 可见数`。半径覆盖了整个场景（人人可见所有人）天然是最坏情况，3D bench 里专门留了这么一档。同一场景下 **不要** 用 `ContactCount()` 比较 SAP 与网格：box-box 是两点流形、访问顺序也不同，应比较 pair 集合（测试里就是这么验的）。

### 网格宽相的一个细节（`Pad`）

选显式小 cell 时：巨型体（地面、墙）不登记在任何格子里，小体按质心入格。所以巨型体的扫描范围要按「最大的小体 extent」外扩 `Pad` 格 —— 没有外扩，悬在地面上方半格的箱子配不到任何对，会直接穿下去。两套测试都留了回归用例（`ExplicitCellBoxDoesNotFallThrough*`），修复后该场景结果与 SAP 一致。
