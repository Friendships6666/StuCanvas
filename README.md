# StuCanvas-Reborn

一个可视化渲染引擎。

官网：[stucanvas.org](https://stucanvas.org)

## AI 与 C++23 建模入口

在仓库根目录运行以下命令。查询只依赖 Python 标准库，默认输出 JSON。

```sh
python3 ai_api.py spec
python3 ai_api.py find "Vortex OpenPBR"
python3 ai_api.py find "圆角" --kind brep
python3 ai_api.py api Mesh3d --fbip
python3 ai_api.py api Brep3d::revolvePolygon
python3 ai_api.py api SvgX2d::subtract
python3 ai_api.py struct DrawRequest
python3 ai_api.py show render_vortex --cpp
python3 ai_api.py check
```

`list` 列出示例，`show` 返回源码、入口和注意事项，`--cpp` 只输出 C++ 文件内容。查询支持完整命名空间、重载、枚举和字段，例如 `api DrawRequest.width`。索引器读取 `src/*.cppm` 中的导出声明。未命中时请核对拼写、筛选条件和模块源码。旧的 Cycles、Filament 配方 ID 会提示迁移到当前的 Vortex 接口。

### FBIP 值语义

```cpp
import stucanvas;
using namespace stucanvas::modeling;

int main() {
    const auto base = Brep3d::roundedBox({.x=2, .y=1, .z=0.5}, 0.1);
    auto part = base.subtract(Brep3d::cylinder(0.2, 1)).placeAt({.x=3});
    const auto report = part.inspect();
    return report.topology.solids != 1;
}
```

保留链式操作的返回值。用左值派生多个零件时原型保持不变，连续处理优先使用临时对象。不要在调用点传入签名中的 `this` 参数。

- `Mesh3d`、`Brep3d`、`SvgX2d` 均支持 `bounds()`、`center()`、`size()`、`placeAt(target)`、`inspect()` 和 `unite/subtract/intersect`。省略定位目标时将包围盒中心移到原点。
- 网格检查会检测封闭性和自交，只有通过检查的封闭网格才有 `metrics`。只需定位时直接使用 `bounds()`。B-Rep 使用 OCCT 原生边界和拓扑统计。SVGX 统计采用每段曲线 8 次细分，不展开描边，空轮廓沿用画布范围。
- `roundedBox` 要求半径大于零且小于最短边的一半。网格版本通过 OCCT 圆角实体三角化生成。`revolvePolygon` 接受简单多边形，点的 x 为非负半径，y 为高度，自动闭合，从 +X 绕 +Z 旋转，角度单位为度。示例见 `show revolve_polygon`。
- 使用 `ArtStore` 生成材质 ID，向 `DrawRequest.items` 传入几何对象，保持 `DrawRequest.art` 引用的材质库有效，用 `GraphicsHub::cmdDraw` 提交。

启用 `STUCANVAS_BUILD_TESTS` 后，构建 `stucanvas_ai_modeling_tests` 会编译所有示例。运行 `ctest --test-dir build-clang-dev -R stucanvas.ai_ --output-on-failure` 检查查询和建模行为。

## 布料接触与空气动力学

`PhysicsWorld3DConfig::softBodyContact` 和 `PhysicsScene3D::withSoftBodyContact()` 接受同一份配置。
默认 `SoftBodyContact::Jolt` 保持原来的行为。选择 `SoftBodyContact::JoltIPC` 后，Jolt 预测弹性运动并处理刚体接触，
IPC Toolkit 对所有柔体三角面进行自接触及相互接触修正。每个固定时间步通过连续碰撞检测限制步长，用势垒能量和质量加权位移求解法向接触。
此路径没有 IPC 切向摩擦。初始网格需无退化面、无相交，非邻接图元的初始间距必须大于 `minimumGapMeters`。
`activationDistanceMeters` 是最小间隙之外的势垒作用范围。接触较多时可减小时间步、增加 `maxIterations`，代价是更长的模拟时间。

`withWind()` 仍以 m/s² 施加加速度。`withAirflow()` 或 `ForceField3DKind::Airflow` 以 m/s 设置柔体表面的空气速度。
先叠加各个气流，再按三角面的相对风速、当前面积和法线计算双面压差与切向阻力。
`SoftBody3DDesc::aerodynamics` 中的面密度只影响气动力加速度，Jolt 质量和固定点仍由 `vertexInvMasses` 决定。
气流是给定的外部场，不计算流体反作用或遮风。两种接触模式均可单独启用空气动力学。

```sh
python3 ai_api.py show physics_ipc_airflow --cpp
ninja -C build-clang-dev stucanvas_cloth_tests stucanvas_flag
ctest --test-dir build-clang-dev -R stucanvas.cloth --output-on-failure
build-clang-dev/stucanvas_flag --simulate-only --ipc --airflow
build-clang-dev/stucanvas_flag output/flag-ipc --ipc --airflow
ffmpeg -framerate 30 -i output/flag-ipc/%04d.png -c:v libx264 -crf 16 -pix_fmt yuv420p output/flag-ipc.mp4
```

旗帜示例的 `--ipc` 和 `--airflow` 可以分别移除。`--simulate-only` 禁用缓存和渲染，计时包含 1.5 秒预热和 6 秒模拟。

## 多物理场最小验证

[安装依赖与运行测试](DEPENDENCIES.md#optional-six-backend-physics-test-linux-x86-64)。
运行 `stucanvas.multiphysics` 可检查 Chrono、OpenFOAM、OpenLB、NVIDIA Flow、Jolt 和 IPC 的单向数据传递。
前三个后端通过独立测试程序运行，默认构建无需安装它们。

`FluidWorld3DConfig::readbackVelocity` 默认关闭。开启后，在 `step()` 之后调用
`FluidWorld3D::sampleVelocityMps(positionMeters)` 可读取最近一次 NanoVDB 快照中最近体素的三维速度。
快照尚未到达、坐标越界或体素未激活时返回 `std::nullopt`。速度读回需要 Vulkan，CPU 路径会在此模式下明确报错。
读回会增加传输和内存成本。示例见 `python3 ai_api.py show volume_fire_smoke_flow2 --cpp`。
