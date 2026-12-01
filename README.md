# StuCanvas-Reborn

StuCanvas-Reborn 是一个面向 **NVIDIA Linux** 平台的 **C++23 模块化（`import stucanvas;`）** 多媒体、CAD 几何与仿真渲染库，通过统一的 DAG 调度与 Vulkan 显存池将 2D 矢量/排版、3D 工业几何、实时光栅化、离线路径追踪、刚体物理与硬件视频编码整合在单一模块接口之后。

---

## 已实现模块与功能

| 模块名 | 核心后端 | 已实现功能 |
| :--- | :--- | :--- |
| `stucanvas.geometry` | OpenCASCADE 7.9.3、CGAL 6.2.1、Manifold 3.4.1 | 参数化基本体、2D 轮廓拉伸/旋转/放样/扫掠、布尔运算（并/交/差）、倒角/圆角、多边形网格拓扑与 35° 折痕角法线拆边 |
| `stucanvas.svgx` | Skia（Ganesh Vulkan）、Typst（Rust FFI） | SVGX 矢量节点解析与 `TrimPath` 路径动画、Typst 排版与数学公式渲染为 GPU 图像纹理 |
| `stucanvas.art` | 自研 PBR 资产表 | 材质参数（BaseColor / Metallic / Roughness / IOR / ClearCoat / Anisotropy / Emissive）、纹理绑定、三点布光/自定义光源与环境 IBL 配置 |
| `stucanvas.graphics` | Vulkan、Slang Compute、Filament、Cycles、SDL3、FFmpeg | 统一 `GraphicsHub` GPU 池化资源与任务 DAG；Slang SPIR-V 图像合成与 RGBA→NV12 计算着色器；Filament 实时 PBR 光栅化；跨进程 `memfd`/Unix Socket 隔离的 Cycles（OptiX/CUDA + GPU OptiX 降噪 + Session/BVH/Shader/贴图增量缓存）；SDL3 多窗口显示；FFmpeg Vulkan Video（H.264/HEVC/AV1）硬件视频编码 |
| `stucanvas.physics` | Jolt Physics（3D）、Box2D v3（2D） | 2D/3D 刚体动力学仿真步进与变换导出 |

---

## 环境要求

* **操作系统与驱动**：x86_64 Linux + NVIDIA 专有驱动（支持 Vulkan 1.3+、Vulkan Video 编码、CUDA / OptiX）
* **编译器与工具链**：
  * C++23 Modules 编译器：Clang（推荐）或 GCC
  * 构建工具：CMake >= 4.0、Ninja、mold 链接器、Python 3
  * Rust 工具链：`cargo` / `rustc`（用于构建 `rust/ffi_backend`）
* **系统依赖库**：oneTBB 2023.2.0、OpenCASCADE 7.9.3、CGAL 6.2.1、Manifold 3.4.1、SDL3、cpptrace、FFmpeg（`libavformat`/`libavcodec`/`libavutil`）、Vulkan Loader、Fontconfig、FreeType、ICU、HarfBuzz、libpng、libjpeg、libwebp、zlib、expat、OpenSSL
* **离线构建第三方依赖**（由构建脚本自动拉取与编译）：Vulkan-Headers、VMA、stb、Jolt Physics、Box2D、Slang、`optix-dev`（仅编译期）、Skia、Filament、Cycles

---

## 从源码完整构建

1. 克隆仓库并拉取/编译第三方依赖（含 `stucanvas_cycles_worker` 与 CUDA/OptiX 预编译内核）：

```bash
git clone https://github.com/Friendships6666/StuCanvas.git
cd StuCanvas
chmod +x scripts/setup_third_party.sh
./scripts/setup_third_party.sh
```

2. 配置、编译与运行测试：

```bash
cmake --preset clang-release
cmake --build --preset clang-release -j"$(nproc)"
ctest --preset clang-release --output-on-failure
```

*(若使用 GCC 验证：`cmake --preset gcc-release && cmake --build --preset gcc-release`)*

---

## 使用 Podman / Buildah 构建可分发 SDK 镜像

在完成上述编译后，可通过仓库自带脚本打包自包含的 OCI SDK 镜像（包含 `.cppm` 模块接口、`stucanvasConfig.cmake`、预编译静态库、`stucanvas_cycles_worker` 以及 `sm_75`/`sm_86`/`sm_89`/`sm_120`/`compute_75`/`OptiX` 预编译 GPU 内核；镜像内不含 NVIDIA 专有 SDK 头文件）：

```bash
./scripts/build_oci_image.sh stucanvas-sdk:latest
```

容器内编译并运行用户程序（仅需 `find_package(stucanvas REQUIRED)` 与 `import stucanvas;`）：

```bash
podman run --rm --device nvidia.com/gpu=all -v "$PWD:/workspace" localhost/stucanvas-sdk:latest
```

---

## 开源协议（License）

本项目整体采用 **GNU General Public License v3.0（GPL-3.0）** 发布，完整协议文本见 [LICENSE](LICENSE)。

* 因项目集成并链接了采用 GPL/copyleft 协议的组件（包括 CGAL、Blender Cycles 等），基于本仓库的衍生与分发作品须遵守 GPL-3.0 条款。
* 构建过程中使用的 `optix-dev` 头文件仅作为编译期依赖，不包含在运行时 OCI SDK 分发镜像中；运行时 OptiX 与 CUDA 驱动组件由目标宿主机的 NVIDIA 显卡驱动提供。
