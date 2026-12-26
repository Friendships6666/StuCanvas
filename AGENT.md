# AGENT.md — StuCanvas-Reborn AI Development & Architecture Guide

> **First Step for Any AI Agent**: Before searching files manually or reimplementing any functionality, query the root funnel discovery tool:
> ```bash
> python3 ai_api.py spec
> python3 ai_api.py list
> python3 ai_api.py find "<keywords in EN or ZH>"
> python3 ai_api.py show <recipe_id>
> python3 ai_api.py struct <StructName>
> python3 ai_api.py api Mesh3d --fbip
> python3 ai_api.py api Mesh3d::revolvePolygon
> python3 ai_api.py check
> ```
> A null search means no matching recipe or indexed declaration. Check filters and verify the relevant exported `src/*.cppm` declarations before concluding a capability is absent. Never hallucinate non-existent symbols or reinvent existing engine modules.

---

## Core architecture principles

Apply these principles to every subsystem, public API proposal and code review.

1. **C++23 is the authoring environment.** StuCanvas is a code-first library without a required GUI. Treat text as the editable record of creative intent. Parameters express controls, calls express actions, variables name intermediate results, and functions compose scenes. Keep external assets, seeds, configuration and time explicit wherever they affect reproducibility. Use ordinary source editing, diffs and version control for iteration.
2. **Use the host language first.** Prefer C++ values, designated initialization, functions, lambdas, ranges, concepts, templates, control flow and modules. Let Clang/GCC check types and compile programs, and use existing editor, build and debugging tools. Avoid recreating the language inside the library (Greenspun's tenth rule). Do not add a parallel authoring DSL, public node graph, modifier stack, reflection framework or operation history to duplicate what source already expresses.
3. **Keep FBIP (functional but in-place).** Return values and preserve the caller's inputs. Reuse storage on the last use when ownership permits, including via moves, copy-on-write and pending transforms. Preserve useful intermediate values as explicit branch points. A modeling operation need not remember its construction history. Reuse a named intermediate or rerun a function with new parameters to make a revision.
4. **Compose small, orthogonal domain operations.** Follow the Unix principle of pipelines with well-defined inputs and outputs. Prefer typed values across modeling, simulation, art and rendering. Before adding an API, look for an existing composition and identify the missing domain capability. Keep character, landmark, vehicle and shot-specific recipes in examples or user code. Avoid synonyms, convenience wrappers that merely rename a chain, and parallel ways to express the same operation.
5. **Separate authoring from execution.** Keep observable behavior value-based and explicit. Internal dependency graphs, caches, scheduling, solver state and GPU pipelines are appropriate where necessary for correctness or measured performance. Keep them behind the API. Retain domain inspection and validation for facts a compiler cannot check, such as mesh quality and physical consistency.
6. **Protect the edit-to-result loop.** Keep public module boundaries stable and lightweight. Prefer a small scene translation unit with module imports and prebuilt dependencies. Measure edits to the consumer separately from interface or library rebuilds. Report compilation, linking, fresh-process execution and end-to-end latency separately, with optimization and cache conditions. Verify speed claims on representative workloads.

---

## 1. Platform & Hardware Scope
- **Target OS/Arch**: **Linux x64 exclusive** (`linux-x86_64`). Do not add Windows/macOS workarounds or `#ifdef` branches.
- **GPU Vendor Neutrality**: **Do NOT assume NVIDIA-only hardware.** Core rendering and compute must run on any conformant Vulkan 1.4 GPU. Optional NVIDIA paths (e.g., NVIDIA Flow 2 Vulkan extensions, OptiX denoiser) must degrade gracefully to standard Vulkan / OpenImageDenoise / CPU fallbacks.

---

## 2. Build, C++23 Modules & Symbol Hygiene
- **Standard & Compilers**: **C++23** (`import stucanvas;`). All code must compile with **zero errors and zero warnings** on the latest **Clang** and **GCC**.
- **Linker & Dev Speed**:
  - Always use the **`mold`** linker (`CMAKE_LINKER_TYPE=MOLD`).
  - Dev builds (`build-clang-dev` / `build-gcc-dev`) keep **LTO disabled** and reuse prebuilt static physics archives (`third_party/prebuilt_physics`) for pure incremental rebuilds.
- **No Header Leakage**: Public module interfaces (`src/*.cppm`) must not leak third-party headers, macros, or internal implementation types. Keep heavy third-party includes (`Skia`, `Filament`, `OCCT`, `CGAL`, `Manifold`, `OpenVDB`, `Jolt`, `Box2D`, `NvFlow`, `Vulkan`) inside `.cpp` translation units or isolated global module fragments.
- **Private Symbol Visibility**:
  - `CMAKE_CXX_VISIBILITY_PRESET=hidden` and `CMAKE_VISIBILITY_INLINES_HIDDEN=ON` are enforced globally.
  - Internal helpers must live in anonymous `namespace { ... }` blocks or `private:` class sections. Never export internal bitmasks, raw mutators, or scratch types in `.cppm` interfaces.

---

## 3. Coding & API Design Rules
1. **Explicit Matrix Layout in Names**:
   - Every matrix type, parameter, or struct field **must explicitly encode its memory layout in its name** (e.g., `matrixCols`, `modelMatrixCols`, `Mat4dColMajor::cols` for column-major `cols[col * 4 + row]`). Never introduce ambiguously named matrices without `ColMajor`/`Cols` or `RowMajor`/`Rows`.
2. **Explicit Physical Units in Field & Variable Names**:
   - Every physical quantity field or variable **must explicitly encode its unit in its name** (e.g., `Kelvin`, `Celsius`, `Meters`, `Cm`, `Inches`, `Seconds`, `Radians`, `Degrees`, `Kg`, `Mps2`, `Pascals`, `Watts`) to prevent unit confusion across subsystems.
3. **Designated Initializers Only (No Positional Braced Calls)**:
   - Multi-parameter structs, `*Desc`, and `*Config` arguments **must** be constructed using C++20/23 designated initializers (`{.field = value, ...}`).
   - Positional braced calls such as `{1, 2, 3, 4}` are **forbidden** on public APIs so field-order hallucinations fail cleanly at compile time.
4. **FBIP and rendering ownership**:
   - Capture the result of each value-returning operation. Calling a by-value explicit object method on an lvalue copies it. Chain temporaries or move the last use of a value. Never pass the explicit object parameter manually.
   - Use `stucanvas::modeling` for Mesh3d, Brep3d, SvgX2d, Vector and Volume3d. Use `bounds()` for placement and `inspect()` for diagnostics on Mesh3d, Brep3d and SvgX2d.
   - Build `DrawRequest.items` with `DrawItem.geometry`. Keep the `ArtStore` referenced by `DrawRequest.art` alive and use its material IDs. Submit through `GraphicsHub::cmdDraw`.
   - When public APIs change, update `ai_api.py` recipes and build `stucanvas_ai_modeling_tests` to compile the examples.
5. **Foolproof Boundaries**:
   - Public entry points must clamp/validate inputs (e.g., roughness/metallic `[0, 1]`, anisotropy `[-0.95, 0.95]`, positive `stepSize`/`dt`/`cellSizeMeters`, finite coordinates, matrix index bounds) rather than failing silently with UB.
6. **No Environment Variables for Configuration**:
   - **Never** read or depend on environment variables for engine configuration. All settings (cache paths, worker paths, GPU flags, logging, rendering parameters) must be passed explicitly via config structs (`GraphicsHubConfig`, `PhysicsWorld3DConfig`, `FluidWorld3DConfig`, etc.).
7. **Full 4x4 Matrix Specification (No Implicit Default Identity / Partial Filling)**:
   - `Mat4dColMajor::cols` intentionally has **no** default identity member initializer (`Mat4dColMajor::identity()` must be called explicitly when an identity matrix is desired).
   - **All camera, view, projection, and transform matrices (`view`, `proj`, `vp`, rotation/translation matrices) MUST explicitly write all 16 entries (every row and every column).** Relying on implicit default initialization or partially filling a matrix is strictly forbidden.
8. **Khronos Validation Layer Mandatory in Dev**:
   - During development (`dev` builds/tests), **always enable Khronos Vulkan validation layers** (`GraphicsHubConfig::enableValidation = true`) and ensure zero validation errors or warnings.

---

## 4. Graphics, Vulkan 1.4 & Rendering Invariants
- **Modern Vulkan 1.4 Pipeline**:
  - Target **Vulkan 1.4** and modern core/extension features: `VK_EXT_shader_object`, Buffer Device Address (BDA), bindless descriptor indexing, and dynamic rendering.
- **No Manual GPU Memory APIs**:
  - Never expose `vkAllocateMemory`, `VmaAllocation`, raw device pointers, or manual `free`/`destroy` calls for transient render targets.
  - All GPU image/buffer pooling and frame-epoch garbage collection are handled automatically by `GraphicsHub::submitAndReclaim()`.
- **Strictly Asynchronous & Pipelined**:
  - `GraphicsHub::cmdDraw(...)` is **asynchronous**. Keep the Vulkan command pipeline parallel.
  - **Do NOT add blocking GPU calls** outside explicit synchronization/readback points (`submitAndReclaim()`, `waitIdle()`, `waitTimeline()`, `readbackRgba()`, `exportPng()`).
- **Stateless Surface, Silent Stateful Optimization**:
  - User-facing rendering and DAG code is **strictly stateless**: describe the desired scene/frame and submit.
  - Underneath, the engine silently optimizes via frame-epoch GC, pipeline/shader caches, timeline synchronization, and geometry/light hashing.
- **Mandatory `f64 -> f32` Extreme-World Normalization**:
  - **Every** Art attribute, visual style, geometry format (Mesh3d, Brep3d, Volume3d, PointCloud3d, Polyline3d), and **every** rendering backend (Filament rasterization, Cycles path tracing, Vulkan shader-object vector rendering) **must** pass `f64 -> f32` extreme-world consistency normalization checks.
  - Objects, cameras, volumes, and lights at extreme coordinates or scales (e.g., `1000x` scale / large world offsets) must render with identical visual appearance, lighting, and zero `f32` jitter.

---

## 5. Subsystems, IPC Isolation & Caching
- **Process Isolation Only Where ABI Conflicts Exist**:
  - **Cycles** (`stucanvas_cycles_worker`) has severe ABI/symbol conflicts (e.g., OpenVDB/TBB/LLVM/OCIO), so it runs **out-of-process** via **zero-copy IPC handle sharing**.
  - All conflict-free libraries (`Jolt`, `Box2D`, `IPC-Toolkit`, `Filament`, `Skia`, `OCCT`, `Manifold`, `CGAL`, `OpenVDB`, `NVIDIA Flow 2`, Rust `usvg`/Typst FFI) run **in-process**.
- **Persistent Disk Caching**:
  - Large resources and expensive stages—textures, fonts, SVGX/Typst parses, shader/pipeline binaries, and physics trajectories—must use persistent **disk caches** configured via struct fields (never env vars).
- **Fonts & Typst/SVGX Vectorization**:
  - Any SVG/Typst output **must fully expand/flatten fonts into vector paths**.
  - Font parsing and glyph-to-path resolution must be **cached** to avoid repeatedly parsing font files from disk.
