# StuCanvas SDK container

This is a Linux x86-64 binary SDK, not a container that builds StuCanvas from source. First prepare the source build as described in [BUILDING.md](../BUILDING.md). Configure `build-clang-dev` with Clang/libstdc++, Ninja, `STUCANVAS_BUILD_RUST_FFI=ON`, `STUCANVAS_ENABLE_LTO=OFF`, and `STUCANVAS_USE_PREBUILT_PHYSICS=ON`. Stage with:

```sh
bash scripts/build_oci_image.sh --stage-only
cmake -S build-oci-stage/opt_stucanvas/share/stucanvas/sdk-smoke \
  -B build-sdk-smoke -G Ninja -DCMAKE_CXX_COMPILER=clang++ -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="$PWD/build-oci-stage/opt_stucanvas"
cmake --build build-sdk-smoke
./build-sdk-smoke/sdk_smoke
```

Build an image with `bash scripts/build_oci_image.sh stucanvas-sdk:local`. `--build-dir DIR` selects a different configured source build. The image uses `/opt/stucanvas`, adds its tools to `PATH`, and builds and executes the staged SDK smoke test without requiring a GPU. In a consumer CMake project use `find_package(stucanvas CONFIG REQUIRED)` and link `stucanvas::stucanvas`.

The default image does not include Cycles. `--with-cycles` needs an already built Cycles worker and `patchelf` on the host; it stages the existing kernels and OSL shaders, and isolates the worker's private libraries with relative RPATHs. Do not assume the copied build has kernels for every GPU. GPU rendering needs a Vulkan 1.4 ICD and devices exposed by the host runtime. NVIDIA CUDA/OptiX requires compatible host driver/runtime integration, and hardware video export requires the relevant Vulkan Video capabilities. A CPU-only SDK smoke test does not exercise these. NvFlow runtime is not bundled. For a relocated SDK, pass the worker path explicitly through `GraphicsHubConfig::cyclesWorkerPath` when needed.

The manifest `share/stucanvas/build-environment.txt` records the source revision and dirty status, CPU flags, toolchain, CMake options, package versions, and Cargo lock digest. The image also records `container-packages.txt`. Match the host build's compiler, libstdc++, C library, system library ABI and CPU features. Prebuilt physics uses `-march=native`; `x86_64` by itself is not a sufficient compatibility guarantee. The package checks the staged Clang version and the exact geometry dependency versions. For a release, use a matching pinned base digest (`ARCH_BASE` build argument), repository snapshot or pinned package mirror, and a matching host build. A digest alone does not freeze the rolling `pacman` repository.
