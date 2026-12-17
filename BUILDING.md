# Building StuCanvas-Reborn

The source build targets Linux x86-64. Install the system development packages in [DEPENDENCIES.md](DEPENDENCIES.md) first. Run the commands below as the same user, or use the same `CARGO_HOME` throughout.

## Bootstrap and build

```sh
./scripts/setup_third_party.sh --skip-cycles --skip-nvflow-runtime
cmake --preset clang-release
cmake --build --preset clang-release --parallel 6
ctest --preset clang-release -E '^stucanvas\.cycles\.(native_art|node_acceptance_part[12])$'
```

The exclusion above is for builds without a real Cycles worker and compatible GPU driver. If both are available, run `ctest --preset clang-release` for the full suite.

The bootstrap needs network access on a fresh checkout. It checks out pinned source repositories, downloads Slang and GN as needed, builds Skia, and runs `cargo fetch --locked`. The two skip flags omit optional runtime builds; Flow headers are still needed to compile the physics backend. Without those runtime artifacts, hardware-dependent Cycles or Flow demonstrations cannot run.

Use `gcc-release` for GCC verification. Both release presets enable Rust FFI, tests and LTO. For an incremental Clang build without LTO:

```sh
cmake --preset clang-release -B build-clang-dev -DSTUCANVAS_ENABLE_LTO=OFF
cmake --build build-clang-dev --parallel 6
ctest --test-dir build-clang-dev --output-on-failure
```

Use `-DSTUCANVAS_USE_PREBUILT_PHYSICS=OFF` on a fresh build directory to force source builds of Jolt, Box2D and IPC Toolkit. IPC Toolkit's first configure can fetch CPM dependencies even though CMake builds the Rust FFI offline. The bootstrap does not deliver prebuilt physics archives; use only archives built with compatible CPU flags, headers and C++ ABI.

## Rust cache

SvgX parsing and Typst rendering link to the Rust FFI. Keep it enabled for normal library and example builds. To check the cache without using the network:

```sh
cargo fetch --locked --offline --target x86_64-unknown-linux-gnu \
  --manifest-path rust/ffi_backend/Cargo.toml
```

If the cache check fails, rerun the command without `--offline` in the same Cargo environment. CMake runs `cargo build --release --locked --offline` and places the archive under the chosen build directory's `rust-target/` subdirectory. The rest of the initial dependency setup is not guaranteed offline.

## Optional GPU backends

Run `./scripts/setup_third_party.sh` without the skip flags to include Cycles CUDA/OptiX and NVIDIA Flow. See the platform and CUDA requirements in [DEPENDENCIES.md](DEPENDENCIES.md). The Cycles libraries are selected by the pinned worker checkout's Git submodule; do not substitute the main library's copies of OpenVDB or oneTBB into the worker. Rebuild the worker when changing its IPC protocol or shader-graph format.

For the binary SDK and container, see [docker/README.md](docker/README.md). Record the compiler and C++ library, CMake/Ninja/mold versions, system package versions, Rust lockfile, bootstrap pins, CPU flags, and tested Vulkan/GPU driver versions with binary releases.
