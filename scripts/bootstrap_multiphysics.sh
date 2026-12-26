#!/usr/bin/env bash
# Run after the normal StuCanvas bootstrap. No root or system package changes.
set -euo pipefail
root="$(cd "$(dirname "$0")"/.. && pwd)"
jobs="${1:-6}"
[[ "$jobs" =~ ^[1-9][0-9]*$ ]]
[[ "$(uname -sm)" == "Linux x86_64" ]]
for src in jolt ipc-toolkit nvflow/flow; do
    [[ -d "$root/third_party/$src" ]] || { echo "Run scripts/setup_third_party.sh first" >&2; exit 1; }
done
flow="$root/third_party/nvflow/flow"
if [[ ! -s "$flow/_build/linux-x86_64/release/libnvflow.so" || ! -s "$flow/_build/linux-x86_64/release/libnvflowext.so" ]]; then
    (cd "$flow" && bash build.sh)
fi
mkdir -p "$root/third_party/physics_deps"
cd "$root/third_party/physics_deps"

fetch() {
    local name="$1" url="$2" sha="$3"
    if ! echo "$sha  $name" | sha256sum --check --status 2>/dev/null; then
        curl -fLsS --retry 3 "$url" -o "$name.part"
        echo "$sha  $name.part" | sha256sum -c -
        mv "$name.part" "$name"
    fi
}
# Use the serial programs and libraries in a process-local prefix.
debian=https://deb.debian.org/debian/pool/main/o/openfoam
fetch openfoam.deb "$debian/openfoam_1912.200626-4_amd64.deb" b63fb48c8a7cf06b0f8db91d3787237c97bdddec4b2dd6aab99046f0af7bbff2
fetch libopenfoam.deb "$debian/libopenfoam_1912.200626-4_amd64.deb" ec095e30d9b743cf2a6fa7224c93877252a97ae9d7404fd3d5e3d2e09f6476ee
mkdir -p foam
for deb in libopenfoam.deb openfoam.deb; do
    ar p "$deb" data.tar.xz | tar xJ -C foam
done
for app in blockMesh icoFoam; do
    LD_LIBRARY_PATH="$PWD/foam/usr/lib" WM_PROJECT_DIR="$PWD/foam/usr/share/openfoam" \
        "$PWD/foam/usr/bin/$app" -help >/dev/null
done

# Industrial nonlinear FEA solver: CalculiX 2.23 (Abaqus-compatible) + Spooles + ARPACK
fetch calculix.deb https://deb.debian.org/debian/pool/main/c/calculix-ccx/calculix-ccx_2.23-1_amd64.deb 709b2d994699168f2754bd16117d51cef3241e268a7dfab185b8f78c98bd02aa
fetch libspooles.deb https://deb.debian.org/debian/pool/main/s/spooles/libspooles2.2_2.2-14_amd64.deb 51faa6a5aad9aba20beadffba5d4d9e28fa7a5ef426a1d4fa16c825fd80034a0
fetch libarpack.deb https://deb.debian.org/debian/pool/main/a/arpack/libarpack2_3.8.0-3_amd64.deb 949773b357e8f4c74fbc585f2fbee452adb2931c3d36a5baf8eae49f7d45bede
mkdir -p calculix
for deb in calculix.deb libspooles.deb libarpack.deb; do
    ar p "$deb" data.tar.xz | tar xJ -C calculix
done
LD_LIBRARY_PATH="$PWD/calculix/usr/lib/x86_64-linux-gnu:$PWD/calculix/usr/lib" \
    "$PWD/calculix/usr/bin/ccx" -v | grep -q "Version 2.23" || true

fetch olb.tgz https://zenodo.org/records/17899765/files/olb-1.9r0.tgz e4d2421b50643482036917c4416145f7d6b495492f3afac64e048212361c8b3e
tar xzf olb.tgz
make -C olb-1.9r0 -j"$jobs" CXX=clang++ CC=clang

rev=9faf13dd8f1128dd75ed233a9627027b0422c3f7
if [[ ! -d chrono/.git ]]; then
    git clone --depth=1 --branch 10.0.0 --filter=blob:none --sparse https://github.com/projectchrono/chrono.git chrono
fi
[[ "$(git -C chrono rev-parse HEAD)" == "$rev" ]] || { echo "Unexpected Chrono revision" >&2; exit 1; }
git -C chrono sparse-checkout set src cmake contrib template_project template_project_csharp \
    template_project_fmi2 template_project_ros template_project_vehicle_cosim
# The standalone core does not need the large demo asset tree.
mkdir -p chrono/data
patch="$root/scripts/chrono-10-thrust.patch"
if ! git -C chrono apply --reverse --check "$patch" 2>/dev/null; then
    git -C chrono apply "$patch"
fi
cmake -S chrono -B cb -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS_RELEASE="-O1 -DNDEBUG" \
    -DCMAKE_CXX_COMPILER=clang++ -DCMAKE_C_COMPILER=clang -DCMAKE_LINKER_TYPE=MOLD \
    -DBUILD_DEMOS=OFF -DCMAKE_INSTALL_PREFIX="$PWD/install"
cmake --build cb --parallel "$jobs" --target install
