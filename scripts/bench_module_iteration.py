"""Benchmark fresh processes after real consumer edits. Run after building stucanvas_lilac.
Example: python3 scripts/bench_module_iteration.py output/hotbench/release
The existing Ninja target supplies the module map and actual project link dependencies.
"""

import argparse
import json
from pathlib import Path
import random
import shlex
import shutil
import subprocess
import sys
import time

SOURCES = {
    "point": {
        "cpp": """import std;
import stucanvas;
int main(int argc, char**) {
    stucanvas::modeling::Point3d p{.x = @., .y = double(argc)};
    std::printf("%d\\n", int(p.x + p.y));
}
""",
        "py": """import sys
p = (@, len(sys.argv), 0)
print(p[0] + p[1])
""",
        "js": """const p = [@, process.argv.length - 1, 0];
console.log(p[0] + p[1]);
""",
    },
    "grid": {
        "cpp": """import std;
import stucanvas;
int main() {
    auto m = stucanvas::modeling::Mesh3d::grid(2, 2, 64, 64).translate({.x = @.});
    std::printf("%zu %zu %.0f\\n", m.vertexCount(), m.triangleCount(), m.bounds().maximum.x);
}
""",
        "py": """n = 64
pos = [(2*i/n - 1, 0, 2*j/n - 1) for j in range(n+1) for i in range(n+1)]
idx = []
for j in range(n):
    for i in range(n):
        a = j*(n+1)+i
        c = a+n+1
        idx.extend((a,c,a+1,a+1,c,c+1))
low = [float('inf')]*3
high = [-float('inf')]*3
for x,y,z in pos:
    for k,v in enumerate((x+@,y,z)):
        if v < low[k]: low[k] = v
        if v > high[k]: high[k] = v
print(len(pos), len(idx)//3, int(high[0]))
""",
        "js": """const n = 64;
const pos = new Float64Array((n+1)*(n+1)*3), idx = new Uint32Array(6*n*n);
let p = 0, t = 0;
for(let j=0;j<=n;j++) for(let i=0;i<=n;i++){
    pos[p++]=2*i/n-1; pos[p++]=0; pos[p++]=2*j/n-1;
}
for(let j=0;j<n;j++) for(let i=0;i<n;i++){
    const a=j*(n+1)+i, c=a+n+1;
    idx[t++]=a; idx[t++]=c; idx[t++]=a+1; idx[t++]=a+1; idx[t++]=c; idx[t++]=c+1;
}
const low=[Infinity,Infinity,Infinity], high=[-Infinity,-Infinity,-Infinity];
for(let i=0;i<p;i+=3) for(let k=0;k<3;k++){
    const v=pos[i+k]+(k===0 ? @ : 0);
    if(v<low[k]) low[k]=v;
    if(v>high[k]) high[k]=v;
}
console.log(pos.length/3, idx.length/3, high[0]);
""",
    },
}


def timed(cmd, cwd):
    start = time.perf_counter_ns()
    output = subprocess.check_output(cmd, cwd=cwd)
    return (time.perf_counter_ns() - start) / 1e6, output.strip()


def summary(samples):
    import statistics
    import math

    return {
        k: {
            "n": len(v),
            "median": round(statistics.median(v), 3),
            "p95": round(sorted(v)[math.ceil(0.95 * len(v)) - 1], 3),
        }
        for k, v in samples.items()
        if v
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("build", type=Path)
    parser.add_argument(
        "--std", type=Path, default=Path("/usr/include/c++/16/bits/std.cc")
    )
    parser.add_argument("--output", type=Path, default=Path("output/hotbench/results"))
    parser.add_argument(
        "--cases", nargs="+", choices=["point", "grid"], default=list(SOURCES)
    )
    parser.add_argument(
        "--languages",
        nargs="+",
        choices=["cpp", "py", "js"],
        default=["cpp", "py", "js"],
    )
    parser.add_argument("--edits", type=int, default=15)
    parser.add_argument("--runs", type=int, default=61)
    args = parser.parse_args()
    build = args.build.resolve()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    cc = ["clang++", "-std=c++23", "-O3", "-DNDEBUG", "-flto=full"]
    pcm, stdobj = out / "std.pcm", out / "std.o"
    modmap = build / "CMakeFiles/stucanvas_lilac.dir/tests/lilac.cpp.o.modmap"
    if "cpp" in args.languages:
        commands = subprocess.check_output(
            ["ninja", "-t", "commands", "stucanvas_lilac"], cwd=build, text=True
        )
        link = shlex.split(commands.splitlines()[-1])
        # Drop shell boilerplate, original object/output and dependency-file side effects.
        libs = link[link.index("-o") + 2 : link.index("&&", 2)]
        if not modmap.is_file() or "libstucanvas.a" not in libs:
            raise RuntimeError("Build stucanvas_lilac with Clang and Ninja first")
        timed(
            cc
            + [
                "-Wno-reserved-module-identifier",
                "-x",
                "c++-module",
                "--precompile",
                args.std.resolve(),
                "-o",
                pcm,
            ],
            build,
        )
        timed(cc + ["-c", pcm, "-o", stdobj], build)
    for case in args.cases:
        records = {}
        rng = random.Random(41)
        for lang in args.languages:
            src = out / f"{case}.{lang}"
            binary = out / case
            run = {
                "cpp": [binary],
                "py": [sys.executable, src],
                "js": [shutil.which("node"), src],
            }[lang]
            commands = {}
            if lang == "cpp":
                commands["compile"] = cc + [
                    f"-fmodule-file=std={pcm}",
                    f"@{modmap}",
                    "-c",
                    src,
                    "-o",
                    src.with_suffix(".o"),
                ]
                commands["link"] = (
                    cc
                    + ["-fuse-ld=mold", src.with_suffix(".o"), stdobj, "-o", binary]
                    + (libs if case == "grid" else ["libstucanvas.a"])
                )
            records[lang] = dict(
                src=src,
                cmds=commands,
                run=run,
                samples={
                    k: [] for k in [*commands, "first_run", "edit_to_exit", "warm_run"]
                },
            )

        def one(lang, i, edit, collect):
            r = records[lang]
            if edit:
                r["src"].write_text(SOURCES[case][lang].replace("@", str(17 + i)))
            start = time.perf_counter_ns()
            costs = {}
            if edit:
                for key, cmd in r["cmds"].items():
                    costs[key] = timed(cmd, build)[0]
            elapsed, data = timed(r["run"], build)
            total = (time.perf_counter_ns() - start) / 1e6
            expected = ("4225 8192 " if case == "grid" else "") + str(18 + i)
            if data.decode() != expected:
                raise ValueError((lang, data, expected))
            if not collect:
                return
            if edit:
                costs.update(first_run=elapsed, edit_to_exit=total)
            else:
                costs.update(warm_run=elapsed)
            for key, cost in costs.items():
                r["samples"][key].append(cost)

        for i in range(-1, args.edits):
            for lang in rng.sample(args.languages, len(args.languages)):
                one(lang, i, True, i >= 0)
        for i in range(-3, args.runs):
            for lang in rng.sample(args.languages, len(args.languages)):
                one(lang, args.edits - 1, False, i >= 0)
        for lang, r in records.items():
            r["ms"] = summary(r["samples"])
            if lang == "cpp":
                comment = timed(["readelf", "-p", ".comment", binary], build)[
                    1
                ].decode()
                if (
                    "mold" not in comment
                    or src.with_suffix(".o").read_bytes()[:4] != b"BC\\xc0\\xde"
                ):
                    raise RuntimeError("Missing mold signature or LLVM bitcode")
                r["linker"] = comment
                r["dependencies"] = (
                    timed(["ldd", binary], build)[1].decode().splitlines()
                )
            print(case, lang, r["ms"], flush=True)
        (out / f"{case}.json").write_text(
            json.dumps(records, default=str, indent=2) + "\n"
        )


if __name__ == "__main__":
    main()
