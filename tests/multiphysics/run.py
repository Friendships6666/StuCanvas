"""A periodic shear wave. Each process consumes the preceding solver's output in SI."""

import os
import re
import subprocess
import sys
import tempfile
from math import exp, isclose, pi, sin, sqrt
from pathlib import Path

NX, NY = 8, 16
DX, DT, NU = 0.01, 0.0005, 0.02
MODE = [sin(2 * pi * (y + 0.5) / NY) for y in range(NY) for _ in range(NX)]


def write(case, path, body, kind="dictionary"):
    dest = case / path
    dest.parent.mkdir(exist_ok=True)
    dest.write_text(
        f"FoamFile\n{{ version 2.0; format ascii; class {kind}; object {dest.name}; }}\n{body}\n"
    )


def setup(case, speed):
    write(
        case,
        "system/controlDict",
        f"""
application icoFoam;
startFrom startTime; startTime 0; stopAt endTime; endTime {20 * DT};
deltaT {DT}; writeControl timeStep; writeInterval 20; writePrecision 14;
""",
    )
    write(
        case,
        "system/blockMeshDict",
        f"""
scale {DX};
vertices ((0 0 0) ({NX} 0 0) ({NX} {NY} 0) (0 {NY} 0)
          (0 0 1) ({NX} 0 1) ({NX} {NY} 1) (0 {NY} 1));
blocks (hex (0 1 2 3 4 5 6 7) ({NX} {NY} 1) simpleGrading (1 1 1));
edges ();
boundary (
 left {{ type cyclic; neighbourPatch right; faces ((0 4 7 3)); }}
 right {{ type cyclic; neighbourPatch left; faces ((1 2 6 5)); }}
 low {{ type cyclic; neighbourPatch high; faces ((0 1 5 4)); }}
 high {{ type cyclic; neighbourPatch low; faces ((3 7 6 2)); }}
 ends {{ type empty; faces ((0 3 2 1) (4 5 6 7)); }}
);
""",
    )
    write(
        case,
        "system/fvSchemes",
        """
ddtSchemes { default Euler; }
gradSchemes { default Gauss linear; }
divSchemes { default Gauss linear; }
laplacianSchemes { default Gauss linear orthogonal; }
interpolationSchemes { default linear; }
snGradSchemes { default orthogonal; }
""",
    )
    write(
        case,
        "system/fvSolution",
        """
solvers {
  p { solver PCG; preconditioner DIC; tolerance 1e-10; relTol 0; }
  pFinal { $p; }
  U { solver smoothSolver; smoother symGaussSeidel; tolerance 1e-12; relTol 0; }
}
PISO { nCorrectors 2; nNonOrthogonalCorrectors 0; pRefCell 0; pRefValue 0; }
""",
    )
    write(case, "constant/transportProperties", f"nu [0 2 -1 0 0 0 0] {NU};")
    bc = """boundaryField {
 left { type cyclic; } right { type cyclic; }
 low { type cyclic; } high { type cyclic; } ends { type empty; }
}"""
    vectors = "\n".join(f"({speed * u} 0 0)" for u in MODE)
    write(
        case,
        "0/U",
        f"""dimensions [0 1 -1 0 0 0 0];
internalField nonuniform List<vector> {NX * NY}
(
{vectors}
);
{bc}""",
        "volVectorField",
    )
    write(
        case,
        "0/p",
        "dimensions [0 2 -2 0 0 0 0];\ninternalField uniform 0;\n" + bc,
        "volScalarField",
    )


def verify(name, field, speed, seconds):
    if len(field) != len(MODE):
        raise ValueError(f"{name} missing cells")
    amplitude = speed * exp(-NU * (2 * pi / (NY * DX)) ** 2 * seconds)
    relative = sqrt(
        sum((v - amplitude * u) ** 2 for v, u in zip(field, MODE))
        / sum((amplitude * u) ** 2 for u in MODE)
    )
    print(f"{name} peak={max(field):.7g} m/s relative L2={relative:.4%}", flush=True)
    if not relative < 0.025:
        raise ValueError(f"{name} shear decay outside tolerance")


def run(case, foam, drive, shear, contact):
    subprocess.run([drive, "speed"], cwd=case, check=True)
    speed = float((case / "speed").read_text())
    if not isclose(speed, 0.981):
        raise ValueError(speed)
    print(f"Chrono drive={speed:.7g} m/s", flush=True)
    setup(case, speed)
    env = dict(
        os.environ,
        WM_PROJECT_DIR=str(foam / "share/openfoam"),
        LD_LIBRARY_PATH=str(foam / "lib"),
    )
    for tool in ("blockMesh", "icoFoam"):
        process = subprocess.run(
            [foam / "bin" / tool],
            cwd=case,
            env=env,
            check=False,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )
        if process.returncode:
            raise RuntimeError(process.stdout[-2000:])
    data = (case / "0.01/U").read_text().split("internalField")[1].split(";")[0]
    field = [
        float(x)
        for x in re.findall(r"\(\s*([-+\d.eE]+)\s+[-+\d.eE]+\s+[-+\d.eE]+\s*\)", data)
    ]
    verify("OpenFOAM", field, speed, 20 * DT)
    (case / "u.foam").write_text("\n".join(map(str, field)))
    subprocess.run([shear, "u.foam", "u.lb"], cwd=case, check=True)
    lb = list(map(float, (case / "u.lb").read_text().split()))
    verify("OpenLB", lb, speed, 40 * DT)
    subprocess.run([contact, str(max(lb))], cwd=case, check=True)


if __name__ == "__main__":
    with tempfile.TemporaryDirectory(prefix="stucanvas-shear-") as temp:
        run(Path(temp), *[Path(arg).resolve() for arg in sys.argv[1:]])
