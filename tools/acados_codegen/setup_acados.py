from __future__ import annotations

import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ACADOS_SOURCE = ROOT / "build" / "_deps" / "acados-src"
ACADOS_BUILD = ROOT / "build" / "_deps" / "acados-build"
ACADOS_TAG = "v0.6.1"


def main() -> None:
    if ACADOS_SOURCE.exists():
        checkout_tag = subprocess.run(
            ["git", "-C", str(ACADOS_SOURCE), "describe", "--tags", "--exact-match"],
            check=True,
            capture_output=True,
            text=True,
        ).stdout.strip()
        if checkout_tag != ACADOS_TAG:
            raise RuntimeError(
                f"Expected acados {ACADOS_TAG} at {ACADOS_SOURCE}, found {checkout_tag}"
            )
        subprocess.run(
            ["git", "-C", str(ACADOS_SOURCE), "submodule", "update", "--init", "--recursive"],
            check=True,
        )
    else:
        subprocess.run(
            [
                "git",
                "clone",
                "--branch",
                ACADOS_TAG,
                "--depth",
                "1",
                "--recurse-submodules",
                "https://github.com/acados/acados.git",
                str(ACADOS_SOURCE),
            ],
            check=True,
        )

    subprocess.run(
        [
            "cmake",
            "-S",
            str(ACADOS_SOURCE),
            "-B",
            str(ACADOS_BUILD),
            "-DCMAKE_BUILD_TYPE=Release",
            f"-DACADOS_INSTALL_DIR={ACADOS_SOURCE}",
            "-DACADOS_WITH_OPENMP=OFF",
            "-DACADOS_WITH_QPOASES=OFF",
            "-DACADOS_EXAMPLES=OFF",
            "-DACADOS_UNIT_TESTS=OFF",
        ],
        check=True,
    )
    subprocess.run(
        ["cmake", "--build", str(ACADOS_BUILD), "--target", "install", "--parallel", "2"],
        check=True,
    )


if __name__ == "__main__":
    main()
