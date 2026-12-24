from __future__ import annotations

import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ACADOS_SOURCE = ROOT / "build" / "_deps" / "acados-src"
ACADOS_BUILD = ROOT / "build" / "_deps" / "acados-build"
ACADOS_TAG = "v0.6.1"
ACADOS_COMMIT = "de42a54bf31d95bcea907ebc280b6ec678c7bd36"


def main() -> None:
    if not ACADOS_SOURCE.exists():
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

    checkout_commit = subprocess.run(
        ["git", "-C", str(ACADOS_SOURCE), "rev-parse", "HEAD"],
        check=True,
        capture_output=True,
        text=True,
    ).stdout.strip()
    if checkout_commit != ACADOS_COMMIT:
        raise RuntimeError(
            f"Expected acados commit {ACADOS_COMMIT} ({ACADOS_TAG}) at "
            f"{ACADOS_SOURCE}, found {checkout_commit}"
        )

    subprocess.run(
        ["git", "-C", str(ACADOS_SOURCE), "submodule", "update", "--init", "--recursive"],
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
            "-DBLASFEO_EXAMPLES=OFF",
        ],
        check=True,
    )
    subprocess.run(
        ["cmake", "--build", str(ACADOS_BUILD), "--target", "install", "--parallel", "2"],
        check=True,
    )


if __name__ == "__main__":
    main()
