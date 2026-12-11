from __future__ import annotations

import os
from pathlib import Path
import subprocess


ROOT = Path(__file__).resolve().parents[2]
PROJECT = Path(__file__).resolve().parent
ACADOS_SOURCE = ROOT / "build" / "_deps" / "acados-src"


def main() -> None:
    if not (ACADOS_SOURCE / "lib" / "libacados.so").is_file():
        raise FileNotFoundError(
            f"Run {PROJECT / 'setup_acados.py'} before generating the prototype"
        )

    environment = os.environ.copy()
    environment.pop("VIRTUAL_ENV", None)
    environment["ACADOS_SOURCE_DIR"] = str(ACADOS_SOURCE)
    acados_lib = str(ACADOS_SOURCE / "lib")
    existing_library_path = environment.get("LD_LIBRARY_PATH")
    environment["LD_LIBRARY_PATH"] = (
        acados_lib
        if not existing_library_path
        else acados_lib + os.pathsep + existing_library_path
    )

    subprocess.run(
        [
            "uv",
            "run",
            "--project",
            str(PROJECT),
            "--python",
            "3.12",
            "python",
            "generate_obstacle_avoidance_solver.py",
        ],
        cwd=PROJECT,
        env=environment,
        check=True,
    )


if __name__ == "__main__":
    main()
