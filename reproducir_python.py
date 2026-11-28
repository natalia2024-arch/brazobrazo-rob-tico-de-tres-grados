"""Regenera las simulaciones del robot 3R en resultados_generados/."""

from pathlib import Path
from shutil import copy2, copytree
import subprocess
import sys

ROOT = Path(__file__).resolve().parent
STAGES = (
    ("02_cinematica_directa", ("verificar_python.py",)),
    ("03_cinematica_inversa", ("verificar_python.py",)),
    ("04_espacio_de_trabajo", ("verificar_python.py",)),
    ("05_trayectoria", ("verificar_python.py",)),
    ("06_dinamica", ("verificar_python.py",)),
    ("07_pi_pid", ("simular_python.py",)),
    ("08_lqr_lqg", ("lqg_python.py", "reducido_2gdl.py")),
)


def main():
    output = ROOT / "resultados_generados"
    trajectory = output / "05_trayectoria" / "resultados_python"

    for stage_name, entrypoints in STAGES:
        source = ROOT / "algoritmos" / stage_name
        stage = output / stage_name
        scripts = stage / "verificacion"
        scripts.mkdir(parents=True, exist_ok=True)
        (stage / "figuras").mkdir(exist_ok=True)
        (stage / "resultados_python").mkdir(exist_ok=True)
        for script in (source / "verificacion").glob("*.py"):
            copy2(script, scripts)

        inputs = source / "datos_referencia"
        if inputs.is_dir():
            destination = stage / "datos_referencia"
            copytree(inputs, destination, dirs_exist_ok=True)
            for reference in trajectory.glob("*.csv"):
                copy2(reference, destination)

        for entrypoint in entrypoints:
            print(f"\n=== {stage_name} / {entrypoint} ===", flush=True)
            subprocess.run(
                [sys.executable, str(scripts / entrypoint)], cwd=stage, check=True
            )

    print("\nLos datos de referencia están en algoritmos/.")
    print(f"Corrida Python regenerada en {output}.")


if __name__ == "__main__":
    main()
