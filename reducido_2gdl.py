"""Genera en Python las curvas del caso continuo con el codo fijo."""
import json

import numpy as np
from scipy.sparse.linalg import expm_multiply

from lqg_python import ROOT, disenar, frecuencia, linealizar, plt


def main():
    modelo = disenar(linealizar((0, 1)))
    A, B, C = (modelo[nombre] for nombre in ("A", "B", "C"))
    F, L = (modelo[nombre] for nombre in ("F", "L"))
    Areg = A - B @ F
    Aobs = A - L @ C
    aumentado = np.block([[A, -B @ F], [L @ C, Areg - L @ C]])
    assert max(np.linalg.eigvals(aumentado).real) < 0

    t = np.linspace(0.0, 4.0, 401)
    x0 = np.deg2rad([3.0, -3.0, 0.0, 0.0])
    x_lqr = expm_multiply(Areg, x0, start=t[0], stop=t[-1], num=t.size)
    x_lqg = expm_multiply(aumentado, np.r_[x0, np.zeros(4)], start=t[0], stop=t[-1], num=t.size)
    y_lqr = np.rad2deg(x_lqr @ C.T)
    y_lqg = np.rad2deg(x_lqg[:, :4] @ C.T)
    y_estimada = np.rad2deg(x_lqg[:, 4:] @ C.T)
    frecuencia_datos, resumen = frecuencia(modelo)
    assert resumen["error_S_mas_T"] < 1e-8

    figuras = ROOT / "figuras"
    datos = ROOT / "resultados_python"
    np.savetxt(
        datos / "regulacion_2gdl_continua.csv",
        np.column_stack((t, y_lqr, y_lqg, y_estimada)),
        delimiter=",",
        header="t_s,lqr_base_deg,lqr_hombro_deg,lqg_base_deg,lqg_hombro_deg,est_base_deg,est_hombro_deg",
        comments="",
    )
    np.savetxt(
        datos / "frecuencia_2gdl_continua.csv",
        frecuencia_datos,
        delimiter=",",
        header="omega_rad_s,loop_sigma1,loop_sigma2,S_sigma1,S_sigma2,T_sigma1,T_sigma2",
        comments="",
    )
    resumen["error_final_lqg_deg"] = y_lqg[-1].tolist()
    (datos / "resumen_2gdl_continuo.json").write_text(json.dumps(resumen, indent=2) + "\n")

    fig, axes = plt.subplots(1, 2, figsize=(8.6, 2.95), sharey=True, layout="constrained")
    for i, (axis, title) in enumerate(zip(axes, ("Base", "Hombro"))):
        axis.axhline(0, color="0.45", linestyle=":", label="Equilibrio")
        axis.plot(t, y_lqr[:, i], color="#387c57", linewidth=1.4, label="LQR")
        axis.plot(t, y_lqg[:, i], color="#17699b", linewidth=1.8, label="LQG")
        axis.set(xlabel="Tiempo [s]", title=title, xlim=(0, 4))
        axis.grid(alpha=0.25)
    axes[0].set_ylabel("Desviación [°]")
    axes[1].legend()
    fig.savefig(figuras / "regulacion_2gdl.pdf")
    fig.savefig(figuras / "regulacion_2gdl.png", dpi=180)
    plt.close(fig)

    fig, axes = plt.subplots(3, 1, figsize=(8.2, 5.5), sharex=True, layout="constrained")
    for i, (axis, title) in enumerate(zip(axes, ("Lazo abierto $G_nK$", "Sensibilidad $S_o$", "Sensibilidad complementaria $T_o$"))):
        for j, color in enumerate(("#17699b", "#b37326")):
            mags = np.maximum(frecuencia_datos[:, 1 + 2 * i + j], 1e-15)
            axis.semilogx(frecuencia_datos[:, 0], 20 * np.log10(mags), color=color,
                         label=rf"$\sigma_{j+1}$")
        axis.set(title=title, ylabel="Magnitud [dB]")
        axis.grid(which="both", alpha=0.24)
    axes[0].legend(loc="upper right")
    axes[-1].set_xlabel("Frecuencia [rad/s]")
    fig.savefig(figuras / "frecuencia_2gdl.pdf")
    fig.savefig(figuras / "frecuencia_2gdl.png", dpi=180)
    plt.close(fig)


if __name__ == "__main__":
    main()
