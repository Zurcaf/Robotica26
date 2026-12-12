"""Tarefa 2: espetro do ruído em repouso (ensaio A).

    python src/t2_espetro.py                                   # ensaio A de 02/12
    python src/t2_espetro.py data/<ficheiro>.csv --allan 385 1058

Calcula a densidade espetral de potência (método de Welch) de cada eixo do
giroscópio e do acelerómetro e imprime:
  - a densidade de ruído branco, lida no patamar do espetro (mediana entre
    20 e 80 Hz), em °/s/√Hz e mg/√Hz;
  - a risca mais alta entre 2 e 50 Hz, quantas vezes está acima do patamar e
    o valor RMS na banda de ±1 Hz em torno dela;
  - o valor RMS nessa banda minuto a minuto, no eixo onde a risca é maior
    (mostra se a oscilação é excitada e depois decai).
O troço dado em --allan (em segundos) é o usado para o patamar e para a
risca; a evolução minuto a minuto usa o registo completo.
Figura em resultados/mao/t2_espetro.png.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.signal import butter, sosfiltfilt, welch

sys.path.insert(0, str(Path(__file__).resolve().parent))
import imu_io                      # noqa: E402
from imu_io import DADOS, LAB3     # noqa: E402

PADRAO = DADOS / "2026-12-02_143924_A_parado.csv"
EIXOS = "xyz"


def espetro(x, fs):
    """Densidade espetral de amplitude (unidade/√Hz), segmentos de 20 s."""
    f, p = welch(x - x.mean(0), fs=fs, nperseg=int(20 * fs), axis=0)
    return f, np.sqrt(p)


def rms_banda(x, fs, f0, meia_largura=1.0):
    sos = butter(4, [f0 - meia_largura, f0 + meia_largura], btype="band", fs=fs, output="sos")
    return sosfiltfilt(sos, x - x.mean(0), axis=0)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("ficheiro", nargs="?", default=str(PADRAO))
    ap.add_argument("--allan", nargs=2, type=float, default=(385.0, 1058.0), metavar=("T0", "T1"),
                    help="troço sem perturbações [s] (por omissão: 385 a 1058 s)")
    ap.add_argument("--saida", default=str(LAB3 / "resultados" / "mao"))
    a = ap.parse_args()

    reg = imu_io.ler(a.ficheiro)
    fs = reg.fs
    limpo = reg.troço(*a.allan)
    print(f"{Path(a.ficheiro).name}: {len(reg) / fs:.0f} s a {fs:.1f} Hz; troço {a.allan[0]:.0f}-{a.allan[1]:.0f} s")

    f, dg = espetro(limpo.gyro, fs)
    _, da = espetro(limpo.acc * 1000, fs)          # mg
    patamar = (f > 20) & (f < 80)
    banda = (f > 2) & (f < 50)
    ng, na = np.median(dg[patamar], 0), np.median(da[patamar], 0)
    print("\nDensidade de ruído branco (patamar de 20 a 80 Hz):")
    print("  giroscópio   [°/s/√Hz]: " + "  ".join(f"{EIXOS[i]} {ng[i]:.4f}" for i in range(3)))
    print("  acelerómetro [mg/√Hz]:  " + "  ".join(f"{EIXOS[i]} {na[i]:.3f}" for i in range(3)))

    print("\nRisca mais alta entre 2 e 50 Hz (giroscópio):")
    pico = []
    for i in range(3):
        k = np.argmax(np.where(banda, dg[:, i], 0))
        rms = rms_banda(limpo.gyro[:, i], fs, f[k]).std()
        pico.append((f[k], dg[k, i] / ng[i], rms))
        print(f"  {EIXOS[i]}: {f[k]:.2f} Hz, {dg[k, i] / ng[i]:.0f} vezes o patamar, {rms:.3f} °/s RMS em ±1 Hz")
    eixo = int(np.argmax([p[1] for p in pico]))
    f0 = pico[eixo][0]

    y = rms_banda(reg.gyro[:, eixo], fs, f0)
    n = int(60 * fs)
    por_minuto = [y[k:k + n].std() for k in range(0, len(y) - n + 1, n)]
    print(f"\nRMS em {f0:.1f} ± 1 Hz, giroscópio {EIXOS[eixo]}, minuto a minuto [°/s] (registo completo):")
    print("  " + " ".join(f"{v:.2f}" for v in por_minuto))

    fig, ax = plt.subplots(1, 2, figsize=(10, 3.6))
    for i in range(3):
        ax[0].loglog(f[1:], dg[1:, i], lw=0.8, label=EIXOS[i])
    ax[0].axvline(f0, color="0.6", ls=":", lw=0.8)
    ax[0].set(xlabel="frequência [Hz]", ylabel="giroscópio [°/s/√Hz]",
              title=f"Espetro em repouso (risca a {f0:.1f} Hz)")
    ax[0].legend(title="eixo")
    ax[0].grid(alpha=0.3, which="both")
    ax[1].bar(np.arange(len(por_minuto)) + 0.5, por_minuto, width=0.9)
    ax[1].set(xlabel="tempo [min]", ylabel=f"RMS em {f0:.1f} ± 1 Hz [°/s]",
              title=f"Oscilação no eixo {EIXOS[eixo]} ao longo do registo")
    ax[1].grid(alpha=0.3)
    fig.tight_layout()
    saida = Path(a.saida)
    saida.mkdir(parents=True, exist_ok=True)
    fig.savefig(saida / "t2_espetro.png", dpi=150)
    print(f"\nFigura: {saida / 't2_espetro.png'}")


if __name__ == "__main__":
    main()
