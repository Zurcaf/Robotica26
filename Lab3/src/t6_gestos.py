"""Tarefa 6: gestos e estimação da trajetória (orientação pela fusão da T5,
posição por dupla integração, correção entre repousos).

Uso, a partir de Lab3/:

    .venv\\Scripts\\python src\\t6_gestos.py            # robô (deriva normal e lento, acenar) + mão (F1, F2)

Passos (secoes/t6.tex):
  1. orientação q(t) com a CI da Tarefa 5 (melhor w fixo, ou o dinâmico ||a|−1|);
  2. aceleração no mundo: a_w = R(q)·a − g (a calibrada, em g → m/s²);
  3. v = ∫a_w, p = ∫v;
  4. correção entre repousos: nos troços parados (detetados SÓ pela IMU) a
     velocidade verdadeira é zero; o erro de velocidade entre dois repousos
     tira-se como uma rampa (interpolação linear do v integrado entre os
     repousos), e só depois se integra para a posição;
  5. previsão do erro ½·b·t²: b = desvio do acelerómetro (sem calibrar) ou
     g·sin(erro de inclinação) (calibrado).

Validação no robô: o ensaio "deriva" (soco de 300 mm em 2 s, volta, e um
quadrado de 150 × 200 mm) a velocidade normal e a meia velocidade, contra a
posição do robô. À mão: F1 (acenar) e F2 (soco de 30 cm ao longo da régua),
sem verdade: a referência é a régua e o ±30° do guião.
"""
from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parent / "robo"))
import calibracao as cal  # noqa: E402
import imu_io  # noqa: E402
import orientacao as ori  # noqa: E402
from imu_io import DADOS, LAB3  # noqa: E402
from t5_fusao import SIGMA_A_MESA, SIGMA_A_ROBO, fundir  # noqa: E402

G0 = 9.80665
# da Tarefa 5 (t5_fusao.py, escolhidos na sessão 1 do robô)
W_FIXO = 1.6e-4
W_DIN, CRIT_DIN = 3.2e-4, (0.01, math.inf, math.inf)       # dinâmico: só ||a|−1|, limiar 0,01 g
ROBO = {"deriva (normal)": "2026-11-20_120335_deriva", "deriva (meia velocidade)": "2026-11-20_120210_deriva",
        "acenar": "2026-11-20_121712_acenar"}
MAO = {"F1 acenar": "2026-12-02_151026_F1_acenar_4", "F2 soco": "2026-12-02_151258_F2_soco_2"}


# ------------------------------------------------------------------ posição
def acel_mundo(reg, q):
    """Aceleração no referencial do mundo sem a gravidade, m/s² (N,3)."""
    return (ori.qrodar(q, reg.acc) - [0.0, 0.0, 1.0]) * G0


def integrar(reg, aw, tr, corrigir=True):
    """Posição (N,3) em m, a partir do fim do 1.º repouso (antes disso: 0).
    corrigir=True: velocidade zero em todos os repousos e rampa entre eles."""
    i0 = tr[0][1] - 1
    dt = np.diff(reg.t, prepend=reg.t[0])
    v = np.zeros_like(aw)
    v[i0:] = np.cumsum(aw[i0:] * dt[i0:, None], axis=0) - aw[i0] * dt[i0]
    if corrigir:
        parado = np.zeros(len(v), bool)
        for a, b in tr:
            parado[a:b] = True
        parado[:i0 + 1] = True
        idx = np.flatnonzero(parado)
        for k in range(3):
            v[:, k] -= np.interp(np.arange(len(v)), idx, v[idx, k])
        v[parado] = 0.0
    p = np.cumsum(v * dt[:, None], axis=0)
    return p, i0


def repousos(reg, robo=True):
    if robo:   # servos ligados: o "parado" do robô vibra ~1 °/s
        return cal.troços_parados(reg, lim_w=3.0, lim_a=0.03, dur_min=0.4, margem=0.1)
    return cal.troços_parados(reg, lim_w=8.0, lim_a=0.06, dur_min=1.0)


# ------------------------------------------------------------------ robô
def robo(saida):
    from verdade import verdade_para_imu
    C = cal.Calibracao.carregar(LAB3 / "resultados" / "real" / "calibracao_robo.json")
    b_acc = float(np.linalg.norm(C.bias_a))                   # g, o que fica sem calibrar
    res = {}
    print("ROBÔ — erro de posição contra o robô [cm]: no fim do soco (ponta), máximo e final")
    for nome, pref in ROBO.items():
        raw = imu_io.ler(DADOS / f"{pref}_imu.csv")
        reg = C.aplicar(raw)
        ver, pos, _ = verdade_para_imu(raw, DADOS / f"{pref}_robo.csv")
        tr = repousos(reg)
        q = fundir(reg.acc, reg.gyro, reg.t, ver[0], W_FIXO, sigma_a=SIGMA_A_ROBO)[0]
        q_raw = fundir(raw.acc, raw.gyro, raw.t, ver[0], W_FIXO, sigma_a=SIGMA_A_ROBO)[0]
        e_incl = float(np.sqrt(np.mean(ori.erro_inclinacao(q, ver) ** 2)))
        variantes = {
            "sem calibrar, sem correção": integrar(raw, acel_mundo(raw, q_raw), tr, False),
            "calibrado, sem correção": integrar(reg, acel_mundo(reg, q), tr, False),
            "calibrado + repousos": integrar(reg, acel_mundo(reg, q), tr, True),
            "calibrado + repousos, só giroscópio": integrar(
                reg, acel_mundo(reg, fundir(reg.acc, reg.gyro, reg.t, ver[0], 0.0)[0]), tr, True),
        }
        i0 = variantes["calibrado + repousos"][1]
        p_ver = (pos - pos[i0]) / 1000.0                       # mm -> m, a partir do mesmo instante
        p_ver[:i0] = 0.0
        # ponta do soco: o ponto mais longe da partida na verdade (só nos ensaios deriva)
        i_ponta = int(np.argmax(np.linalg.norm(p_ver, axis=1)))
        res[nome] = dict(reg=reg, tr=tr, i0=i0, p_ver=p_ver, var=variantes, e_incl=e_incl, b_acc=b_acc,
                         i_ponta=i_ponta)
        print(f"  {nome}  (repousos IMU: {len(tr)}, erro de inclinação RMS {e_incl:.2f}°, "
              f"percurso máx {100 * np.linalg.norm(p_ver, axis=1).max():.0f} cm)")
        for k, (p, _) in variantes.items():
            e = np.linalg.norm(p - p_ver, axis=1)
            print(f"    {k:38s} ponta {100 * e[i_ponta]:9.1f}   máx {100 * e.max():9.1f}   final {100 * e[-1]:9.1f}")
    figura_deriva(res, saida)
    return res


def figura_deriva(res, saida):
    r = res["deriva (normal)"]
    reg, i0, p_ver = r["reg"], r["i0"], r["p_ver"]
    t = reg.t - reg.t[i0]
    fig, axs = plt.subplots(1, 2, figsize=(11, 4.2), gridspec_kw={"width_ratios": [1.5, 1]})
    cores = {"sem calibrar, sem correção": "C7", "calibrado, sem correção": "C1", "calibrado + repousos": "C2",
             "calibrado + repousos, só giroscópio": "C0"}
    for k, (p, _) in r["var"].items():
        e = np.linalg.norm(p - p_ver, axis=1)
        axs[0].semilogy(t[i0:], np.clip(100 * e[i0:], 1e-2, None), color=cores[k], lw=1, label=k)
    tt = np.linspace(0, t[-1], 200)
    b_cal = G0 * math.sin(math.radians(r["e_incl"]))
    axs[0].semilogy(tt, 100 * 0.5 * r["b_acc"] * G0 * tt ** 2, "k--", lw=0.8,
                    label=f"½·b·t², b = {1000 * r['b_acc']:.0f} mg (desvio por calibrar)")
    axs[0].semilogy(tt, 100 * 0.5 * b_cal * tt ** 2, "k:", lw=1,
                    label=f"½·b·t², b = g·sin {r['e_incl']:.1f}° (inclinação)")
    for a, b in r["tr"]:
        if b > i0:
            axs[0].axvspan(t[max(a, i0)], t[b - 1], color="0.9", zorder=0)
    axs[0].set_ylim(0.1, 3e3), axs[0].set_xlim(0, t[-1])
    axs[0].set_xlabel("t desde o início do movimento [s]  (cinzento: repousos detetados pela IMU)")
    axs[0].set_ylabel("erro de posição [cm]"), axs[0].grid(alpha=0.3, which="both"), axs[0].legend(fontsize=7)
    axs[0].set_title("Robô, ensaio deriva (soco 300 mm + quadrado 150×200 mm)", fontsize=9)
    axs[1].plot(100 * p_ver[:, 0], 100 * p_ver[:, 1], "k", lw=3, alpha=0.3, label="robô")
    for nome, cor in (("deriva (normal)", "C2"), ("deriva (meia velocidade)", "C3")):
        rr = res[nome]
        p = rr["var"]["calibrado + repousos"][0]
        axs[1].plot(100 * p[:, 0], 100 * p[:, 1], color=cor, lw=1,
                    label=f"IMU, {nome[8:-1]} ({len(rr['tr'])} repousos)")
    axs[1].set_aspect("equal"), axs[1].grid(alpha=0.3), axs[1].legend(fontsize=7)
    axs[1].set_xlabel("x [cm]"), axs[1].set_ylabel("y [cm]"), axs[1].set_title("Trajetória vista de cima", fontsize=9)
    fig.tight_layout(), fig.savefig(saida / "deriva.png", dpi=200), plt.close(fig)
    print(f"Figura: {saida / 'deriva.png'}")


# ------------------------------------------------------------------ mão
def mao(saida):
    C = cal.Calibracao.carregar(LAB3 / "resultados" / "mao" / "calibracao.json")
    fig, axs = plt.subplots(2, 2, figsize=(11, 6.5))
    print("\nMÃO — sem verdade (referências: ±30° no acenar, régua de 30 cm no soco)")
    for col, (nome, pref) in enumerate(MAO.items()):
        reg = C.aplicar(imu_io.ler(DADOS / f"{pref}.csv"))
        tr = repousos(reg, robo=False)
        a0 = reg.acc[tr[0][0]:tr[0][1]].mean(0)
        q0 = ori.de_euler(*ori.inclinometro(a0), 0.0)
        ests = {"acelerómetro": fundir(reg.acc, reg.gyro, reg.t, q0, 1.0, sigma_a=SIGMA_A_MESA)[0],
                "giroscópio": fundir(reg.acc, reg.gyro, reg.t, q0, 0.0, sigma_a=SIGMA_A_MESA)[0],
                f"CI w = {W_FIXO:.0e}": fundir(reg.acc, reg.gyro, reg.t, q0, W_FIXO, sigma_a=SIGMA_A_MESA)[0],
                "CI dinâmico": fundir(reg.acc, reg.gyro, reg.t, q0, W_DIN, sigma_a=SIGMA_A_MESA, crit=CRIT_DIN)[0]}
        # ângulo de rotação desde a partida (independente dos eixos da mão)
        ax = axs[0, col]
        for k, qq in ests.items():
            ang = ori.angulo_entre(np.broadcast_to(qq[tr[0][1] - 1], qq.shape), qq)
            ax.plot(reg.t, ang, lw=0.9, label=k)
        ax.set_ylabel("rotação desde a partida [°]"), ax.set_xlabel("t [s]"), ax.grid(alpha=0.3)
        ax.set_title(f"{nome} ({pref[11:17]})", fontsize=9), ax.legend(fontsize=7)
        for a, b in tr:
            ax.axvspan(reg.t[a], reg.t[b - 1], color="0.9", zorder=0)
        qf = ests[f"CI w = {W_FIXO:.0e}"]
        eu = ori.para_euler(qf)
        print(f"  {nome}: repousos {[(round(reg.t[a], 1), round(reg.t[b - 1], 1)) for a, b in tr]}")
        print(f"    amplitude (CI fixo): rolamento {np.ptp(eu[:, 0]):.0f}°, arfagem {np.ptp(eu[:, 1]):.0f}°, "
              f"rotação máx desde a partida {ori.angulo_entre(np.broadcast_to(qf[tr[0][1]-1], qf.shape), qf).max():.0f}°")
        ax = axs[1, col]
        for k, cor in ((f"CI w = {W_FIXO:.0e}", "C2"), ("acelerómetro", "C1")):
            p_s, _ = integrar(reg, acel_mundo(reg, ests[k]), tr, False)
            p_c, _ = integrar(reg, acel_mundo(reg, ests[k]), tr, True)
            d_c = np.linalg.norm(p_c, axis=1)
            ax.plot(reg.t, 100 * d_c, color=cor, lw=1.2, label=f"{k}, com repousos")
            if k.startswith("CI"):
                ax.plot(reg.t, 100 * np.linalg.norm(p_s, axis=1), color=cor, lw=0.8, ls="--",
                        label=f"{k}, sem correção")
                print(f"    distância à partida (CI fixo, com repousos): máx {100 * d_c.max():.1f} cm "
                      f"aos {reg.t[d_c.argmax()]:.1f} s, final {100 * d_c[-1]:.1f} cm; "
                      f"sem correção: final {100 * np.linalg.norm(p_s[-1]):.0f} cm")
        if "soco" in nome:
            ax.axhline(30, color="k", ls=":", lw=1, label="régua: 30 cm")
        ax.set_ylim(0, 60 if "soco" in nome else 150)
        ax.set_ylabel("distância à partida [cm]"), ax.set_xlabel("t [s]"), ax.grid(alpha=0.3), ax.legend(fontsize=7)
    fig.tight_layout(), fig.savefig(saida / "gestos.png", dpi=200), plt.close(fig)
    print(f"Figura: {saida / 'gestos.png'}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--saida", default=str(LAB3 / "resultados" / "t6"))
    a = ap.parse_args()
    saida = Path(a.saida)
    saida.mkdir(parents=True, exist_ok=True)
    robo(saida)
    mao(saida)


if __name__ == "__main__":
    main()
