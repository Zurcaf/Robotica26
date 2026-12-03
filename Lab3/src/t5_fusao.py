"""Tarefa 5: fusão do inclinómetro (T3) com o giroscópio (T4) por Covariance
Intersection, com peso fixo (varrimento) e peso dinâmico, contra a verdade do robô.

Uso, a partir de Lab3/:

    .venv\\Scripts\\python src\\t5_fusao.py                 # ensaios do robô de 20/11 (predefinido)
    .venv\\Scripts\\python src\\t5_fusao.py --mao           # + figura com o D/D2 à mão (sem verdade)

Como funciona (secoes/t5.tex):
  - previsão: q⁻ = q ⊗ exp(ω Δt), P_g = P + Q (Q = ruído do giroscópio + resto do desvio)
  - medida: a vertical medida pelo acelerómetro, a/|a|, com variância P_a
  - CI:  P⁻¹ = w P_a⁻¹ + (1−w) P_g⁻¹ ;  a estimativa anda k = (w/P_a)·P do ângulo
    entre a vertical prevista e a medida (fusão na vertical, não em ângulos de
    Euler: não há singularidade a 90° de arfagem). w=0: só giroscópio; w=1: só acelerómetro.
  - dinâmico: P_a aumenta com os critérios ||a|−1|, |ω| e a inovação (ângulo
    entre a vertical prevista e a medida); o peso efetivo em cada instante é o
    w da CI que dá o mesmo resultado, w_ef = w₀ / (w₀ + (1−w₀)·P_a/P_a0).
  - os limiares do dinâmico e o melhor w fixo escolhem-se na 1.ª sessão e
    avaliam-se na 2.ª (não se avalia nos mesmos dados com que se ajusta).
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

D2R = math.pi / 180
# ensaios do robô (sessão 1 = ajustar, sessão 2 = avaliar)
ENSAIOS = {
    "inclinacoes": ("2026-11-20_113320", "2026-11-20_121211"),   # D: lento
    "abanar": ("2026-11-20_114629", "2026-11-20_121424"),        # D2: com abanões
    "vaivem": ("2026-11-20_114744", "2026-11-20_121555"),        # D3: aceleração sem rodar
    "acenar": ("2026-11-20_114905", "2026-11-20_121712"),        # gesto da Tarefa 6
}
W_GRELHA = np.r_[0.0, np.logspace(-5, 0, 26)]
SIGMA_A_ROBO = 0.8      # ° — ruído do inclinómetro com os servos ligados (motores_ligados, 20/11)
SIGMA_A_MESA = 0.12     # ° — na mesa (ensaio A de 02/12)
RUIDO_G = 0.004         # °/s/√Hz (Allan, Tarefa 2)
DESVIO_RES = 0.02       # °/s — o que sobra do desvio do giroscópio depois de calibrar


# ------------------------------------------------------------------ CI na vertical
def fundir(acc, gyro, t, q0, w, sigma_a=SIGMA_A_ROBO, crit=None):
    """Devolve (q (N,4), w_efetivo (N,)). crit = (s_a [g], s_w [°/s], s_i [°]) liga o
    peso dinâmico: P_a = P_a0·(1 + (Δ|a|/s_a)² + (|ω|/s_w)² + (inov/s_i)²); None = fixo.
    Critério desligado = limiar math.inf."""
    n = len(t)
    q = np.empty((n, 4))
    w_ef = np.empty(n)
    qw, qx, qy, qz = (float(v) for v in q0)
    Pa0 = (sigma_a * D2R) ** 2
    dt_med = float(np.median(np.diff(t)))
    Q = (RUIDO_G * D2R) ** 2 * dt_med + (DESVIO_RES * D2R * dt_med) ** 2
    P = Pa0
    wr = np.radians(gyro)
    an = np.linalg.norm(acc, axis=1)
    wn = np.linalg.norm(gyro, axis=1)
    ac = acc / an[:, None]
    for k in range(n):
        if k:
            dt = t[k] - t[k - 1]
            vx, vy, vz = (wr[k] + wr[k - 1]) * (0.5 * dt)
            th = math.sqrt(vx * vx + vy * vy + vz * vz)
            if th > 1e-12:
                s = math.sin(th / 2) / th
                dw, dx, dy, dz = math.cos(th / 2), vx * s, vy * s, vz * s
                qw, qx, qy, qz = (qw * dw - qx * dx - qy * dy - qz * dz, qw * dx + qx * dw + qy * dz - qz * dy,
                                  qw * dy - qx * dz + qy * dw + qz * dx, qw * dz + qx * dy - qy * dx + qz * dw)
            P = P + Q
        # vertical prevista no referencial do sensor: R(q)ᵀ·z
        gx = 2 * (qx * qz - qw * qy)
        gy = 2 * (qy * qz + qw * qx)
        gz = qw * qw - qx * qx - qy * qy + qz * qz
        mx, my, mz = ac[k]
        cx, cy, cz = gy * mz - gz * my, gz * mx - gx * mz, gx * my - gy * mx      # g_prev × g_med
        sn = math.sqrt(cx * cx + cy * cy + cz * cz)
        inov = math.atan2(sn, gx * mx + gy * my + gz * mz)                        # rad
        Pa = Pa0
        if crit is not None:
            sa, sw, si = crit
            Pa = Pa0 * (1 + ((an[k] - 1) / sa) ** 2 + (wn[k] / sw) ** 2 + (inov / (si * D2R)) ** 2)
        if w <= 0:
            kk, Pn = 0.0, P
        elif w >= 1:
            kk, Pn = 1.0, Pa
        else:
            Pn = 1.0 / (w / Pa + (1 - w) / P)
            kk = w / Pa * Pn
        w_ef[k] = w / (w + (1 - w) * Pa / Pa0) if 0 < w < 1 else w
        if kk > 0 and sn > 1e-12:
            # rodar o sensor de −k·inov em torno de n = g_prev×g_med (no referencial do sensor):
            # a vertical vista pelo sensor anda k·inov em direção à medida
            a_ = -kk * inov / 2
            s = math.sin(a_) / sn
            dw, dx, dy, dz = math.cos(a_), cx * s, cy * s, cz * s
            qw, qx, qy, qz = (qw * dw - qx * dx - qy * dy - qz * dz, qw * dx + qx * dw + qy * dz - qz * dy,
                              qw * dy - qx * dz + qy * dw + qz * dx, qw * dz + qx * dy - qy * dx + qz * dw)
        nq = math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz)
        qw, qx, qy, qz = qw / nq, qx / nq, qy / nq, qz / nq
        P = Pn
        q[k] = (qw, qx, qy, qz)
    return q, w_ef


# ------------------------------------------------------------------ dados
def carregar(prefixo, C):
    from verdade import verdade_para_imu
    reg = C.aplicar(imu_io.ler(DADOS / f"{prefixo}_{nome_de(prefixo)}_imu.csv"))
    ver, _, info = verdade_para_imu(imu_io.ler(DADOS / f"{prefixo}_{nome_de(prefixo)}_imu.csv"),
                                    DADOS / f"{prefixo}_{nome_de(prefixo)}_robo.csv")
    q0 = ver[0]                     # partida igual para todos os métodos: só se compara a deriva/erro
    m = np.ones(len(reg.t), bool)
    m[: int(0.5 * reg.fs)] = m[-int(0.5 * reg.fs):] = False
    return reg, ver, q0, m


def nome_de(prefixo):
    for k, (s1, s2) in ENSAIOS.items():
        if prefixo in (s1, s2):
            return k
    raise KeyError(prefixo)


def erros(q, ver, m):
    e = ori.erro_inclinacao(q, ver)[m]
    return float(np.sqrt(np.mean(e ** 2))), float(e.max())


# ------------------------------------------------------------------ principal
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cal", default=str(LAB3 / "resultados" / "real" / "calibracao_robo.json"))
    ap.add_argument("--saida", default=str(LAB3 / "resultados" / "t5"))
    ap.add_argument("--mao", action="store_true", help="também a figura do D/D2 à mão (sem verdade)")
    a = ap.parse_args()
    C = cal.Calibracao.carregar(a.cal)
    saida = Path(a.saida)
    saida.mkdir(parents=True, exist_ok=True)

    dados = {k: [carregar(p, C) for p in v] for k, v in ENSAIOS.items()}

    # 1) varrimento do w fixo, em cada ensaio e sessão
    print("Varrimento do peso fixo w (erro de inclinação RMS contra o robô, °)")
    curvas = {}
    for k, ses in dados.items():
        curvas[k] = []
        for reg, ver, q0, m in ses:
            curvas[k].append(np.array([erros(fundir(reg.acc, reg.gyro, reg.t, q0, w)[0], ver, m)[0]
                                       for w in W_GRELHA]))
        c1, c2 = curvas[k]
        print(f"  {k:12s} melhor w: sessão 1 {W_GRELHA[c1.argmin()]:.1e} ({c1.min():.2f}°), "
              f"sessão 2 {W_GRELHA[c2.argmin()]:.1e} ({c2.min():.2f}°)")

    # o melhor w fixo "geral": o que minimiza a soma dos erros dos 4 ensaios na sessão 1
    soma1 = sum(curvas[k][0] / curvas[k][0].min() for k in curvas)
    w_best = float(W_GRELHA[soma1.argmin()])
    w_lento = float(W_GRELHA[curvas["inclinacoes"][0].argmin()])
    print(f"\nMelhor w fixo (sessão 1, todos os ensaios): {w_best:.1e};  só no lento: {w_lento:.1e}")

    # 2) peso dinâmico: w₀ (o peso quando nada indica aceleração) e limiares escolhidos
    #    na sessão 1 (pequena grelha); custo = soma dos erros relativos ao melhor fixo.
    #    Cada critério sozinho (com o seu limiar) e os três juntos.
    def custo(w0, cr):
        c = 0.0
        for k, ses in dados.items():
            reg, ver, q0, m = ses[0]
            c += erros(fundir(reg.acc, reg.gyro, reg.t, q0, w0, crit=cr)[0], ver, m)[0] / curvas[k][0].min()
        return c

    W0 = np.logspace(-4, -1, 7)
    INF = math.inf
    opcoes = {"||a|−1|": [(sa, INF, INF) for sa in (0.01, 0.02, 0.05, 0.1)],
              "|ω|": [(INF, sw, INF) for sw in (10, 20, 60, 150)],
              "inovação": [(INF, INF, si) for si in (0.5, 1, 2, 4)]}
    opcoes["os três"] = [(sa, sw, si) for sa in (0.01, 0.02, INF) for sw in (60, 150, INF) for si in (1, 2, 4, INF)]
    dinamicos = {}
    for nome, lista in opcoes.items():
        g = [(float(w0), cr) for w0 in W0 for cr in lista]
        w0, cr = g[int(np.argmin([custo(*x) for x in g]))]
        dinamicos[nome] = (w0, cr)
        print(f"Peso dinâmico, {nome:9s}: w₀ = {w0:.1e}, limiares Δ|a| {cr[0]} g, |ω| {cr[1]} °/s, inovação {cr[2]}°")
    w_din, crit = dinamicos["os três"]

    # 3) tabela na sessão 2 (avaliação)
    metodos = {"acelerómetro (T3)": dict(w=1.0), "giroscópio (T4)": dict(w=0.0),
               f"CI w fixo = {w_best:.0e}": dict(w=w_best), f"CI w fixo = {w_lento:.0e} (lento)": dict(w=w_lento),
               }
    metodos.update({f"CI dinâmico, {n}": dict(w=w0, crit=c) for n, (w0, c) in dinamicos.items()})
    print("\nErro de inclinação na SESSÃO 2 (avaliação), RMS / máx [°]")
    print(f"  {'método':34s}" + "".join(f"{k:>18s}" for k in dados))
    tabela = {}
    for nome, kw in metodos.items():
        lin = []
        for k, ses in dados.items():
            reg, ver, q0, m = ses[1]
            lin.append(erros(fundir(reg.acc, reg.gyro, reg.t, q0, **kw)[0], ver, m))
        tabela[nome] = lin
        print(f"  {nome:34s}" + "".join(f"{r:8.2f} /{x:7.2f}  " for r, x in lin))

    # 4) figura 6: erro em função de w (sessão 2) + peso dinâmico no abanar
    fig, axs = plt.subplots(2, 1, figsize=(7.5, 6.5))
    wx = np.where(W_GRELHA == 0, 3e-6, W_GRELHA)
    for k, cor in zip(dados, ("C0", "C1", "C2", "C3")):
        c = curvas[k][1]
        axs[0].semilogx(wx, c, "-o", ms=3, color=cor, label=k)
        axs[0].semilogx(wx[c.argmin()], c.min(), "*", ms=14, color=cor, mec="k")
    axs[0].set_yscale("log"), axs[0].set_xlabel("peso w do acelerómetro (w=0 desenhado à esquerda)")
    axs[0].set_ylabel("erro de inclinação RMS [°]"), axs[0].grid(alpha=0.3, which="both")
    axs[0].legend(fontsize=8), axs[0].set_title("Sessão 2 do robô; ★ = melhor w fixo de cada ensaio", fontsize=9)
    reg, ver, q0, m = dados["abanar"][1]
    qd, wd = fundir(reg.acc, reg.gyro, reg.t, q0, w_din, crit=crit)
    axs[1].semilogy(reg.t, np.clip(wd, 1e-7, 1), color="C3", lw=0.8, label="w efetivo (dinâmico)")
    axs[1].axhline(w_din, color="k", ls="--", lw=0.8, label=f"w₀ = {w_din:.0e}")
    axs[1].axhline(w_best, color="C2", ls=":", lw=1, label=f"melhor w fixo = {w_best:.0e}")
    axs[1].set_ylabel("peso do acelerómetro"), axs[1].set_xlabel("t [s] — ensaio abanar (sessão 2)")
    axs[1].grid(alpha=0.3), axs[1].legend(fontsize=8)
    fig.tight_layout(), fig.savefig(saida / "fusao_w.png", dpi=200), plt.close(fig)

    # 5) figura 5: abanar (sessão 2) no tempo, os métodos e o erro
    fig, axs = plt.subplots(3, 1, figsize=(8, 7.5), sharex=True)
    ests = {"acelerómetro": fundir(reg.acc, reg.gyro, reg.t, q0, 1.0)[0],
            "giroscópio": fundir(reg.acc, reg.gyro, reg.t, q0, 0.0)[0],
            "CI fixo": fundir(reg.acc, reg.gyro, reg.t, q0, w_best)[0], "CI dinâmico": qd}
    cores = {"acelerómetro": "C1", "giroscópio": "C0", "CI fixo": "C2", "CI dinâmico": "C3"}
    ev = ori.para_euler(ver)
    for j, nm in enumerate(("rolamento", "arfagem")):
        axs[j].plot(reg.t, ev[:, j], "k", lw=2.5, alpha=0.3, label="robô")
        for n, qq in ests.items():
            axs[j].plot(reg.t, ori.para_euler(qq)[:, j], color=cores[n], lw=0.8, label=n)
        axs[j].set_ylabel(f"{nm} [°]"), axs[j].grid(alpha=0.3)
    axs[0].legend(fontsize=8, ncol=5)
    for n, qq in ests.items():
        axs[2].plot(reg.t, np.clip(ori.erro_inclinacao(qq, ver), 1e-3, None), color=cores[n], lw=0.8, label=n)
    axs[2].set_yscale("log"), axs[2].set_ylabel("erro de inclinação [°]"), axs[2].set_xlabel("t [s]")
    axs[2].grid(alpha=0.3, which="both")
    fig.tight_layout(), fig.savefig(saida / "fusao_tempo.png", dpi=200), plt.close(fig)
    print(f"\nFiguras: {saida / 'fusao_w.png'}, {saida / 'fusao_tempo.png'}")

    if a.mao:
        figura_mao(saida, w_best, w_din, crit)


def figura_mao(saida, w_best, w_din, crit):
    """D e D2 à mão (02/12): sem verdade; o acelerómetro nas paragens é a referência."""
    Cm = cal.Calibracao.carregar(LAB3 / "resultados" / "mao" / "calibracao.json")
    for nome in ("2026-12-02_150147_D_inclinacoes_1", "2026-12-02_150528_D2_abanar"):
        reg = Cm.aplicar(imu_io.ler(DADOS / f"{nome}.csv"))
        tr = cal.troços_parados(reg, lim_w=1.5, lim_a=0.015, dur_min=1.5)
        a0 = reg.acc[tr[0][0]:tr[0][1]].mean(0)
        q0 = ori.de_euler(*ori.inclinometro(a0), 0.0)
        i0 = tr[0][0]
        sl = slice(i0, None)                    # começa na 1.ª paragem (atitude conhecida)
        ests = {"acelerómetro": (1.0, None), "giroscópio": (0.0, None), "CI fixo": (w_best, None),
                "CI dinâmico": (w_din, crit)}
        fig, axs = plt.subplots(2, 1, figsize=(8, 5), sharex=True)
        for n, (w, cr) in ests.items():
            qq, _ = fundir(reg.acc[sl], reg.gyro[sl], reg.t[sl], q0, w, sigma_a=SIGMA_A_MESA, crit=cr)
            eu = ori.para_euler(qq)
            for j in range(2):
                axs[j].plot(reg.t[sl], eu[:, j], lw=0.8, label=n)
        for j, nm in enumerate(("rolamento", "arfagem")):
            axs[j].set_ylabel(f"{nm} [°]"), axs[j].grid(alpha=0.3)
        axs[0].legend(fontsize=8, ncol=4), axs[1].set_xlabel("t [s]")
        axs[0].set_title(f"{nome} (à mão, sem verdade)", fontsize=9)
        fig.tight_layout(), fig.savefig(saida / f"fusao_{nome}.png", dpi=200), plt.close(fig)
        print(f"Figura: {saida / f'fusao_{nome}.png'}")


if __name__ == "__main__":
    main()
