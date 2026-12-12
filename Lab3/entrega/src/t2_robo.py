"""Tarefa 2 com o robô: calibração do acelerómetro e do giroscópio com a verdade
dada pela cinemática, calibrando numa sessão e verificando noutra.

    .venv/bin/python src/t2_robo.py                         # usa os ensaios de 20/11
    .venv/bin/python src/t2_robo.py --cal POSES ROTACOES --val POSES2

Cada argumento é o prefixo de um par de ficheiros (data/<prefixo>_imu.csv e
_robo.csv). Modelos (em g e °/s, no referencial nominal da IMU, R_F_IMU):

    acc  = M_a · g_verdade + b_a      g_verdade = gravidade vista pela IMU (parado)
                                      = R(robô)ᵀ · vertical, com a vertical inclinada
                                        (2 ângulos) em relação ao z da base: a mesa do
                                        robô não está nivelada
    giro = M_g · ω_verdade + b_g      ω_verdade = velocidade angular do robô

M_a e M_g são matrizes 3x3 completas: juntam escala, eixos não perpendiculares
e a rotação da placa na peça. Parado = juntas do robô paradas (a IMU no robô
vibra com os servos, por isso não serve para o decidir). Grava
resultados/real/calibracao_robo.json, que t3_t4_orientacao.py usa com --cal.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np
from scipy.ndimage import uniform_filter1d
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot

AQUI = Path(__file__).resolve().parent
sys.path.insert(0, str(AQUI))
sys.path.insert(0, str(AQUI / "robo"))
import calibracao as cal          # noqa: E402
import imu_io                     # noqa: E402
from imu_io import DADOS, LAB3    # noqa: E402
from verdade import hora_imu, ler_robo, verdade_para_imu   # noqa: E402

PADRAO = {"cal": ["2026-11-20_112716_poses", "2026-11-20_114952_rotacoes"],
          "val": ["2026-11-20_120614_poses"]}


def carregar(prefixo):
    reg = imu_io.ler(DADOS / f"{prefixo}_imu.csv")
    # base nivelada aqui: a inclinação da base é estimada em main()
    q, _, info = verdade_para_imu(reg, DADOS / f"{prefixo}_robo.csv", inclinacao_base=(0.0, 0.0))
    R = Rot.from_quat(q, scalar_first=True)
    # juntas paradas, no instante de cada amostra da IMU
    rob = ler_robo(DADOS / f"{prefixo}_robo.csv")
    tq = hora_imu(reg) + info["desfasamento_s"]
    vj = np.abs(np.gradient(rob["q"], rob["t_host"], axis=0)).max(1)
    vj = uniform_filter1d(vj, 25)
    parado_j = np.interp(tq, rob["t_host"], vj) < 0.2
    dentro = (tq > rob["t_host"][0]) & (tq < rob["t_host"][-1])
    # verdade de ω no referencial da IMU (°/s)
    w = (R[:-1].inv() * R[1:]).as_rotvec() / np.diff(reg.t)[:, None]
    w = np.degrees(np.vstack([w, w[-1:]]))
    return {"nome": prefixo, "reg": reg, "R": R, "w": w, "parado": parado_j & dentro, "dentro": dentro}


def troços(mask, fs, dur_min=1.5, margem=0.3):
    d = np.diff(np.concatenate([[0], mask.astype(int), [0]]))
    m = int(margem * fs)
    return [(a + m, b - m) for a, b in zip(np.flatnonzero(d == 1), np.flatnonzero(d == -1))
            if b - a - 2 * m >= dur_min * fs]


def vertical(inclinacao):
    """Vertical vista na base do robô, para uma inclinação (x, y) em graus."""
    v = np.array([np.tan(np.radians(inclinacao[0])), np.tan(np.radians(inclinacao[1])), 1.0])
    return v / np.linalg.norm(v)


def medias_paradas(s, inclinacao=(0.0, 0.0)):
    tr = troços(s["parado"], s["reg"].fs)
    g = np.array([s["R"][a:b].inv().apply(vertical(inclinacao)).mean(0) for a, b in tr])
    a = np.array([s["reg"].acc[a:b].mean(0) for a, b in tr])
    return g, a, tr


def ajustar_linear(x, y):
    """y ≈ M x + b, por mínimos quadrados. Devolve M, b."""
    X = np.hstack([x, np.ones((len(x), 1))])
    P = np.linalg.lstsq(X, y, rcond=None)[0]
    return P[:3].T, P[3]


def amostras_giro(s, suave=0.1):
    """ω medido e verdadeiro, alisados igual (a vibração dos servos é rápida)."""
    n = max(int(suave * s["reg"].fs), 1)
    gm = uniform_filter1d(s["reg"].gyro, n, axis=0)
    gv = uniform_filter1d(s["w"], n, axis=0)
    ok = s["dentro"].copy()
    ok[:n] = ok[-n:] = False
    return gv[ok], gm[ok]


def erro_acc(C, s, inclinacao=(0.0, 0.0)):
    g, a, _ = medias_paradas(s, inclinacao)
    ac = C.corrigir_acc(a)
    ac /= np.linalg.norm(ac, axis=1, keepdims=True)
    ang = np.degrees(np.arccos(np.clip(np.sum(ac * g / np.linalg.norm(g, axis=1, keepdims=True), 1), -1, 1)))
    mod = np.linalg.norm(C.corrigir_acc(a), axis=1)
    return ang, mod


def erro_giro(C, s):
    gv, gm = amostras_giro(s)
    gc = C.corrigir_gyro(gm)
    mov = np.linalg.norm(gv, axis=1) > 5
    return np.linalg.norm(gc[mov] - gv[mov], axis=1), np.linalg.norm(gm[mov] - gv[mov], axis=1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cal", nargs="+", default=PADRAO["cal"], help="prefixos para calibrar")
    ap.add_argument("--val", nargs="+", default=PADRAO["val"], help="prefixos para verificar")
    ap.add_argument("--saida", default=str(LAB3 / "resultados" / "real" / "calibracao_robo.json"))
    a = ap.parse_args()

    sc = [carregar(p) for p in a.cal]
    sv = [carregar(p) for p in a.val]

    # acelerómetro: médias dos troços parados de todas as sessões de calibração.
    # A inclinação da base (2 ângulos) é ajustada por fora; para cada valor, M_a e
    # b_a saem de um ajuste linear.
    def ajuste_acc(inclinacao):
        G, A = zip(*[medias_paradas(s, inclinacao)[:2] for s in sc])
        G, A = np.vstack(G), np.vstack(A)
        M, b = ajustar_linear(G, A)
        return M, b, (A - G @ M.T - b).ravel()

    for s in sc:
        print(f"{s['nome']}: {len(medias_paradas(s)[2])} troços parados (juntas paradas)")
    r0 = ajuste_acc((0.0, 0.0))[2]
    inclinacao = [float(v) for v in least_squares(lambda x: ajuste_acc(x)[2], [0.0, 0.0]).x]
    M_a, b_a, r1 = ajuste_acc(inclinacao)
    print(f"Inclinação da base do robô: {np.round(inclinacao, 2)}° "
          f"(resíduo do ajuste {1000 * r0.std():.2f} -> {1000 * r1.std():.2f} mg)")
    # giroscópio: todas as amostras (alisadas) das sessões de calibração
    X, Y = zip(*[amostras_giro(s) for s in sc])
    M_g, b_g = ajustar_linear(np.vstack(X), np.vstack(Y))

    C = cal.Calibracao(bias_a=b_a.tolist(), M_a=M_a.tolist(), bias_g=b_g.tolist(), M_g=M_g.tolist(),
                       notas={"origem": "robô (t2_robo.py)", "calibracao": a.cal, "verificacao": a.val,
                              "inclinacao_base_graus": inclinacao})
    C.guardar(a.saida)

    def resumo(M, nome):
        U, S, Vt = np.linalg.svd(M)
        rot = np.degrees(Rot.from_matrix(U @ Vt).as_rotvec())
        print(f"  {nome}: escalas {np.round(S, 4)}, rotação {np.round(rot, 2)}° ({np.linalg.norm(rot):.2f}°)")

    print("\nCalibração:")
    print(f"  desvio do acelerómetro: {np.round(b_a * 1000, 1)} mg")
    resumo(M_a, "acelerómetro")
    print(f"  desvio do giroscópio:   {np.round(b_g, 3)} °/s")
    resumo(M_g, "giroscópio  ")

    print("\nVerificação (sessões que não entraram na calibração):")
    sem = cal.Calibracao()
    for s in sv:
        ang0, mod0 = erro_acc(sem, s)
        ang1, mod1 = erro_acc(C, s, inclinacao)
        angn = erro_acc(C, s)[0]
        e1, e0 = erro_giro(C, s)
        print(f"  {s['nome']}:")
        print(f"    acelerómetro parado, ângulo à gravidade: sem calibrar {np.median(ang0):.2f}° "
              f"(máx {ang0.max():.2f}°), calibrado {np.median(ang1):.2f}° (máx {ang1.max():.2f}°)")
        print(f"    (o mesmo, supondo a base nivelada: {np.median(angn):.2f}°, máx {angn.max():.2f}°)")
        print(f"    |a| parado: sem calibrar {mod0.min():.3f} a {mod0.max():.3f} g, "
              f"calibrado {mod1.min():.4f} a {mod1.max():.4f} g")
        print(f"    giroscópio em movimento, erro |ω|: sem calibrar {np.median(e0):.2f} °/s, "
              f"calibrado {np.median(e1):.2f} °/s (mediana)")
    print(f"\nGravado: {a.saida}")
    figura_giro(sc, M_g, b_g, Path(a.saida).with_name("t2_giro_robo.png"))


def figura_giro(sessoes, M_g, b_g, out):
    """Velocidade angular medida contra a do robô, por eixo, com a reta do ajuste."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    X, Y = zip(*[amostras_giro(s) for s in sessoes])
    X, Y = np.vstack(X), np.vstack(Y)
    fig, axs = plt.subplots(1, 3, figsize=(9, 3), sharey=True)
    for j, (ax, nome) in enumerate(zip(axs, "xyz")):
        mov = np.abs(X[:, j]) > 2
        ax.plot(X[mov, j][::7], Y[mov, j][::7], ".", ms=1.5, color="C0", alpha=0.4, rasterized=True)
        lim = np.array([-150, 150.0])
        ax.plot(lim, M_g[j, j] * lim + b_g[j], "k", lw=0.8)
        ax.set_title(f"eixo {nome}: declive {M_g[j, j]:.3f}, desvio {b_g[j]:+.2f} °/s", fontsize=9)
        ax.set_xlabel("ω do robô [°/s]"), ax.grid(alpha=0.3)
    axs[0].set_ylabel("ω medido [°/s]")
    fig.tight_layout()
    fig.savefig(out, dpi=200)
    print(f"Figura: {out}")


if __name__ == "__main__":
    main()
