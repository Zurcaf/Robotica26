"""Verifica os ensaios à mão logo depois de gravar (ROTEIRO_ROBO.md, parte 2).

Uso, a partir de Lab3/:

    .venv/bin/python src/verificar_mao.py                 # todos os ensaios à mão em data/
    .venv/bin/python src/verificar_mao.py data/<f>.csv    # só um ficheiro
    .venv/bin/python src/verificar_mao.py --sim           # teste com os dados do simulador

O tipo de ensaio sai do nome do ficheiro (A_, T_, B_, B2_, C_, D_, D2_, E_,
F1_, F2_). Para cada ficheiro diz OK, AVISO ou FALHA, com a razão; no fim, que
ensaios faltam e quantas repetições há de cada. Serve para repetir na hora o
que correu mal, antes de desmontar.
"""
from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from calibracao import troços_parados, rotacoes_conhecidas  # noqa: E402
from imu_io import DADOS, ler  # noqa: E402

# quantas repetições pede o roteiro, e a ordem em que se fazem
PEDIDO = {"A": 1, "B": 1, "B2": 1, "C": 3, "D": 3, "D2": 1, "E": 3, "F1": 5, "F2": 5}
NOMES = {"A": "parado longo (+T)", "B": "seis posições", "B2": "posições ao acaso",
         "C": "rotações conhecidas", "D": "inclinações", "D2": "inclinar a abanar",
         "E": "mexer e parar", "F1": "acenar", "F2": "soco"}
# ficheiros do simulador -> tipo (só para --sim)
SIM = {"parado": "A", "seis_posicoes": "B", "posicoes_acaso": "B2", "rotacao_conhecida": "C",
       "inclinacoes": "D", "inclinar_abanar": "D2", "acenar": "F1", "soco": "F2"}


def tipo_de(caminho: Path, sim=False) -> str | None:
    nome = caminho.stem
    if sim:
        return SIM.get(nome)
    m = re.search(r"_(A|T|B2|B|C|D2|D|E|F1|F2)_", "_" + nome.split("_", 2)[-1] + "_")
    if not m:
        return None
    return "A" if m.group(1) == "T" else m.group(1)


def faces(acc_med):
    """Face para baixo de cada posição parada: eixo dominante e sinal, ex. '+z'."""
    k = np.abs(acc_med).argmax(1)
    return [("+" if acc_med[i, k[i]] > 0 else "-") + "xyz"[k[i]] for i in range(len(k))]


def verificar(caminho: Path, tipo: str):
    reg = ler(caminho)
    dur, fs = reg.t[-1], reg.fs
    dt = np.diff(reg.t)
    falhas = int(np.sum(np.round(dt * fs) - 1).clip(0)) if len(dt) else 0
    # B/B2 pousados à mão balouçam um pouco (sobretudo com o sensor para baixo):
    # para calibrar o acelerómetro basta |std| < 1 dps / 0.01 g (como t2_calibracao --mao)
    # à mão nunca fica tão quieto como no robô/na mesa: B/B2/D/D2/E pousados ou seguros
    # balouçam até ~1 dps; no F o kit está na mão (tremor ~2 dps). A deteção do
    # troço parado para calibrar/corrigir a deriva continua válida com estes limites.
    lim = {"B": (1.0, 0.01), "B2": (1.0, 0.01), "D": (1.5, 0.015), "D2": (1.5, 0.015),
           "E": (1.0, 0.01), "F1": (8.0, 0.06), "F2": (8.0, 0.06)}.get(tipo)
    # no F a mão segura o kit: "parado" = mão quieta o possível (tremor até ~8 dps), 1 s chega
    dmin = 1.0 if tipo in ("F1", "F2") else 1.5
    tr = troços_parados(reg, lim_w=lim[0], lim_a=lim[1], dur_min=dmin) if lim else troços_parados(reg)
    parado_s = sum(b - a for a, b in tr) / fs
    acc_p = np.array([reg.acc[a:b].mean(0) for a, b in tr]) if tr else np.zeros((0, 3))
    na = np.linalg.norm(acc_p, axis=1)

    msgs, estado = [], "OK"

    def mau(txt, grave=True):
        nonlocal estado
        msgs.append(txt)
        estado = "FALHA" if grave else ("AVISO" if estado == "OK" else estado)

    # --- gerais
    if abs(fs - 200) > 10:
        mau(f"taxa {fs:.0f} Hz (esperado 200): o sketch imu_bruto está carregado?")
    if falhas > max(5, 0.001 * len(reg)):
        mau(f"{falhas} amostras perdidas", grave=falhas > 0.01 * len(reg))
    if not (5 < np.nanmedian(reg.temp) < 60):
        mau(f"temperatura {np.nanmedian(reg.temp):.1f} °C sem sentido")
    if tr and (np.abs(na - 1).max() > 0.08):
        mau(f"|a| parado entre {na.min():.3f} e {na.max():.3f} g (esperado ~1 g, sem calibrar ±5%)", grave=False)
    if not tr:
        mau("nenhum troço parado encontrado")
    else:
        if tr[0][0] / fs > 3:
            mau(f"não começa parado (1.º troço parado aos {tr[0][0] / fs:.1f} s)", grave=False)
        if (len(reg) - tr[-1][1]) / fs > 3:
            mau(f"não acaba parado (último troço acaba {(len(reg) - tr[-1][1]) / fs:.1f} s antes do fim)", grave=False)

    extra = ""
    # --- por tipo
    if tipo == "A":
        dT = np.nanmax(reg.temp) - np.nanmin(reg.temp)
        extra = f"parado {parado_s / dur:.0%}, temperatura {np.nanmin(reg.temp):.1f}→{np.nanmax(reg.temp):.1f} °C"
        if dur < 20 * 60:
            mau(f"só {dur / 60:.1f} min (pedido 20 a 30 min)", grave=dur < 10 * 60)
        if parado_s < 0.95 * dur:
            mau(f"só {parado_s / dur:.0%} do tempo parado: tocaram-lhe ou a mesa vibra")
        if dT < 3:
            mau(f"a temperatura só variou {dT:.1f} °C: começou com o kit já quente?", grave=False)
    elif tipo == "B":
        fc = sorted(set(faces(acc_p))) if len(acc_p) else []
        extra = f"{len(tr)} posições paradas, faces {' '.join(fc)}"
        falta = sorted({"+x", "-x", "+y", "-y", "+z", "-z"} - set(fc))
        if falta:
            mau(f"faltam as faces {' '.join(falta)}")
        if len(tr) < 6:
            mau(f"só {len(tr)} posições paradas (pedido 6, 20 s cada)")
    elif tipo == "B2":
        u = acc_p / np.maximum(na[:, None], 1e-9) if len(acc_p) else np.zeros((0, 3))
        espalhado = np.linalg.eigvalsh(u.T @ u / max(len(u), 1)).min() if len(u) >= 3 else 0.0
        extra = f"{len(tr)} posições paradas, espalhamento {espalhado:.2f} (máx 0.33)"
        if len(tr) < 12:
            mau(f"só {len(tr)} posições paradas (pedido ~18; o elipsoide precisa de >= 9)", grave=len(tr) < 9)
        if espalhado < 0.12:
            mau("posições pouco espalhadas: falta virar o kit para outras faces", grave=False)
    elif tipo == "C":
        if len(tr) >= 2:
            bias = np.concatenate([reg.gyro[a:b] for a, b in tr]).mean(0)
            r = rotacoes_conhecidas(reg, tr, bias)
            rot = r["rotacoes"]
            erros = [abs(np.abs(l["medido"]).max() - abs(l["nominal"])) for l in rot]
            por_eixo = {e: sum(1 for l in rot if l["eixo"] == i) for i, e in enumerate("xyz")}
            extra = (f"{len(rot)} rotações (x {por_eixo['x']}, y {por_eixo['y']}, z {por_eixo['z']}), "
                     f"erro ao múltiplo de 90° máx {max(erros):.1f}°")
            if min(por_eixo.values()) == 0:
                mau(f"faltam rotações em torno de {' '.join(e for e, n in por_eixo.items() if n == 0)}")
            if max(erros) > 15:
                mau("alguma rotação longe de 90°/180°/360°: parar 5 s entre rotações e rodar ângulos certos",
                    grave=False)
        else:
            mau("precisa de troços parados entre as rotações")
    elif tipo in ("D", "D2"):
        if len(acc_p):
            g0 = acc_p[0] / na[0]
            ang = np.degrees(np.arccos(np.clip(acc_p @ g0 / na, -1, 1)))
            extra = f"{len(tr)} paragens, inclinações (acelerómetro) " + " ".join(f"{a:.0f}" for a in ang)
            alvo = 50 if tipo == "D2" else 75          # o D2 só vai a 60°
            if ang.max() < alvo:
                mau(f"inclinação máxima {ang.max():.0f}° (pedido até {60 if tipo == 'D2' else 90}°)", grave=False)
        if tipo == "D" and len(tr) < 10:
            mau(f"só {len(tr)} paragens (0, 15, …, 90° em rolamento e arfagem, 5 s cada)")
        if tipo == "D2":
            dev = np.abs(np.linalg.norm(reg.acc, axis=1) - 1)
            if np.percentile(dev, 99) < 0.08:
                mau("quase não há abanões (|a| sempre perto de 1 g)", grave=False)
    elif tipo == "E":
        if tr:
            fim_parado = (tr[-1][1] - tr[-1][0]) / fs
            mov = (tr[-1][0] - tr[0][1]) / fs if len(tr) > 1 else 0
            extra = f"parado no fim {fim_parado:.0f} s, movimento {mov:.0f} s"
            if fim_parado < 90:
                mau(f"parado no fim só {fim_parado:.0f} s (pedido 2 min)", grave=fim_parado < 30)
            if len(tr) < 2:
                mau("não se vê o movimento entre o início e o fim parados")
    elif tipo in ("F1", "F2"):
        if len(tr) >= 2:
            ini, fim = (tr[0][1] - tr[0][0]) / fs, (tr[-1][1] - tr[-1][0]) / fs
            mov = (tr[-1][0] - tr[0][1]) / fs
            pico = np.abs(reg.gyro).max() if tipo == "F1" else np.abs(np.linalg.norm(reg.acc, axis=1) - 1).max()
            extra = (f"parado {ini:.1f} s no início e {fim:.1f} s no fim, gesto {mov:.1f} s, "
                     + (f"rotação máx {pico:.0f} °/s" if tipo == "F1" else f"aceleração máx {pico:.2f} g"))
            if min(ini, fim) < 1:
                mau("mão quieta menos de 1 s no início ou no fim: a correção da deriva precisa", grave=False)
            if not 3 < mov < 40:
                mau(f"gesto com {mov:.0f} s (pedido ~20 s, devagar)", grave=False)
        else:
            mau("precisa de começar E acabar parado (3 s) para corrigir a deriva")
    return estado, dur, fs, falhas, extra, msgs


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("ficheiros", nargs="*")
    ap.add_argument("--sim", action="store_true", help="verifica os dados do simulador (data/sim)")
    ap.add_argument("--tipo", choices=list(PEDIDO), help="forçar o tipo (nome fora do padrão)")
    a = ap.parse_args()

    if a.sim:
        lista = sorted((DADOS / "sim").glob("*.csv"))
    elif a.ficheiros:
        lista = [Path(f) for f in a.ficheiros]
    else:
        lista = sorted(DADOS.glob("*.csv"))
    contagem = {k: [] for k in PEDIDO}
    for c in lista:
        tipo = a.tipo or tipo_de(c, a.sim)
        if tipo is None:
            if a.ficheiros:
                print(f"[?    ] {c.name}: não sei que ensaio é pelo nome; use --tipo (A, B, B2, C, D, D2, E, F1, F2)")
            continue
        try:
            estado, dur, fs, falhas, extra, msgs = verificar(c, tipo)
        except Exception as e:  # ficheiro partido ou vazio
            estado, dur, fs, falhas, extra, msgs = "FALHA", 0, 0, 0, "", [f"não se consegue ler: {e}"]
        contagem[tipo].append(estado)
        print(f"[{estado:5}] {c.name}  ({tipo}: {NOMES[tipo]})  {dur:.0f} s, {fs:.0f} Hz, {falhas} falhas")
        if extra:
            print(f"        {extra}")
        for m in msgs:
            print(f"        -> {m}")

    if not a.ficheiros:
        print("\nResumo (ensaios bons / pedidos):")
        for k, n in PEDIDO.items():
            bons = sum(1 for e in contagem[k] if e != "FALHA")
            marca = "OK " if bons >= n else ("-- " if bons == 0 else "..")
            print(f"  {marca} {k:<3} {NOMES[k]:<22} {bons}/{n}" + ("" if bons >= n else "   <- falta gravar"))


if __name__ == "__main__":
    main()
