"""Sessão guiada dos ensaios à mão, com os mesmos ângulos e tempos dos ensaios do robô.

Uso, a partir de Lab3/:

    .venv/bin/python src/sessao_mao.py --porta COM4               # todos, pela ordem
    .venv/bin/python src/sessao_mao.py B B2 D --porta COM4        # só alguns
    .venv/bin/python src/sessao_mao.py --seco                     # ensaiar o guião sem Arduino (rápido)

Para cada ensaio: diz o que filmar e espera pelo Enter; grava; mostra no ecrã o
passo atual e quanto falta, com um bip a cada mudança (e metrónomo no acenar);
no fim corre o verificar_mao e pergunta se é para repetir.

Ao lado de cada ficheiro de dados fica <ficheiro>_passos.json com a hora do
computador (a mesma da coluna t_host) do início de cada passo: assim a análise
sabe que ângulo era cada paragem, como os ensaios do robô sabem pelas juntas.

Correspondência com os ensaios do robô de 20/11 (src/robo/ensaios.py):
    B   seis posições       <-> poses (faces)
    B2  ao acaso            <-> poses (12 ao acaso)
    C   rotações            <-> rotacoes        (opcional: o robô já deu a escala)
    D   inclinações         <-> inclinacoes     0..90° em passos de 15°, 5 s parado
    D2  abanar              <-> abanar          arfagem 30° e 60°, abanões ~2 Hz durante 10 s
    E   mexer e parar       <-> (só à mão)      deriva do giroscópio ao voltar à marca
    F1  acenar              <-> acenar          ±30° a 0,5 Hz, 5 ciclos
    F2  soco                <-> deriva (soco)   300 mm em 2 s ao longo da régua e voltar
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from verificar_mao import verificar  # noqa: E402

# ----------------------------------------------------------------- guiões
# passo = (texto, duração s[, metrónomo s]) ; os 5 s parados no início e no fim
# são os que a análise usa para encontrar o ensaio e o desvio do giroscópio.
P = lambda t, d, m=None: (t, d, m)  # noqa: E731


def _inclinar(eixo):
    passos = []
    for a in range(15, 91, 15):
        passos += [P(f"{eixo}: inclinar para {a}°  (dizer «{a}» em voz alta)", 3), P(f"{eixo} {a}° — PARADO", 5)]
    passos += [P(f"{eixo}: voltar a 0°", 4), P(f"{eixo} 0° — PARADO", 5)]
    return passos


def _rotacoes(eixo):
    out = []
    for ang in ("+90°", "-90°", "+360°", "-360°"):
        out += [P(f"rodar {ang} em torno de {eixo} (caixa encostada à régua)", 5 if "90" in ang else 8),
                P(f"{eixo} {ang} feito — PARADO", 5)]
    return out


GUIOES = {
    "B": dict(nome="B_seis_posicoes", reps=1, robo="poses (faces)",
              prep="Kit preso à caixa com fita, bem firme. Caixa pousada normal, sensor para cima.",
              passos=[P("PARADO, sensor para cima", 5)]
              + sum(([P(f"virar: {f}", 5), P(f"{f} — PARADO", 20)] for f in
                     ("sensor para BAIXO (caixa ao contrário)", "de lado: face da FRENTE para baixo",
                      "de lado: face de TRÁS para baixo", "de lado: lado ESQUERDO para baixo",
                      "de lado: lado DIREITO para baixo", "normal, sensor para CIMA")), [])),
    "B2": dict(nome="B2_acaso", reps=1, robo="poses (12 ao acaso)",
               prep="Kit preso à caixa. Vais pousar/segurar a caixa em 18 orientações diferentes, "
                    "o mais variadas possível (inclinada, de lado, de pernas para o ar...). Apoiar na mesa ajuda a ficar parado.",
               passos=[P("PARADO", 5)]
               + sum(([P(f"posição {k}/18: mudar para uma orientação NOVA", 4), P(f"posição {k}/18 — PARADO", 10)]
                      for k in range(1, 19)), [])),
    "C": dict(nome="C_rotacao", reps=1, robo="rotacoes (opcional)",
              prep="Caixa encostada à régua na mesa. Rodar sempre em torno do mesmo eixo; parar entre rotações.",
              passos=[P("PARADO", 5)] + _rotacoes("o eixo VERTICAL (rodar na mesa)")
              + [P("deitar a caixa de lado para o 2.º eixo", 6), P("PARADO", 5)] + _rotacoes("o 2.º eixo")
              + [P("deitar a caixa noutro lado para o 3.º eixo", 6), P("PARADO", 5)] + _rotacoes("o 3.º eixo")),
    "D": dict(nome="D_inclinacoes", reps=3, robo="inclinacoes (0..90°, 15°, 5 s)",
              prep="Kit preso à caixa; transferidor ou inclinómetro do telemóvel. Começar de nível na mesa.",
              passos=[P("PARADO de nível (0°)", 5)] + _inclinar("ROLAMENTO (inclinar para o lado)")
              + _inclinar("ARFAGEM (inclinar para a frente)")),
    "D2": dict(nome="D2_abanar", reps=1, robo="abanar (30° e 60°, abanões 2 Hz)",
               prep="Como o D: arfagem a 30° e 60°, e em cada uma abanões de lado (~2 por segundo, ~1 cm).",
               passos=[P("PARADO de nível", 5),
                       P("ARFAGEM: inclinar para 30°", 3), P("30° — PARADO", 3),
                       P("30° — ABANAR de lado (~2 por segundo)", 10, 0.5), P("30° — PARADO", 3),
                       P("ARFAGEM: inclinar para 60°", 3), P("60° — PARADO", 3),
                       P("60° — ABANAR de lado (~2 por segundo)", 10, 0.5), P("60° — PARADO", 3),
                       P("voltar a 0°", 4), P("PARADO de nível", 5)]),
    "E": dict(nome="E_mexer_parar", reps=3, robo="(só à mão)",
              prep="Caixa encostada à MARCA de fita na mesa.",
              passos=[P("PARADO na marca", 5), P("MEXER à vontade (rodar, inclinar, levantar)", 20),
                      P("POUSAR exatamente na marca", 5), P("PARADO na marca — não tocar", 120)]),
    "F1": dict(nome="F1_acenar", reps=5, robo="acenar (±30° a 0,5 Hz, 5 ciclos)",
               prep="Kit preso à costas da mão com fita, cotovelo apoiado na mesa, antebraço na vertical.",
               passos=[P("PARADO", 4), P("ACENAR: um lado a cada bip (±30°)", 10, 1.0), P("PARADO", 4)]),
    "F2": dict(nome="F2_soco", reps=5, robo="deriva (soco 300 mm em 2 s)",
               prep="Kit preso à mão; régua na mesa; mão encostada ao início da régua.",
               passos=[P("PARADO no início da régua", 4), P("AVANÇAR 30 cm ao longo da régua (devagar)", 2),
                       P("PARADO na ponta", 1), P("VOLTAR ao início", 2), P("PARADO no início", 4)]),
}
ORDEM = ["B", "B2", "C", "D", "D2", "E", "F1", "F2"]


def bip(n=1):
    sys.stdout.write("\a" * n)
    sys.stdout.flush()


def correr_passos(passos, escala=1.0):
    """Mostra cada passo com contagem decrescente; devolve [(t_inicio, texto, dur)]."""
    marcas = []
    for k, (texto, dur, metro) in enumerate(passos):
        marcas.append({"t": time.time(), "passo": texto, "dur": dur})
        bip(2 if "PARADO" not in texto else 1)
        print(f"\n>>> {texto}")
        fim = time.time() + dur * escala
        prox_metro = time.time() + (metro or 0) * escala
        while (falta := fim - time.time()) > 0:
            if metro and time.time() >= prox_metro:
                bip()
                prox_metro += metro * escala
            seguinte = passos[k + 1][0] if k + 1 < len(passos) else "fim"
            sys.stdout.write(f"\r    faltam {falta / max(escala, 1e-9):4.0f} s   (a seguir: {seguinte})      ")
            sys.stdout.flush()
            time.sleep(min(0.1, falta))
    print()
    return marcas


def um_ensaio(chave, rep, porta, seco):
    g = GUIOES[chave]
    nome = g["nome"] + (f"_{rep}" if g["reps"] > 1 else "")
    dur = sum(p[1] for p in g["passos"])
    print("\n" + "=" * 70)
    if seco:
        print("!!! MODO --seco: NÃO GRAVA NADA (só mostra o guião, 50x mais depressa) !!!")
    print(f"ENSAIO {nome}   (~{dur / 60:.1f} min; no robô: {g['robo']})")
    print(f"Preparar: {g['prep']}")
    print(f"Filmar com o nome: {nome}")
    if input("Enter para começar (s = saltar este) ").strip().lower() == "s":
        return None
    if seco:
        correr_passos(g["passos"], escala=0.02)
        print(f"[seco] guião de {nome} percorrido, nada gravado")
        return "SECO"
    from gravar import Gravador
    grav = Gravador(nome, porta, notas=f"sessao_mao {chave}: {g['robo']}", mostrar=False).iniciar()
    who = int(grav.meta.get("whoami", 0))
    if who != 0x11:
        caminho = grav.parar()
        desc = Path(caminho).parent / "descartados"
        desc.mkdir(exist_ok=True)
        Path(caminho).replace(desc / Path(caminho).name)
        print(f"\n!!! A IMU NÃO RESPONDE (whoami=0x{who:X}, devia ser 0x11). Nada gravado.\n"
              "    Ver o cabo Grove (bem encaixado nas duas pontas, na porta I2C do shield),\n"
              "    depois desligar e voltar a ligar o USB do Arduino, e responder 's' para repetir.")
        return "SEM IMU"
    print(f"A gravar {grav.caminho.name}  (IMU ok, whoami=0x11)")
    try:
        marcas = correr_passos(g["passos"])
    finally:
        caminho = grav.parar()
    Path(str(caminho)[:-4] + "_passos.json").write_text(json.dumps(
        {"ensaio": chave, "nome": nome, "robo": g["robo"], "passos": marcas}, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"{grav.n} amostras, falhas {grav.falhas}, linhas partidas {grav.partidas}")
    estado, d, fs, falhas, extra, msgs = verificar(Path(caminho), chave)
    print(f"[{estado}] {Path(caminho).name}  {d:.0f} s, {fs:.0f} Hz")
    if extra:
        print(f"    {extra}")
    for m in msgs:
        print(f"    -> {m}")
    return estado


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("ensaios", nargs="*", help=f"quais (por omissão: {' '.join(ORDEM)})")
    ap.add_argument("--porta", default=None)
    ap.add_argument("--seco", action="store_true", help="percorre o guião depressa, sem Arduino nem gravação")
    a = ap.parse_args()
    if a.seco:
        print("=" * 70 + "\n MODO --seco: ensaio do guião SEM Arduino e SEM gravar.\n"
              " Para gravar a sério:  .venv\\Scripts\\python src\\sessao_mao.py B --porta COM4\n" + "=" * 70)
    elif not a.porta:
        print("Aviso: sem --porta; vou procurar o Arduino sozinho (neste PC é a COM4).")
    lista = [e.upper() for e in a.ensaios] or ORDEM
    for e in lista:
        if e not in GUIOES:
            ap.error(f"ensaio desconhecido: {e} (há {' '.join(ORDEM)})")
    resumo = []
    for chave in lista:
        for rep in range(1, GUIOES[chave]["reps"] + 1):
            while True:
                est = um_ensaio(chave, rep, a.porta, a.seco)
                if est is None or est == "SECO":
                    break
                if input("Repetir este? (s/N) ").strip().lower() != "s":
                    break
            resumo.append((chave, rep, est))
    print("\nResumo da sessão:")
    for chave, rep, est in resumo:
        print(f"  {GUIOES[chave]['nome']}{'_' + str(rep) if GUIOES[chave]['reps'] > 1 else '':<4} {est or 'saltado'}")


if __name__ == "__main__":
    main()
