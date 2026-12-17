# Lab 3 — ponto de situação (12/12) e o que falta

Visão de conjunto: tudo o que está feito, porquê, e o que falta, tarefa a
tarefa. O plano original está em `PLANO.md`; aqui só o estado.
Entrega: **18 dez 2026, 23:59**.

Legenda: ✅ feito · 🟡 em parte · ❌ por fazer

## Resumo

| Tarefa | Dados | Código | Resultados | Relatório |
|---|---|---|---|---|
| 1 Modelos | — | — | — | ✅ |
| 2 Calibração | ✅ robô e mão | ✅ | ✅ três métodos | ✅ |
| 3 Inclinómetro | ✅ robô e mão | ✅ | ✅ | ✅ |
| 4 Giroscópio | ✅ robô e mão | ✅ | ✅ | ✅ |
| 5 Fusão (CI) | ✅ robô | ✅ `t5_fusao.py` | ✅ (recalculados a 11/12) | ✅ (falta a revisão do Henrique) |
| 6 Gestos | ✅ robô e mão | ✅ `t6_gestos.py` | ✅ (recalculados a 11/12) | ✅ |
| Vídeos | 🟡 robô sim, mão não | — | — | ❌ ligações |

O relatório compila sem erros, com **13 páginas** e todas as tarefas escritas.
**Falta para entregar:** vídeos publicados e ligações, contribuição dos
membros, declaração de uso de IA, revisão da Tarefa 5 e a pasta de entrega
(lista completa em "O que falta", no fim).

## O que mudou a 11/12: a base do robô está inclinada

O erro de 0,9° que sobrava na verificação da calibração (e no ensaio D da
Tarefa 5) vinha da referência e não do sensor: o robô dá a orientação em
relação à sua base, e a base não está na horizontal.

- `src/t2_robo.py` ajusta agora a inclinação da base (dois ângulos)
  juntamente com a calibração do acelerómetro: **(−0,15; −1,24)°**, cerca de
  1,2°. O resíduo do ajuste desce de 9,6 para 2,9 mg.
- Calibrando na sessão 2 e verificando na sessão 1 sai o mesmo: (−0,06;
  −1,14)°, desvio (−21,1; 1,1; 4,8) mg, erro 0,21°.
- `src/robo/verdade.py` lê a inclinação de `calibracao_robo.json`
  (`notas.inclinacao_base_graus`) e aplica-a à referência de **todas** as
  tarefas.
- Consequências: a verificação passa de 0,8° para **0,2°**; o melhor peso
  fixo da fusão passa de 1,6·10⁻⁴ para **6,3·10⁻⁴**; a conclusão "o peso
  dinâmico ganha 10–30 %" era um efeito deste erro e **foi retirada**.

Explicação completa em `CONCEITOS.md` (secção da calibração).

## Material e preparação ✅

- **Sketch próprio** (`src/arduino/imu_bruto/`): lê o chip diretamente, em
  bruto, ±4 g e ±500 °/s, 200 Hz, 500000 baud.
  *Porquê:* a biblioteca da cadeira arredonda o giroscópio a 1 °/s (mais do
  que o desvio a medir) e lê mal a temperatura abaixo de 25 °C.
  Verificado a 20/11: 200 Hz, 0 falhas.
- **Gravador** (`src/gravar.py`), **simulador** (`src/simular.py`) e análise
  validada contra a verdade do simulador antes de haver dados reais.
- **Suporte da IMU** (`modelos/suporte_imu/`, peça "1"): substitui um dedo da
  pinça; Uno nas torres de espaçadores, placa Grove apertada por 3 M3.
  Impresso a 16/11, montado e usado a 20/11.
  *Porquê:* o robô dá a referência (orientação e posição) a cada 10 ms.
- **Ensaios do robô** (`src/robo/`): planeados e verificados no MuJoCo com o
  suporte montado; `sessao.py` corre-os por ordem, todos a partir da pose
  casa, com as mudanças de modo do controlador (que dão um solavanco) fora da
  gravação.
- **Sincronização IMU–robô** (`src/robo/verdade.py`): −5 a −10 ms em todos os
  ensaios de 20/11.

## Dados gravados no robô (20/11)

| Ensaio | Gravações | Para quê |
|---|---|---|
| 0 (teste rápido, mesa) | 1 | taxa, ligação, ruído na mesa |
| poses | 2 | calibração, orientação da montagem e inclinação da base; calibrar numa, verificar na outra |
| rotacoes | 1 | escala do giroscópio |
| inclinacoes (D) | 2 | Tarefas 3, 4 e 5 |
| abanar (D2) | 2 | inclinómetro com aceleração; Tarefa 5 |
| vaivem (D3) | 2 | critério do peso dinâmico |
| acenar | 2 | gesto da Tarefa 6 com referência |
| deriva (G) | 3 a meia velocidade + 1 normal | posição |
| motores_ligados (robô parado) | 1 | vibração dos servos |
| mesa_robo (com e sem DC/DC) | 2 | a mesa do robô não vibra |

As gravações da 1.ª volta (antes das 11:36) têm o solavanco dentro dos troços
parados; a análise corta-o. Configuração do robô em
`data/robot_info_2026-11-20.txt`.

## Dados gravados à mão (02/12)

Mesmo kit de 20/11 (o mesmo sensor: a calibração do robô vale para estes
dados). Gravados com `src/sessao_mao.py`, verificados com
`src/verificar_mao.py`; lista de comandos em `LISTA_ENSAIOS_MAO.md`.

| Ensaio | Ficheiro | Notas |
|---|---|---|
| A parado, a frio | `143924` (20 min) | temperatura 24,1 → 26,1 °C. Toques na mesa nos primeiros 6,4 min: para Allan usar **385–1058 s** |
| A parado, quente | 10 min | temperatura quase constante; não serve para a temperatura |
| B seis posições | `131058` (principal), `131357` (reserva) | com o sensor para baixo a caixa balouça ~0,5 °/s |
| B2 orientações arbitrárias | `132016` | 18 posições |
| D inclinações | `150147` | as duas séries ficaram no mesmo eixo do sensor |
| D2 abanar | `150528` | o kit mexeu nos primeiros 9,7 s: só serve para o acelerómetro |
| E movimento livre | `150639` | 116 s parado no fim |
| F1 acenar | `151026` | uma gravação |
| F2 soco | `151258` | uma gravação |
| C | — | não gravado: o robô deu a escala do giroscópio |

Gravações fora de tempo em `data/descartados/`.

## Tarefa 1 — Modelos ✅

`secoes/t1.tex`. Modelos com matriz 3×3 completa (escala, eixos não
perpendiculares e rotação da montagem) e desvio.

## Tarefa 2 — Calibração ✅

```
t2_robo.py                         # calibração com o robô -> resultados/real/calibracao_robo.json
t2_calibracao.py --mao --seis B_131058 --acaso B2_132016 --parado A_143924 --allan 385 1058 --saida resultados/mao
```

| | Seis posições (B) | Orientações arbitrárias (B2) | Robô (20/11) |
|---|---|---|---|
| Desvio acc [mg] | −12,8 / 5,9 / 10,2 | −19,2 / 1,9 / 8,6 | −20,9 / 0,3 / 4,8 |
| Escala acc | 0,993 / 0,995 / 0,993 | 1,001 / 1,001 / 0,995 | 1,005 / 0,999 / 0,992 |

| Giroscópio | x | y | z |
|---|---|---|---|
| Desvio, repouso 02/12 [°/s] | −0,19 | −0,59 | −0,32 |
| Desvio, robô 20/11 [°/s] | −0,31 | −0,62 | −0,31 |
| Escala, robô | 0,996 | 0,994 | 0,991 |

- Os três métodos concordam a menos de 8 mg e 1,2 %.
- Verificação noutra sessão (`120614_poses`): ângulo à gravidade 4,6° → 0,2°
  (1,3° se a base fosse tomada como horizontal); giroscópio 1,5 → 0,23 °/s.
- Rotação da placa no suporte: 4,27° (acelerómetro) e 4,32° (giroscópio),
  quase só em torno de z.
- Ruído (ensaio A, patamar do espetro, `t2_espetro.py`): 0,0041–0,0049
  °/s/√Hz e 0,12 mg/√Hz; instabilidade do desvio 0,001–0,002 °/s.
- Temperatura: +0,004 / −0,020 / +0,010 °/s/°C, com só 2 °C de variação.
- **Risca a 9,5 Hz** no ensaio A, quase só no giroscópio x (0,09 °/s RMS):
  cresce com os toques na mesa e decai; não existe nos outros registos em
  repouso. É uma ressonância do apoio; os dados não dizem se é da mesa ou do
  kit.
- Vibração dos servos: no braço parado o ruído é 4 a 20 vezes o da mesa.

## Tarefas 3 e 4 — Inclinómetro e giroscópio ✅

Erro de inclinação contra o robô (sessão 2), RMS / máx [°]:

| | D | D2 | D3 | acenar |
|---|---|---|---|---|
| Acelerómetro | 1,36 / 11,9 | 3,07 / 16,6 | 3,52 / 20,8 | 2,56 / 14,5 |
| Giroscópio | 1,55 / 2,8 | 0,84 / 1,5 | 0,66 / 1,2 | 0,67 / 1,6 |

- Giroscópio sem calibrar: 60° de erro no fim do D (110 s).
- À mão: no D, acelerómetro e giroscópio concordam a menos de 1° até 60°; no
  E, depois de 20 s de movimento, diferem 1,7° (rolamento) e 1,8° (arfagem).

## Tarefa 5 — Fusão ✅

`src/t5_fusao.py` — CI na vertical (sem singularidade a 90°), previsão pelo
giroscópio, medida a/|a|; peso fixo varrido e peso dinâmico (P_a aumenta com
||a|−1|, |ω| ou a inovação). Pesos escolhidos na sessão 1 e avaliados na
sessão 2.

Erro de inclinação na sessão 2, RMS / máx [°]:

| Método | D | D2 | D3 | acenar |
|---|---|---|---|---|
| CI, w = 6,3·10⁻⁴ (o melhor na sessão 1) | 0,25 / 0,55 | 0,12 / 0,33 | 0,13 / 0,33 | 0,26 / 0,84 |
| CI, w = 2,5·10⁻³ | 0,20 / 0,54 | 0,23 / 0,59 | 0,32 / 1,04 | 0,21 / 0,53 |
| CI dinâmico, ‖a‖ | 0,21 / 0,49 | 0,17 / 0,44 | 0,17 / 0,52 | 0,27 / 0,85 |
| CI dinâmico, ‖ω‖ | 0,21 / 0,51 | 0,15 / 0,39 | 0,18 / 0,46 | 0,21 / 0,65 |
| CI dinâmico, inovação | 0,22 / 0,51 | 0,13 / 0,34 | 0,15 / 0,37 | 0,30 / 1,00 |

- A fusão erra 2,6 a 7 vezes menos que o giroscópio e 5 a 27 vezes menos que
  o acelerómetro.
- w = 6,3·10⁻⁴ equivale a uma constante de tempo de 8 s (2,5·10⁻³: 2 s).
- O melhor peso depende do movimento (4·10⁻⁴ a 2,5·10⁻³).
- **O peso dinâmico não dá um ganho consistente** sobre o peso fixo.
- Figuras: `resultados/t5/fusao_w.png` e `fusao_tempo.png`.

## Tarefa 6 — Gestos ✅

`src/t6_gestos.py` — orientação pela CI (w fixo 6,3·10⁻⁴; dinâmico com
w₀ = 10⁻³ e limiar 0,01 g), a_mundo = R·a − g, dupla integração e correção
entre repousos (detetados só pela IMU).

Robô, erro de posição [cm], na ponta do gesto / no fim:

| Variante | deriva normal | deriva meia vel. | acenar |
|---|---|---|---|
| sem calibrar, sem correção | 130 / 24 100 | 404 / 90 700 | 801 / 12 250 |
| calibrado, sem correção | 8,9 / 644 | 32 / 3 184 | 41 / 812 |
| **calibrado, com correção entre repousos** | **3,2** / 24 | 8,1 / 4,8 | 20 / 35 |

- Sem calibrar, o erro segue ½·b·t² com b = 21 mg. Calibrado, fica abaixo da
  previsão feita com o erro RMS de inclinação (equivale a um erro constante
  de 0,13°): a posição é limitada pela inclinação, não pelo desvio.
- A posição só se mantém com repousos frequentes; num gesto contínuo
  (acenar) perde-se.
- Mão: o soco dá 24 cm para 30 cm reais (−19 %) e volta a 11 cm da partida;
  sem correção, 1,5 m. No acenar a posição acaba a 1 m: só a orientação é
  utilizável.
- Figuras: `resultados/t6/deriva.png` e `gestos.png`.

## Relatório 🟡

`report/ROB_LAB3_Report/`, 13 páginas, compila com `latexmk` sem erros. As
figuras estão em `Photos/` (cópias de `resultados/`). Por preencher:

- `secoes/comentario.tex`: **Contribuição dos membros** e **Declaração de
  uso de IA** (dois `\todo`).
- `secoes/videos.tex`: ligações (um `\todo`).
- `secoes/extra.tex` não entra (está comentado em `main.tex`).

## Pasta de entrega 🟡

`python preparar_entrega.py` (a partir de `Lab3/`) monta `entrega/` e cria
`gr37_lab3.zip` (25 MB, fora do git): relatório, código, dados, resultados,
modelo do suporte e a cinemática do Lab 2. O `entrega/README.md` é mantido à
mão. Testado a 12/12: extraído para uma pasta isolada, todos os comandos do
README correm e dão os números do relatório. **Voltar a correr o script
depois de fechar o relatório** (avisa enquanto houver `\todo`).

## Vídeos 🟡

- ✅ 21 vídeos de 20/11 em `video/media/ensaios_2026-11-20/` (fora do git,
  1,8 GB), cada um com o nome do ficheiro de dados do seu ensaio;
  `correspondencia.csv` diz de que `IMG_xxxx` veio cada um. O
  `112128_deriva` foi filmado só em parte (32 de 56 s).
- ❌ **Não há vídeos dos ensaios à mão de 02/12** (confirmado a 14/12). O
  enunciado pede vídeos na Tarefa 2: os do robô cobrem a calibração (poses e
  rotações), mas os gestos manuais da Tarefa 6 ficam sem vídeo. Não
  vai ser possível repeti-los a filmar (decidido a 16/12); o relatório
  di-lo na montagem e no comentário.
- ❌ Publicar e pôr as ligações em `secoes/videos.tex`.

## Perguntas ao professor (em aberto)

- O filtro de Kalman é pedido ou é extra?
- Na Tarefa 6, espera a posição nos dois gestos ou só a orientação?

## O que falta, por ordem

1. **Henrique:** `git pull` e rever a Tarefa 5 (tabela nova e conclusão
   sobre o peso dinâmico invertida).
2. **Grupo:** contribuição dos membros e declaração de uso de IA.
3. **Grupo:** publicar os vídeos e pôr as ligações.
4. Fazer as perguntas ao professor; se o Kalman for pedido, comparar com a CI.
5. Com o relatório fechado: `python preparar_entrega.py`, acrescentar a
   ligação dos vídeos ao `entrega/README.md` e submeter o `gr37_lab3.zip`.

Opcional, se houver tempo: 1 min em repouso noutra superfície, para saber de
onde vem a risca a 9,5 Hz.
