# Lab 3 — ponto de situação (20/11) e o que falta

Visão de conjunto: tudo o que está feito, porquê, e o que falta, tarefa a
tarefa. O plano original está em `PLANO.md`; aqui só o estado.
Entrega: **18 dez 2026**.

Legenda: ✅ feito · 🟡 em parte · ❌ por fazer

## Resumo

| Tarefa | Dados | Código | Resultados | Relatório |
|---|---|---|---|---|
| 1 Modelos | — | — | — | ✅ escrita |
| 2 Calibração | 🟡 robô sim, mesa não | ✅ | 🟡 só com o robô | ❌ |
| 3 Inclinómetro | 🟡 robô sim, mão não | ✅ | ✅ com o robô | ❌ |
| 4 Giroscópio | 🟡 robô sim, mão não | ✅ | ✅ com o robô | ❌ |
| 5 Fusão (CI) | ✅ robô | ✅ `t5_fusao.py` | ✅ (02/12) | 🟡 métodos escritos, resultados por passar |
| 6 Gestos | ✅ robô e mão | ✅ `t6_gestos.py` | ✅ (02/12) | 🟡 métodos escritos, resultados por passar |
| Vídeos | 🟡 robô sim, mão não | — | — | ❌ |

**O que mais falta:** os ensaios à mão (A a F), o código das Tarefas 5 e 6, e
o relatório. *Atualização 02/12:* o A está feito (10 min); os outros ensaios à
mão gravam-se com `src/sessao_mao.py` (secção "Sessão à mão (02/12)").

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
  *Porquê:* o robô dá a verdade (orientação e posição) a cada 10 ms.
- **Ensaios do robô** (`src/robo/`): planeados e verificados no MuJoCo com o
  suporte montado; `sessao.py` corre-os por ordem, todos a partir da pose
  casa, com as mudanças de modo do controlador (que dão um solavanco) fora da
  gravação.
- **Sincronização IMU–robô** (`src/robo/verdade.py`): −5 a −10 ms em todos os
  ensaios de 20/11.

## Dados gravados (20/11)

| Ensaio | Gravações | Para quê |
|---|---|---|
| 0 (teste rápido, mesa) | 1 | taxa, ligação, ruído na mesa |
| poses (robô) | 2 | calibração e orientação da montagem; calibrar numa, verificar na outra |
| rotacoes (robô) | 1 | escala do giroscópio |
| inclinacoes (robô) | 2 | Tarefas 3 e 4 |
| abanar (robô) | 2 | inclinómetro com aceleração; Tarefa 5 |
| vaivem (robô) | 2 | critério do peso dinâmico (D3) |
| acenar (robô) | 2 | gesto da Tarefa 6 com verdade |
| deriva (robô) | 3 meia velocidade + 1 normal | posição, ensaio G |
| motores_ligados (robô parado) | 1 | vibração dos servos |
| mesa_robo (com e sem DC/DC) | 2 | a mesa do robô não vibra |

As gravações da 1.ª volta (antes das 11:36) têm o solavanco dentro dos troços
parados; a análise corta-o. Configuração do robô em
`data/robot_info_2026-11-20.txt`.

## Sessão à mão (02/12) — gravada

Mesmo kit de 20/11 (o mesmo sensor: a calibração do robô vale para estes
dados). Portátil Windows (`Robotica26_main`, `.venv` com Python 3.11); o
Arduino estava com outro sketch e voltou a levar o `imu_bruto`
(`arduino-cli`, COM4).

| Ensaio | Estado | Resultado |
|---|---|---|
| teste 10 s | ✅ | 200 Hz, 0 falhas, \|a\| 1,003 g, ICM-20600 (0x11) |
| **A parado** | ✅ **10 min** (não 25) | 200 Hz, 0 falhas, 100 % parado; desvio do giroscópio (−0,18; −0,55; −0,32) °/s, ruído 0,046 °/s (0,0033 °/s/√Hz), instabilidade ~0,002 °/s (Allan até 200 s); acelerómetro \|a\| 1,0035 g, ruído ~1,1 mg. Temperatura quase constante (25,6 → 25,4 °C): o kit já estava quente, a figura da temperatura fica fraca |
| **A parado, a frio** `143924` | ✅ 20 min (aviso) | 0 falhas; temperatura **24,1 → 26,1 °C** (curva de aquecimento a sério). Toques na mesa nos primeiros 6,4 min; para Allan usar **385–1058 s** (~11 min sem toques); para desvio × temperatura usar tudo |
| **B seis posições** `131058` (principal), `131357` (reserva) | ✅ | 6 faces; desvio (−13; 6; 10) mg, escalas 0,993/0,995/0,993. Com o sensor para baixo a caixa assenta no sensor e balouça ~0,5 °/s: para calibrar o acelerómetro aceitamos até 1 °/s / 0,01 g (`t2_calibracao.py --mao`) |
| **B2 ao acaso** `132016` | ✅ | 18 posições, espalhamento 0,27; elipsoide: desvio (−19; 2; 9) mg, escalas 1,001/1,001/0,995, resíduo 0,1 mg. Escala do B ~0,7 % abaixo (faces não alinhadas à mão): ponto para a comparação |
| **D inclinações** `150147` | ✅ 1 de 3 | paragens a 0/15/30/44/58/72/86°; as duas séries ("rolamento" e "arfagem") ficaram no **mesmo eixo** do sensor (a caixa rodou na mesa entre elas) |
| **D2 abanar** `150528` | ✅ | 30° e 60° com abanões (a gravação de 15:04 foi descartada: fora de tempo) |
| **E mexer e parar** `150639` | ✅ 1 de 3 | volta à marca (0,4°/2,3° → 0,2°/2,5°), 116 s parado no fim |
| **F1 acenar** `151026` (`_4`) | ✅ 1 de 5 | rotação máx 61° (±30° ✔), pico 143 °/s |
| **F2 soco** `151258` (`_2`) | ✅ 1 de 5 | `src/ver_soco.py` (ZUPT nas paragens): **24,7 cm** para 30 cm reais, volta a 12,6 cm; sem ZUPT 7,45 m |
| C | — | não gravado (opcional: o robô deu a escala do giroscópio) |

**Análise com os dados da mão (02/12)** — resultados em `resultados/mao/`
(calibração, figuras Allan/módulo/temperatura) e `resultados/real/t3_t4_2026-12-02_*.png`:

```
t2_calibracao.py --mao --seis B_131058 --acaso B2_132016 --parado A_143924 --allan 385 1058 --saida resultados/mao
t3_t4_orientacao.py <D|D2|E> --cal resultados/mao/calibracao.json --mao
```

| | Seis posições (B) | Elipsoide (B2) | Robô (20/11) |
|---|---|---|---|
| Desvio acc [mg] | −12,8 / 5,9 / 10,2 | −19,2 / 1,9 / 8,6 | −20,9 / 4,0 / 1,4 |
| Escala acc | 0,993 / 0,995 / 0,993 | 1,001 / 1,001 / 0,995 | 1,006 / 1,001 / 0,989 |

- Elipsoide: resíduo 0,07 mg RMS, desalinhamento < 1 mrad.
- Giroscópio (A a frio): desvio (−0,19; −0,59; −0,32) °/s; com a temperatura
  +4 / −20 / +10 m°/s/°C (24,6 → 26,0 °C); ruído 0,0048 / 0,0035 / 0,0033
  °/s/√Hz e instabilidade ~0,002 °/s (Allan só nos 385–1058 s; com os toques
  o x dava 0,009); acelerómetro 0,08–0,09 mg/√Hz.
- D: acelerómetro e giroscópio calibrado concordam a < 1° até 60° (paragens
  16/31/45/60/73/81° na 1.ª série, iguais na 2.ª); acima de ~75° o rolamento
  deixa de estar definido (Euler). O giroscópio **sem** calibrar deriva −60°
  em 2 min.
- E: depois de 20 s a mexer à vontade, de volta à marca o giroscópio erra
  ~1,7° no rolamento e ~1,8° na arfagem face ao acelerómetro.
- D2: o kit mexeu nos primeiros 9,7 s, por isso o giroscópio parte da
  atitude errada; serve só para o acelerómetro durante os abanões.
- `t2_calibracao.py` ganhou `--mao` e `--allan T0 T1`; `t3_t4_orientacao.py`
  ganhou `--mao` (limites de parado 1,5 °/s / 0,015 g).

Gravações fora de tempo (o movimento não coincidiu com o guião) estão em
`data/descartados/`. À mão nunca fica tão quieto como no robô: o
`verificar_mao.py` usa limites de "parado" próprios por ensaio (B/B2/E 1 °/s,
D/D2 1,5 °/s, F 8 °/s com 1 s), e o `_passos.json` dá a hora de cada passo.

Ferramentas novas:
- `src/verificar_mao.py` — verifica cada ensaio à mão logo depois de gravar
  (taxa, falhas, \|a\|, e o que cada ensaio precisa: 6 faces no B, posições
  espalhadas no B2, paragens no D, parado no fim do E e nos gestos) e diz o
  que falta gravar.
- `src/sessao_mao.py` — sessão guiada: os ensaios à mão **com os mesmos
  ângulos e tempos dos do robô** (D = inclinacoes 0..90° de 15° com 5 s
  parado; D2 = abanar a 30° e 60°; F1 = acenar ±30° a 0,5 Hz, 5 ciclos;
  F2 = soco de 300 mm em 2 s), com contagem decrescente e bips, e guarda
  `<ficheiro>_passos.json` com a hora de cada passo (dá o ângulo de cada
  paragem à análise, como as juntas no robô). ~30 min a gravar.
- `LISTA_ENSAIOS_MAO.md` — lista com o comando de cada ensaio.

## Tarefa 1 — Modelos ✅

Escrita no relatório (`secoes/t1.tex`). Modelos com matriz 3×3 completa
(escala, eixos não perpendiculares e rotação da montagem) e desvio.

## Tarefa 2 — Calibração 🟡

**Feito:**
- Calibração com o robô (`src/t2_robo.py`): poses e rotações da 1.ª sessão,
  verificada na 2.ª sessão de poses.

  | | Acelerómetro | Giroscópio |
  |---|---|---|
  | Desvio | (−20,9; 4,0; 1,4) mg | (−0,31; −0,62; −0,31) °/s |
  | Escalas | 1,006 / 1,001 / 0,989 | 0,996 / 0,994 / 0,991 |
  | Rotação da placa | 4,6° | 4,3° |

  Verificação: ângulo à gravidade 4,6° → 0,8°; erro do giroscópio
  1,5 → 0,23 °/s. As duas sessões de poses dão a mesma calibração (a menos de
  1 mg, 0,1 % e 0,2°).
- Vibração dos servos medida: no braço parado o ruído é 4–9× (acc) e 6–20×
  (giro) o da mesa; a mesa do robô e o DC/DC não contam (`CONCEITOS.md`).

**Falta:**
- ❌ **Ensaio A/T** (25 min parado, kit frio): ruído, variância de Allan,
  desvio em função da temperatura. *Porquê:* no robô os servos vibram e não
  servem para o ruído; a temperatura só se vê começando frio.
- ❌ **B e B2** (seis posições e ao acaso, à mão): calibração clássica e por
  elipsoide, para comparar com a do robô. *Porquê:* a tabela de parâmetros
  pelos três métodos é um dos resultados pedidos.
- ❌ **C** (rotações à mão contra a régua): escala do giroscópio sem robô.
- ❌ Correr `t2_calibracao.py` com os dados reais (já testado no simulador).
- ❌ Filtragem (o enunciado sugere): que filtro, corte e efeito no ruído.
- ❌ Figuras 1 a 4 do relatório (|a| antes e depois, giroscópio contra robô,
  temperatura, Allan).

## Tarefas 3 e 4 — Inclinómetro e giroscópio 🟡

**Feito**, com a calibração do robô e a verdade do robô:

| Ensaio | Acelerómetro RMS (máx) | Giroscópio no fim | Sem calibrar |
|---|---|---|---|
| inclinacoes (2 sessões) | 1,7–1,8° (12–13°) | 2,6–2,7° em 110 s | 60–62° |
| abanar | 3,1° (17°) | 0,9° | 40° |
| acenar | 2,5° (14°) | 0,7° | 17° |

**Falta:**
- 🟡 `t3_t4_orientacao.py` procura troços parados pela IMU, o que no robô não
  encontra nenhum (vibração); passar a usá-los pelas juntas, como em
  `t2_robo.py`.
- ❌ **D, D2, E à mão** (inclinações com transferidor, abanar, mexer e pousar):
  os mesmos métodos sem robô, comparados com os ângulos ditos no vídeo.
- ❌ Figura 5 (varrimento de inclinação com verdade, os três métodos e o erro).

## Tarefa 5 — Fusão 🟡 (código e resultados ✅, falta escrever)

**Feito (02/12):** `src/t5_fusao.py` — CI na vertical (não em ângulos de
Euler: sem singularidade a 90°), previsão pelo giroscópio, medida a/|a|;
w fixo varrido (0 e 10⁻⁵…1) e peso dinâmico (P_a aumenta com ||a|−1|, |ω|
e a inovação). R do acelerómetro = **0,8°**, o ruído com os servos ligados
(`motores_ligados`), não o da mesa (0,12°). w e limiares escolhidos na
sessão 1 do robô e avaliados na sessão 2. Calibração do robô
(`calibracao_robo.json`); partida igual para todos (pose do robô no 1.º instante).

```
.venv\Scripts\python src	5_fusao.py --mao     # ~3 min; figuras em resultados/t5/
```

Erro de inclinação na sessão 2, RMS / máx [°]:

| Método | inclinações (D) | abanar (D2) | vaivém (D3) | acenar |
|---|---|---|---|---|
| Acelerómetro (T3) | 1,73 / 12,4 | 3,10 / 16,7 | 3,54 / 20,5 | 2,59 / 14,1 |
| Giroscópio (T4) | 1,55 / 2,8 | 0,84 / 1,5 | 0,66 / 1,2 | 0,67 / 1,6 |
| **CI, melhor w fixo (2·10⁻⁴)** | **0,92 / 1,5** | 0,25 / 0,57 | 0,13 / 0,40 | 0,42 / 1,2 |
| CI dinâmico, ‖a‖−1 (0,01 g) | 0,93 / 1,7 | **0,18 / 0,31** | **0,11 / 0,34** | **0,40 / 1,3** |
| CI dinâmico, \|ω\| (150 °/s) | 0,95 / 1,4 | 0,39 / 0,79 | 0,25 / 0,58 | 0,50 / 1,3 |
| CI dinâmico, inovação (2°) | 0,93 / 1,7 | 0,25 / 0,54 | 0,13 / 0,38 | 0,44 / 1,3 |

Conclusões:
- A CI é melhor que cada um sozinho em todos os ensaios: ~2–5× menos erro
  que o giroscópio e ~10–30× menos que o acelerómetro.
- O melhor w fixo de cada ensaio fica entre 1,6·10⁻⁴ e 6·10⁻⁴ (abanar 2,5·10⁻⁴,
  vaivém 2,5·10⁻⁴, acenar 6·10⁻⁴); fora disso o erro sobe depressa (w = 10⁻²
  dá 4–8× mais). w = 2·10⁻⁴ equivale a o acelerómetro corrigir o giroscópio
  com uma constante de tempo de ~30 s (k ≈ w por amostra).
- O inclinações da sessão 1 (11:33, 1.ª volta, com solavanco) dava melhor w
  = 10⁻², e é por isso que não se ajusta num ensaio só. No inclinações a curva
  é quase plana (~0,9–1,1°): o erro aí vem de outra coisa (escala/montagem a
  ângulos grandes), não do peso.
- O peso dinâmico com ||a|−1| ganha 10–30 % no abanar e no vaivém. **No robô o
  critério ||a|−1| não falhou no vaivém** (contra o previsto em t5.tex): com
  limiar 0,01 g apanha mesmo os 0,1–0,2 g de lado, porque o |a| também
  oscila. O |ω| é o pior (as translações não rodam). Juntar os três, com os
  limiares escolhidos na sessão 1, ficou igual à inovação sozinha.
- Figuras: `resultados/t5/fusao_w.png` (figura 6: erro × w, mínimos, w
  efetivo no abanar) e `fusao_tempo.png` (figura 5: abanar, os 4 métodos e o
  erro); `fusao_2026-12-02_*.png` para o D/D2 à mão (sem verdade).

**Falta:**
- ❌ Passar a tabela e as figuras para `secoes/t5.tex` (Photos/fusao_*.png),
  corrigir a frase sobre o vaivém e pôr P_a, P_g e os limiares.
- ❌ Extra: Kalman como comparação (a confirmar com o professor).

## Tarefa 6 — Gestos 🟡 (código e resultados ✅, falta escrever)

**Feito (02/12):** `src/t6_gestos.py` — orientação pela CI da Tarefa 5
(w fixo 1,6·10⁻⁴; dinâmico ||a|−1| com 0,01 g), a_mundo = R·a − g, dupla
integração e **correção entre repousos** (repousos detetados só pela IMU;
v = 0 neles e rampa de velocidade entre eles). Robô: ensaio deriva a
velocidade normal (`120335`) e a meia velocidade (`120210`) e acenar
(`121712`), contra a posição do robô. Mão: F1_4 e F2_2 de 02/12.

```
.venv\Scripts\python src	6_gestos.py      # figuras em resultados/t6/ (deriva.png = fig. 8, gestos.png = fig. 7)
```

Robô, erro de posição [cm] — na ponta do soco / máximo / final:

| Variante | deriva normal | deriva meia vel. | acenar |
|---|---|---|---|
| sem calibrar, sem correção | 218 / 49 700 / 49 700 | 764 / 227 600 | 1 408 / 23 780 |
| calibrado, sem correção | 17 / 2 246 / 2 246 | 53 / 8 855 | 105 / 1 898 |
| **calibrado + repousos** | **2,6** / 24 / 24 | **6,4 / 9,9 / 6,3** | 33 / 64 |
| calibrado + repousos, orientação só do giroscópio | 2,4 / 18 / 18 | 5,3 / 6,3 / 6,1 | 49 / 104 |

- Sem correção o erro segue a previsão ½·b·t²: com b = 21 mg (desvio por
  calibrar) e com b = g·sin 0,4° (o erro de inclinação que sobra depois da
  fusão) — a curva "calibrado" fica mesmo em cima desta última. Ou seja,
  depois de calibrar, o que limita a posição é a inclinação, não o desvio.
- Com repousos: o soco (300 mm) fica a 2,6 cm na ponta à velocidade normal.
  O quadrado só sai bem a meia velocidade, onde as paragens de 0,5 s nos
  cantos são detetadas (7 repousos): 13 × 19 cm para 15 × 20 cm, erro final
  6 cm. A velocidade normal só se detetam 4 repousos e o quadrado deforma-se
  (24 cm de erro): **sem repouso a cada ~2 s a posição perde-se**.
- O acenar (10 s sem parar) não tem repousos a meio: 33–64 cm de erro; a
  posição de um gesto contínuo não se consegue, a orientação sim (0,4° RMS
  na Tarefa 5).
- A orientação só do giroscópio dá posição igual ou ligeiramente melhor que a
  CI no soco: durante a translação o acelerómetro "vê" inclinação falsa e a
  CI deixa-a entrar um pouco.

Mão (sem verdade):
- **F2 soco** (`151258`): 24,5 cm de distância máxima para 30 cm da régua
  (−18 %), volta a 9,9 cm da partida; sem correção 347 cm. O acelerómetro
  sozinho indica até 20–40° de inclinação falsa durante o soco; a CI e o
  giroscópio ~5° (a mão quase não roda).
- **F1 acenar** (`151026`): rotação até ~60° desde a partida, 5 oscilações
  de ~40–50° pico a pico (o guião pedia ±30°); o acelerómetro sozinho
  exagera até 100° (aceleração centrípeta). Posição: sem repousos a meio,
  ~50 cm de erro — não se usa.

**Falta:**
- ❌ Passar para `secoes/t6.tex` (Photos/deriva.png, Photos/gestos.png,
  números acima; responder às 4 perguntas do 	odo).
- ❌ Fotogramas do vídeo na figura dos gestos (opcional).
- ❌ Perguntar ao professor se a Tarefa 6 pede também a posição.

## Vídeos 🟡

- ✅ 21 vídeos de 20/11 em `video/media/ensaios_2026-11-20/` (fora do git,
  1,8 GB), cada um com o mesmo nome do ficheiro de dados do seu ensaio
  (`<data>_<hora>_<ensaio>.MOV`); 4 sem ensaio (tentativas falhadas e um clip
  solto). `correspondencia.csv` diz de que `IMG_xxxx` veio cada um. O
  `112128_deriva` foi filmado só em parte (32 de 56 s).
- ❌ Vídeos dos ensaios à mão (o enunciado exige-os na Tarefa 2).
- ❌ Ligações no relatório (`secoes/videos.tex`).

## Relatório ❌

Esqueleto no formato dos Labs 1 e 2, modelos e métodos escritos; 44 `\todo`
por preencher (t2: 11, t5: 8, t6: 7, comentário: 6, montagem: 5, t4: 3,
t3: 2, extra e vídeos: 1). `CONCEITOS.md` tem as explicações e os nomes para
escrever as partes de ruído, temperatura e vibração.

## Perguntas ao professor (em aberto)

- O filtro de Kalman é pedido ou é extra?
- Na Tarefa 6, espera só a orientação ou também a posição?
- "O melhor parâmetro" tem de ser fixo, ou pode ser um peso que se adapta?

## Ordem sugerida

1. Ensaios à mão: A/T primeiro (kit frio), depois B, B2, C, D, D2, E, F1, F2,
   com vídeo (`ROTEIRO_ROBO.md`, parte 2).
2. Calibração com os dados da mão e tabela dos três métodos (Tarefa 2).
3. Código da fusão (Tarefa 5) sobre os dados do robô.
4. Gestos e posição (Tarefa 6), robô e mão.
5. Figuras, relatório e vídeos.

Há uma marcação no robô a 26/11 (LSDC3, 10:00–11:30): pode servir para
repetir algum ensaio ou para os extras, se for preciso.
