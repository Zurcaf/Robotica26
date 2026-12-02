# Lab 3 — lista para os ensaios à mão (Windows)

Sem robô: só a IMU ligada ao Arduino e ao portátil. Ordem pensada para o kit
começar frio (ensaio A/T primeiro). Total ~1h30 a gravar.

Comandos na **linha de comandos (cmd)**, sempre a partir de `Lab3`.

## 0. Preparar (uma vez)

| ✔ | O quê | Comando / como |
|---|---|---|
| ☐ | Levar: caixa ou esquadro rígido, fita-cola, régua, transferidor (ou telemóvel), marca de fita na mesa (ensaio E), tripé do telemóvel, adaptador USB-C→USB-A | — |
| ☐ | Ir para a pasta do Lab 3 | `cd C:\Users\Administrador\Desktop\ROB\Robotica26_main\Lab3` |
| ☐ | Carregar o sketch no Arduino (Arduino IDE → abrir → placa **Arduino Uno** → porta → **Upload**) | abrir `src\arduino\imu_bruto\imu_bruto.ino` |
| ☐ | Ver a porta do Arduino (a COM3 deste PC é da Intel, **não é o Arduino**) | `.venv\Scripts\python src\gravar.py --listar` |
| ☐ | Guardar a porta numa variável (trocar COM5 pela que apareceu) | `set PORTA=COM5` |
| ☐ | Teste de 10 s: deve mostrar ~200 Hz, 0 falhas, \|a\| ≈ 1 g | `.venv\Scripts\python src\gravar.py teste --dur 10 --porta %PORTA%` |

Regras para todos os ensaios: **filmar cada um** (o vídeo com o mesmo nome do
ficheiro), **começar e acabar 5 s parado**, apontar no papel a ordem e o que
correu mal. Sem `--dur`, a gravação pára com **Ctrl+C**.

## 1a. Forma mais fácil: a sessão guiada (recomendado)

Faz todos os ensaios que faltam, pela ordem, com os **mesmos ângulos e tempos
dos ensaios do robô**: diz o que filmar, espera pelo Enter, grava, mostra o que
fazer e quanto falta (bips a cada mudança, metrónomo no acenar), verifica logo
e pergunta se é para repetir. Ao lado de cada ficheiro fica `_passos.json` com
a hora de cada passo.

| ✔ | O quê | Comando |
|---|---|---|
| ✅ | A (10 min) — feito a 02/12 | — |
| ☐ | Ensaiar o guião sem Arduino (opcional, rápido) | `.venv\Scripts\python src\sessao_mao.py --seco` |
| ☐ | **Todos os que faltam** (~30 min a gravar) | `.venv\Scripts\python src\sessao_mao.py --porta %PORTA%` |
| ☐ | Só alguns (ex.: sem o C, que é opcional) | `.venv\Scripts\python src\sessao_mao.py B B2 D D2 E F1 F2 --porta %PORTA%` |

Em cada ensaio, escrever `s` no Enter salta-o.

## 1b. Ensaio a ensaio, à mão (alternativa)

Depois de **cada** gravação, corre a linha "verificar" e só passa ao seguinte
com `[OK   ]` ou `[AVISO]` aceitável. `<ficheiro>` = o nome que o gravador
mostrou (está em `data\`).

| ✔ | Ensaio | Como | Gravar | Verificar (tem de dar…) |
|---|---|---|---|---|
| ✅ | **A/T — parado frio** (feito 02/12, 10 min) | **PRIMEIRO**, kit acabado de ligar, pousado na mesa, robô desligado, ninguém toca na mesa | `.venv\Scripts\python src\gravar.py A_parado --dur 1500 --porta %PORTA%` | `.venv\Scripts\python src\verificar_mao.py data\<ficheiro>` → ≥ 20 min, ≥ 95 % parado, temperatura a subir ≥ 3 °C |
| ☐ | **B — seis posições** | kit preso à caixa; cada face para baixo 20 s: +z, −z, +x, −x, +y, −y | `.venv\Scripts\python src\gravar.py B_seis_posicoes --porta %PORTA%` | 6 posições, faces `+x +y +z -x -y -z` todas |
| ☐ | **B2 — ao acaso** | 18 posições bem espalhadas, 10 s paradas cada, sem alinhar | `.venv\Scripts\python src\gravar.py B2_acaso --porta %PORTA%` | ≥ 12 posições (ideal 18), espalhamento ≥ 0.12 |
| ☐ | **C — rotações** ×3 | caixa encostada à régua; em x: +90°, −90°, +360°, −360°, **5 s parado entre cada**; depois y e z | `.venv\Scripts\python src\gravar.py C_rotacao_1 --porta %PORTA%` (e `_2`, `_3`) | rotações nos 3 eixos, erro ao múltiplo de 90° < 15° |
| ☐ | **D — inclinações** ×3 | rolamento 0, 15, 30, 45, 60, 90° (5 s em cada, **dizer o ângulo em voz alta**), voltar a 0; depois arfagem | `.venv\Scripts\python src\gravar.py D_inclinacoes_1 --porta %PORTA%` (e `_2`, `_3`) | ≥ 10 paragens, ângulos a subir até ~90° |
| ☐ | **D2 — inclinar a abanar** | como o D, com abanões de lado durante 5 s a 30° e a 60° | `.venv\Scripts\python src\gravar.py D2_abanar --porta %PORTA%` | paragens + abanões visíveis |
| ☐ | **E — mexer e parar** ×3 | mexer à vontade 20 s, **pousar exatamente na marca de partida**, 2 min parado | `.venv\Scripts\python src\gravar.py E_mexer_parar_1 --dur 160 --porta %PORTA%` (e `_2`, `_3`) | parado no fim ≥ 90 s |
| ☐ | **F1 — acenar** ×5 | kit preso à mão com fita, cotovelo apoiado, antebraço a oscilar **devagar**; 3 s parado no início e no fim | `.venv\Scripts\python src\gravar.py F1_acenar_1 --porta %PORTA%` (até `_5`) | parado ≥ 2 s nas duas pontas, gesto ~20 s |
| ☐ | **F2 — soco** ×5 | mão a avançar **devagar ao longo da régua** e voltar; 3 s parado no início e no fim | `.venv\Scripts\python src\gravar.py F2_soco_1 --porta %PORTA%` (até `_5`) | parado ≥ 2 s nas duas pontas |

Se o tempo apertar: 1 repetição no C, D e E, e 3 no F. **O A, o B e o B2 não se cortam.**

## 2. Antes de desmontar

| ✔ | O quê | Comando |
|---|---|---|
| ☐ | Resumo de todos os ensaios: o que está bom e o que falta | `.venv\Scripts\python src\verificar_mao.py` |
| ☐ | Calibração com os dados da mão (Tarefa 2): \|a\| perto de 1 g depois de calibrar | `.venv\Scripts\python src\t2_calibracao.py --seis data\<B>.csv --acaso data\<B2>.csv --parado data\<A>.csv --rotacao data\<C_1>.csv` |
| ☐ | Inclinómetro e giroscópio (Tarefas 3 e 4) num D: ângulos de cada paragem, comparar com o vídeo | `.venv\Scripts\python src\t3_t4_orientacao.py data\<D_1>.csv` |
| ☐ | Vídeos: um por ensaio, com o nome do ficheiro de dados | — |
| ☐ | Avisar para o commit (dados e vídeos fora do git, como os de 20/11) | — |

Se algo der `[FALHA]`, repetir esse ensaio **agora**, não noutro dia.

## Perguntas ao professor

1. O filtro de Kalman é pedido ou é extra?
2. Na Tarefa 6 espera só a orientação ou também a posição?
3. "O melhor parâmetro" tem de ser fixo, ou pode ser um peso que se adapta?
