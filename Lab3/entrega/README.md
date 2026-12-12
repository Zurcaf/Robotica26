# Robótica 2026/27 — Laboratório 3: estimação de trajetória com uma IMU

Grupo 37: Afonso Cruz (102815), Eduardo Batista (99931), Henrique Póvoa (102109).

O relatório é o `Relatorio_Lab3_Grupo37.pdf`. Esta pasta contém o código, os
dados de todos os ensaios e os resultados (parâmetros e figuras) necessários
para reproduzir os valores e as figuras do relatório.

## Estrutura

```
Relatorio_Lab3_Grupo37.pdf   relatório
README.md                    este ficheiro
requirements.txt             dependências Python
src/                         código (um script por tarefa e módulos partilhados)
src/arduino/imu_bruto/       programa do Arduino
src/robo/                    ensaios com o robô e cálculo da referência
data/                        dados medidos (IMU e juntas do robô)
resultados/                  parâmetros de calibração e figuras, tal como usados no relatório
modelos/suporte_imu/         suporte impresso que fixa a IMU à pinça do robô
Lab2/                        cinemática direta e modelo 3D do robô (do Laboratório 2)
```

### `src/`

| Ficheiro | Tarefa | Função |
|---|---|---|
| `arduino/imu_bruto/imu_bruto.ino` | — | lê o ICM-20600 por I2C e envia as contagens a 200 Hz (±4 g, ±500 °/s) |
| `gravar.py` | — | grava a porta série num ficheiro de `data/` |
| `imu_io.py` | — | leitura dos ficheiros e conversão das contagens para g, °/s e °C |
| `calibracao.py` | 2 | deteção de repouso, seis posições, orientações arbitrárias, desvio de Allan |
| `orientacao.py` | 3, 4 | quaterniões, inclinómetro e integração do giroscópio |
| `t2_calibracao.py` | 2 | calibração com os ensaios manuais (A, B e B2) |
| `t2_espetro.py` | 2 | espetro do ruído em repouso: densidade de ruído e oscilação a 9,5 Hz |
| `t2_robo.py` | 2 | calibração com o robô, incluindo a inclinação da base (B2 e C) |
| `t3_t4_orientacao.py` | 3, 4 | inclinómetro e giroscópio sobre o mesmo ensaio |
| `t5_fusao.py` | 5 | *Covariance Intersection* com peso fixo e com peso dinâmico |
| `t6_gestos.py` | 6 | posição por dupla integração, com correção entre repousos |
| `sessao_mao.py`, `verificar_mao.py` | — | guião dos ensaios manuais e verificação de cada gravação |
| `simular.py` | — | leituras simuladas com erros conhecidos, para validar a análise |
| `robo/geometria.py` | — | posição e orientação do sensor no flange do robô |
| `robo/ensaios.py`, `robo/verificar.py` | — | trajetórias dos ensaios do robô e verificação de limites e colisões |
| `robo/correr.py`, `robo/sessao.py` | — | execução dos ensaios no robô, com gravação simultânea da IMU |
| `robo/verdade.py` | 2 a 6 | referência: orientação e posição do sensor a partir das juntas medidas |

### `data/`

Cada ensaio tem o nome `<data>_<hora>_<ensaio>`. Os ensaios do robô (20/11)
têm dois ficheiros, `_imu.csv` e `_robo.csv`; os manuais (02/12) têm um
`.csv` e um `_passos.json` com o instante de cada passo do guião.

| Ensaio do relatório | Ficheiros |
|---|---|
| A, repouso longo | `2026-12-02_143924_A_parado` |
| B, seis posições | `2026-12-02_131058_B_seis_posicoes` |
| B2, orientações arbitrárias | `2026-12-02_132016_B2_acaso` (manual); `2026-11-20_112716_poses` e `120614_poses` (robô) |
| C, rotação conhecida | `2026-11-20_114952_rotacoes` |
| D, inclinações | `2026-11-20_113320_inclinacoes` e `121211_inclinacoes` (robô); `2026-12-02_150147_D_inclinacoes_1` (manual) |
| D2, inclinação com oscilação | `2026-11-20_114629_abanar` e `121424_abanar` (robô); `2026-12-02_150528_D2_abanar` (manual) |
| D3, vaivém | `2026-11-20_114744_vaivem` e `121555_vaivem` |
| E, movimento livre | `2026-12-02_150639_E_mexer_parar_1` |
| F, gestos | `2026-11-20_114905_acenar` e `121712_acenar` (robô); `2026-12-02_151026_F1_acenar_4` e `151258_F2_soco_2` (manuais) |
| G, deriva da posição | `2026-11-20_120335_deriva` (velocidade normal) e `120210_deriva` (metade da velocidade) |
| Vibração do robô | `2026-11-20_122044_motores_ligados`, `123108_mesa_robo_dcdc` e `123239_mesa_robo_sem_dcdc` |

Os restantes ficheiros são repetições e gravações de teste, que o relatório
não usa. `robot_info_2026-11-20.txt` é a configuração lida do controlador.

Formato dos ficheiros da IMU: linhas iniciadas por `#` com a configuração,
seguidas das colunas `t_us,ax,ay,az,temp,gx,gy,gz,t_host`, em contagens do
integrado. `t_us` é o relógio do Arduino e `t_host` a hora do computador à
chegada de cada linha, que é comum aos ficheiros do robô e serve para os
sincronizar.

## Instalação

Python 3.12.

```bash
python -m venv .venv
source .venv/bin/activate          # Windows: .venv\Scripts\activate
pip install -r requirements.txt
```

Todos os comandos são executados **a partir desta pasta**. Os valores
aparecem no terminal e as figuras são gravadas em `resultados/`,
substituindo as que lá estão.

## Reproduzir os resultados

```bash
# Tarefa 2 — ruído, desvio de Allan, temperatura e calibração manual
#            (Figuras 2 e 3 e colunas dos métodos manuais da tabela de parâmetros)
python src/t2_calibracao.py --mao \
    --seis data/2026-12-02_131058_B_seis_posicoes.csv \
    --acaso data/2026-12-02_132016_B2_acaso.csv \
    --parado data/2026-12-02_143924_A_parado.csv \
    --allan 385 1058 --saida resultados/mao
python src/t2_espetro.py                # densidade de ruído e oscilação a 9,5 Hz

# Tarefa 2 — calibração com o robô e inclinação da base (Figura 4)
python src/t2_robo.py

# Tarefas 3 e 4 — inclinómetro e giroscópio num ensaio do robô e num manual
python src/t3_t4_orientacao.py data/2026-11-20_121211_inclinacoes_imu.csv \
    --robo data/2026-11-20_121211_inclinacoes_robo.csv \
    --cal resultados/real/calibracao_robo.json
python src/t3_t4_orientacao.py data/2026-12-02_150639_E_mexer_parar_1.csv \
    --cal resultados/mao/calibracao.json --mao

# Tarefa 5 — fusão (tabela de erros e Figuras 5 e 6); demora cerca de 3 minutos
python src/t5_fusao.py --mao

# Tarefa 6 — gestos e posição (tabela de erros e Figuras 7 e 8)
python src/t6_gestos.py
```

Ordem: `t2_robo.py` grava `resultados/real/calibracao_robo.json`, que as
Tarefas 3 a 6 usam, incluindo a inclinação da base do robô aplicada à
referência. `t2_calibracao.py` grava `resultados/mao/calibracao.json`, usado
nos ensaios manuais. Os dois ficheiros já estão na pasta, pelo que cada
script pode ser executado isoladamente.

## Gravar novos ensaios

```bash
# Ensaios manuais: carregar src/arduino/imu_bruto/ no Arduino Uno e depois
python src/sessao_mao.py --porta COM4          # guião completo, com verificação de cada ensaio
python src/gravar.py A_parado --dur 600        # gravação simples (--listar mostra as portas série)

# Ensaios com o robô (portátil ligado ao controlador por Ethernet)
python src/robo/verificar.py                    # limites, velocidades e colisões no modelo 3D
python src/robo/correr.py inclinacoes           # sem --go, apenas mostra o que seria executado
python src/robo/correr.py inclinacoes --go      # executa e grava a IMU e as juntas
```

Segurança: só são enviadas ao robô trajetórias que passaram em
`verificar.py`, e `correr.py` pede confirmação antes de mover o robô.

## Notas

- No código, a pose obtida das juntas do robô chama-se "verdade"; no
  relatório, "referência".
- Os comentários de alguns scripts indicam os comandos com o prefixo
  `.venv/bin/python` ou `.venv\Scripts\python`; equivalem a `python` com o
  ambiente ativado.
- `Lab2/src/` contém a cinemática direta do Laboratório 2, usada para obter a
  pose do sensor. O modelo em `Lab2/models/lite6/` provém do MuJoCo Menagerie
  (licença no ficheiro `LICENSE`).
