# Resumo Consolidado para o Relatório Técnico — Sistemas de Controle II

- **Grupo:** G4
- **Modalidade:** A — Planta Física Real (Motor DC com escovas + placa Microchip PICDEM Mechatronics + sensor óptico `J7`)
- **Caminho:** 2 — Sintonia Empírica de PID e Discretização
- **Microcontrolador:** ESP32-WROOM-32UE (`/dev/ttyUSB0`, `115200` baud)
- **Ferramentas de Análise:** Python (`pyserial`, `matplotlib`, `scipy`, `python-control==0.10.2`)

---

## 1. Auditoria do Firmware Embarcado (`ESP32`)

Arquivo auditado: `firmware/controlador_pid/controlador_pid.ino`

- **Execução 100% embarcada:** todo o cálculo de controle `u[k]` ocorre em tempo real no ESP32. O computador (`ensaio_pid.py`, `telemetria_tempo_real.py` e `app_gradio.py`) atua exclusivamente como supervisório (envia referência/ganhos e recebe telemetria).
- **Ordem determinística do laço em tempo real (`T_s = 0,02 s` / `50 Hz`, via `esp_timer`):**
  1. Aguardar a interrupção do timer determinístico (`g_timerTick`, linhas 390–393);
  2. Ler o sensor óptico (`GPIO 27`, `PPR = 2`, debounce de `8 ms` + filtro de mediana de 3 períodos) → `y[k]` em RPM (linha 400);
  3. Calcular o sinal de controle `u[k]` em `% PWM` sem alterar ainda os estados internos globais (`calcularPid()`, linhas 423–425);
  4. Enviar `u[k]` **imediatamente** ao atuador PWM (`aplicarPwmPercentual(uPct)`, linha 428) — sem nenhum bloqueio ou escrita serial antes da atuação;
  5. Somente **após** atuar no PWM, atualizar os estados internos (`g_integral`, `g_dFilt`, `g_yPrev`) e transmitir a telemetria CSV `(k, r[k], y[k], u[k])` pela serial (linhas 436–445).
- **Método de discretização:** Diferença regressiva (**Euler Backward**, $s \leftarrow \frac{z - 1}{T_s z}$) na ação integral e na ação derivativa filtrada (aplicada sobre a medição `-y[k]` para eliminar *derivative kick* em degraus de referência).
- **Proteção contra windup (Anti-Windup):** Clamping condicional da parcela integral — o integrador só é atualizado quando a saída bruta `u_raw` não está saturada na mesma direção do erro (`u_raw > 100%` com `e[k] > 0`, ou `u_raw < 0%` com `e[k] < 0`), mantendo `I[k]` limitado em `[0%, 100%]`.

---

## 2. Parâmetros do Sistema, Identificação e Sintonia Empírica

### 2.1 Hardware e Amostragem
| Parâmetro | Valor |
|---|---|
| Período de amostragem (`T_s`) | `0,020 s` (`20 ms`, `f_s = 50 Hz`) |
| Resolução do sensor óptico (`PPR`) | `2 pulsos/revolução` (2 fendas diametralmente opostas) |
| Condicionamento de `J7 → GPIO 27` | `2,2 kΩ + 3,3 kΩ` em série + `INPUT_PULLDOWN` interno do ESP32 |
| Frequência / resolução PWM (`GPIO 25`) | `5 kHz`, `10 bits` (`0..1023`) |
| Limites de saturação do atuador | `u_min = 0,0%`, `u_max = 100,0%` PWM |
| Filtro derivativo de 1ª ordem | $\tau_f = 0{,}040\text{ s}$, $\alpha_d = \frac{T_s}{\tau_f + T_s} = \frac{1}{3} \approx 0{,}3333$ |

### 2.2 Modelo Empírico de Curva de Reação (Malha Aberta — Degrau `45% → 75% PWM`)
Dados brutos: `python/dados/degrau_s_20261221_140713.csv` (`T_s = 0,025 s`).
$$G(s) = \frac{K e^{-L s}}{T s + 1} = \frac{23{,}011\,e^{-0{,}0247 s}}{0{,}0296 s + 1} \qquad (R^2 = 0{,}904,\ \text{RMSE} = 26{,}65\text{ RPM})$$
- Regime em `45% PWM`: `y_0 = 449,4 RPM` | Regime em `75% PWM`: `y_1 = 1147,3 RPM`
- Ganho estático: $K = 23{,}011\text{ RPM/\%PWM}$ | Atraso aparente: $L = 0{,}0247\text{ s}$ | Constante de tempo: $T (\tau) = 0{,}0296\text{ s}$

### 2.3 Ganhos — Forma Paralela `(Kp, Ki, Kd)` e Forma Padrão ISA `(Kp, Ti, Td)`
| Sintonia | $K_p$ (`%PWM/RPM`) | $K_i$ (`%PWM/(RPM·s)`) | $K_d$ (`%PWM·s/RPM`) | $T_i = K_p/K_i$ (`s`) | $T_d = K_d/K_p$ (`s`) | $N = T_d / \tau_f$ |
|---|---:|---:|---:|---:|---:|---:|
| Ziegler-Nichols PI (Base) | `0,04677` | `0,56720` | `0,000000` | `0,0825` | `0,0000` | `0,000` |
| Ziegler-Nichols PID (Base) | `0,06236` | `1,26040` | `0,000771` | `0,0495` | `0,0124` | `0,309` |
| IMC / Lambda PI ($\lambda = 0{,}08\text{ s}$) | `0,01227` | `0,41490` | `0,000000` | `0,0296` | `0,0000` | `0,000` |
| **PID Refinado (Final ESP32)** | **`0,02500`** | **`0,45000`** | **`0,000300`** | **`0,0556`** | **`0,0120`** | **`0,300`** |

---

## 3. Função de Transferência Discreta $D(z)$ e Equação a Diferenças (ESP32)

Para o **PID Refinado** ($K_p = 0{,}025$, $K_i = 0{,}45$, $K_d = 0{,}0003$, $T_s = 0{,}02\text{ s}$, $\tau_f = 0{,}04\text{ s}$):

- **Controlador contínuo:**
  $$D(s) = K_p + \frac{K_i}{s} + \frac{K_d s}{\tau_f s + 1} = \frac{0{,}0325 s^2 + 1{,}075 s + 11{,}25}{s^2 + 25 s}$$
- **Controlador discreto exato (Euler Backward — implementado no ESP32):**
  $$D(z) = \frac{0{,}039\,z^2 - 0{,}05767\,z + 0{,}02167}{z^2 - 1{,}6667\,z + 0{,}6667}$$
  - **Polos de $D(z)$:** $p_1 = 1{,}0000$ (integrador) e $p_2 = 0{,}6667$ (filtro derivativo)
  - **Zeros de $D(z)$:** $z_{1,2} = 0{,}7393 \pm 0{,}0947j$
  - **Estabilidade em malha fechada $T(z) = \frac{D(z)G(z)}{1 + D(z)G(z)}$:** polos em $0{,}2967 \pm 0{,}5515j$, $0{,}8260$, $0{,}7561$ ($|p|_{\max} = 0{,}8260 < 1 \implies$ **estável**).

- **Equações a diferenças exatas executadas no ESP32 a cada `T_s = 0,02 s`:**
  ```text
  e[k]    = r[k] - y[k]
  P[k]    = 0.02500 * e[k]
  I_cand  = I[k-1] + 0.009000 * e[k]
  d_f[k]  = 0.3333 * (-(y[k] - y[k-1]) / 0.02) + 0.6667 * d_f[k-1]
  D[k]    = 0.000300 * d_f[k]
  u_raw   = P[k] + I_cand + D[k]
  u[k]    = sat(u_raw, 0.0, 100.0)
  I[k]    = I_cand  (se não saturado na mesma direção de e[k]; senão mantém I[k-1])
  ```

---

## 4. Tabela Consolidada de Métricas Experimentais (Degrau `650 → 1100 RPM`, `T_s = 0,02 s`)

| Ensaio | Arquivo CSV | `Mp` (%) | `T_p` (s) | `T_r` (s) | `T_acom` ±2% (s) | `T_acom` ±5% (s) | `e_ss` (RPM) | `u_max` (%) | `u_med` (%) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| **Sintonia Base (`ZN-PI`)** | `pid_zn_pi_20261221_151218.csv` | `27,52%` | `0,080` | `0,020` | `0,900` | `0,540` | `-0,99` | `88,2%` | `60,2%` |
| Sintonia Base (`ZN-PID`, agressiva) | `pid_zn_pid_20261221_151341.csv` | `96,87%` | `0,520` | `0,000` | *(não acomoda)* | *(não acomoda)* | `+9,61` | `100,0%` | `54,6%` |
| **Ajuste Fino (`PID Refinado`)** | `pid_pid_refinado_20261221_143202.csv` | **`1,89%`** | **`0,560`** | **`0,060`** | **`0,300`** | **`0,300`** | **`-0,80`** | **`78,0%`** | **`60,5%`** |
| **Perturbação / Anti-Windup (`1400 RPM`)** | `live_perturbacao_20261221_163409.csv` | *(3 frenagens manuais; `y_min = 639,9 RPM`)* | — | — | `< 0,50` *(pós-frenagem)* | `< 0,40` *(pós-frenagem)* | `~0,0` | **`100,0%`** *(11,44 s sat.)* | `69,9%` |

- **Detalhamento do ensaio de perturbação e anti-windup (`live_perturbacao_20261221_163409.csv`, 5398 amostras, `107,9 s`, `T_s = 0,02 s`):**
  - Rastreamento limpo nos degraus `900 → 1100 → 900 → 1400 → 900 RPM`.
  - Em `r = 1400 RPM`, foram aplicadas 3 frenagens mecânicas no eixo (`t = 80,32–87,26 s` [6,94 s], `90,84–92,74 s` [1,90 s] e `93,08–95,82 s` [2,74 s]), levando `u[k]` à saturação máxima de **`100,0% PWM`** por `11,44 s` acumulados (572 amostras).
  - Ao liberar o eixo, o **anti-windup por clamping condicional** impediu o acúmulo excessivo do integrador, fazendo `u[k]` desengatar imediatamente de `100%` para `~82%` e recuperando `1400 RPM` sem atraso de windup.

### Notas Técnicas para o Relatório
1. **Justificativa do filtro derivativo forte ($\tau_f = 0{,}04\text{ s}$, $N = T_d / \tau_f = 0{,}300$):** como o disco do sensor óptico possui apenas **`PPR = 2`** pulsos por revolução e a malha opera em **`T_s = 0,02 s` (`50 Hz`)**, o sinal de velocidade medido apresenta quantização temporal e leve assimetria mecânica entre as duas fendas. O filtro derivativo de 1ª ordem com constante de tempo $\tau_f = 0{,}04\text{ s}$ ($\alpha_d = 1/3$), combinado com o debounce de `8 ms` e filtro de mediana de 3 períodos na leitura do encoder, atenua a amplificação de ruído em alta frequência na parcela derivativa (explicando também por que o `ZN-PID` clássico com $K_d$ elevado oscilou fortemente).
2. **Derivada na medição (*derivative on measurement*) vs. forma equivalente $D(z)$:** no firmware do ESP32, a parcela derivativa é calculada sobre `-y[k]` (e não sobre `e[k] = r[k] - y[k]`) para eliminar o *derivative kick* (pico impulsivo em `u[k]`) nos degraus de referência. A função de transferência $D(z)$ analisada em `python-control` representa a forma equivalente aplicada ao erro $E(z)$, o que preserva integralmente os polos de malha fechada $T(z)$, a estabilidade e a resposta em frequência da malha de realimentação (rejeição a perturbações e ruído).

---

## 5. Lista de Figuras Geradas em Alta Resolução (`300 DPI` em `python/figuras/`)

1. `python/figuras/01_identificacao_curva_reacao.png` — Ensaio empírico inicial em malha aberta (`45% → 75% PWM`), modelo FOPDT e reta tangente (`K`, `L`, `T`).
2. `python/figuras/02_dz_polos_zeros.png` — Mapa de polos e zeros de `D(z)` no plano-z com círculo unitário (`|z| = 1`).
3. `python/figuras/03_dz_bode.png` — Diagrama de Bode de `D(s)` vs `D(z)` (Euler Backward vs Tustin).
4. `python/figuras/04_validacao_sim_vs_real.png` — Validação em malha fechada: simulação discreta `D(z)G(z)` (`python-control==0.10.2`) vs planta real (ESP32).
5. `python/figuras/05_resposta_sintonia_base.png` — Resposta experimental isolada da sintonia base (`r[k]`, `y[k]`, `u[k]`).
6. `python/figuras/06_resposta_ajuste_fino.png` — Resposta experimental isolada do ajuste fino (`r[k]`, `y[k]`, `u[k]`) com faixa `±2%`.
7. `python/figuras/07_comparacao_base_vs_refinado.png` — Sobreposição comparativa (sintonia base vs ajuste fino).
8. `python/figuras/08_perturbacao_antiwindup.png` — Ensaio ao vivo de rastreamento, perturbação de carga no eixo, saturação em `100% PWM` e recuperação sem windup (`live_perturbacao_20261221_163409.csv`).
