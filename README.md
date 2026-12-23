# Sistemas de Controle II — Projeto Final (Grupo G4)

**Modalidade A:** Planta Física Real (Motor DC com escovas + placa Microchip PICDEM Mechatronics + sensor óptico `J7`)  
**Caminho 2:** Sintonia Empírica de PID e Discretização em Tempo Real no ESP32 (`T_s = 0,02 s` / `50 Hz`)

---

## Demonstração em vídeo

**[▶ Assistir à demonstração no Google Drive](https://drive.google.com/file/d/1f5rfC9pT4JuTmCDu8-UTezTDu9_NJWRF/view?usp=sharing)**

O vídeo mostra a montagem da bancada, as mudanças de referência e a resposta do motor à frenagem manual.

[![Frenagem manual do motor na bancada com a telemetria ao vivo](docs/capa-video.png)](https://drive.google.com/file/d/1f5rfC9pT4JuTmCDu8-UTezTDu9_NJWRF/view?usp=sharing)

---

## Relatório técnico

[![Capa do relatório do Grupo G4](docs/capa-relatorio.png)](Relat%C3%B3rio%20Projeto%20Controles%202%20Grupo%20G4.pdf)

**[Abrir relatório completo em PDF](Relat%C3%B3rio%20Projeto%20Controles%202%20Grupo%20G4.pdf)**

---

## Estrutura do Repositório

```text
controles2/
├── firmware/
│   ├── teste_motor/              # Etapa 1: teste seguro da ponte H em malha aberta
│   ├── teste_sensor/             # Etapa 2: validação do sensor óptico J7 no GPIO 27 (PPR = 2)
│   ├── identificacao_degrau/     # Etapa 3: ensaio em degrau 45% -> 75% PWM (curva de reação)
│   └── controlador_pid/          # Etapa 4 (FINAL): PID discreto determinístico no ESP32 (Ts = 20 ms)
├── python/
│   ├── requirements.txt          # pyserial, matplotlib, scipy, control==0.10.2, gradio
│   ├── coleta_degrau.py          # Coleta CSV do ensaio em malha aberta
│   ├── analise_malha_aberta.py   # Ajuste FOPDT + reta tangente + ganhos base ZN/IMC
│   ├── analise_controlador_dz.py # Análise teórica de D(z) com python-control==0.10.2
│   ├── ensaio_pid.py             # Ensaio padronizado em malha fechada (650 -> 1100 -> 750 -> 0 RPM)
│   ├── gerar_figuras_experimentais.py # Geração das figuras experimentais (300 DPI)
│   ├── telemetria_tempo_real.py  # Telemetria ao vivo (pyserial + matplotlib) para vídeo e perturbação
│   ├── app_gradio.py             # Painel supervisório opcional em Gradio
│   ├── dados/                    # CSVs brutos coletados na bancada
│   └── figuras/                  # Figuras finais em alta resolução (300 DPI) para o relatório
├── RESUMO_RELATORIO.md           # Consolidação de parâmetros, equações, métricas e figuras
├── .gitignore
└── README.md
```

---

## Mapa de Ligações Físicas (ESP32-WROOM-32UE ↔ PICDEM Mechatronics)

Motor DC ligado em `DRIVE 1` e `DRIVE 2` (jumpers `J2` e `J3` abertos; fonte externa `9 V` na PICDEM; pressionar `SW5 CLR FAULT` se o latch de sobrecorrente estiver ativo ao energizar).

| ESP32 | PICDEM Mechatronics | Função / Observação |
|---|---|---|
| `GND` | `VSS` / `GND` | Referência comum |
| `GPIO 33` | `P1` | Habilita lado alto do Canal 1 (**ativo em `HIGH`**, desligado em `LOW`) |
| `GPIO 25` | `PWM2` | Sinal PWM do Canal 2 (**ativo em `HIGH`**, `5 kHz`, `10 bits`) |
| `GPIO 26` | `N2` | Habilita lado baixo do Canal 2 (**ativo em `HIGH`**, desligado em `LOW`) |
| `GPIO 27` | `J7` (Optical Interrupter) | Sensor óptico (`2 PPR`) via `2,2 kΩ + 3,3 kΩ` em série + `INPUT_PULLDOWN` interno |

---

## Como Reproduzir

### 1. Compilar e gravar o firmware final no ESP32 (`arduino-cli`)
```fish
arduino-cli compile --fqbn esp32:esp32:esp32 firmware/controlador_pid
arduino-cli upload --fqbn esp32:esp32:esp32 -p /dev/ttyUSB0 firmware/controlador_pid
```

### 2. Preparar o ambiente Python
```fish
python3 -m venv --system-site-packages python/.venv
python/.venv/bin/pip install -r python/requirements.txt
```

### 3. Reproduzir todas as análises e figuras (`300 DPI` em `python/figuras/`)
```fish
python/.venv/bin/python python/analise_malha_aberta.py
python/.venv/bin/python python/analise_controlador_dz.py
python/.venv/bin/python python/gerar_figuras_experimentais.py
```

### 4. Rodar ensaios na bancada e telemetria em tempo real
```fish
# Ensaio padronizado em malha fechada (11 s, para o motor automaticamente):
python/.venv/bin/python python/ensaio_pid.py --label pid_refinado --kp 0.025 --ki 0.45 --kd 0.0003

# Telemetria ao vivo (pyserial + matplotlib) para demonstração e teste de perturbação/anti-windup:
python/.venv/bin/python python/telemetria_tempo_real.py --ref 900

# Painel supervisório Gradio (opcional):
python/.venv/bin/python python/app_gradio.py
```
