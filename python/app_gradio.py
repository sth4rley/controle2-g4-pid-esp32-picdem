#!/usr/bin/env python3
"""
Sistemas de Controle II - Grupo G4 (Modalidade A - Planta Fisica Real)
Interface Supervisorio Gradio para o Controlador PID em Tempo Real no ESP32.

IMPORTANTE:
  O controlador PID deterministico (Ts = 20 ms) roda 100% no ESP32.
  Esta interface atua apenas como painel supervisorio, coleta CSV e analise.

Uso:
  python/.venv/bin/python python/app_gradio.py
"""

import atexit
from collections import deque
import csv
from datetime import datetime
from pathlib import Path
import threading
import time

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import gradio as gr
import numpy as np
import serial

from ensaio_pid import calcular_metricas_degrau

DADOS_DIR = Path(__file__).resolve().parent / "dados"
DADOS_DIR.mkdir(parents=True, exist_ok=True)
TS_MS = 20
BAUD_RATE = 115200

PRESETS = {
    "PID Refinado (Recomendado)": (0.0250, 0.4500, 0.00030, "pid_refinado"),
    "Ziegler-Nichols PI": (0.0468, 0.5670, 0.00000, "zn_pi"),
    "Ziegler-Nichols PID": (0.0624, 1.2600, 0.00077, "zn_pid"),
    "IMC / Lambda PI (Suave)": (0.0123, 0.4150, 0.00000, "imc_pi"),
}


class LiveSerialController:
    """Gerencia conexao serial em tempo real para a Aba 2 (Controle ao Vivo)."""

    def __init__(self, maxlen: int = 750) -> None:
        self._lock = threading.Lock()
        self._ser: serial.Serial | None = None
        self._thread: threading.Thread | None = None
        self._running = False
        self._buffer: deque[tuple[float, float, float, float]] = deque(maxlen=maxlen)
        self._t0: float = 0.0
        self._port: str = "/dev/ttyUSB0"
        self._last_status: str = "Desconectado"

    @property
    def is_connected(self) -> bool:
        with self._lock:
            return self._running and self._ser is not None and self._ser.is_open

    def connect(self, port: str) -> str:
        self.disconnect()
        try:
            ser = serial.Serial(port, BAUD_RATE, timeout=0.2)
            time.sleep(1.2)
            ser.reset_input_buffer()
        except Exception as exc:
            return f"Erro ao abrir {port}: {exc}"

        with self._lock:
            self._ser = ser
            self._port = port
            self._running = True
            self._buffer.clear()
            self._t0 = time.monotonic()
            self._last_status = f"Conectado em {port} (115200 baud) — motor parado."
            self._thread = threading.Thread(target=self._reader_loop, daemon=True)
            self._thread.start()
        return self._last_status

    def disconnect(self) -> str:
        with self._lock:
            self._running = False
            ser = self._ser
            self._ser = None

        if ser is not None:
            try:
                if ser.is_open:
                    ser.write(b"0\n")
                    ser.flush()
                    time.sleep(0.1)
                    ser.close()
            except Exception:
                pass
        with self._lock:
            self._last_status = "Desconectado (motor parado com seguranca)."
        return self._last_status

    def send_command(self, cmd: str) -> str:
        with self._lock:
            if not self._running or self._ser is None or not self._ser.is_open:
                return "Conecte-se primeiro na porta serial."
            try:
                self._ser.write((cmd.strip() + "\n").encode("ascii"))
                self._ser.flush()
                return f"Comando enviado: `{cmd.strip()}`"
            except Exception as exc:
                return f"Erro ao enviar comando: {exc}"

    def clear_buffer(self) -> None:
        with self._lock:
            self._buffer.clear()
            self._t0 = time.monotonic()

    def get_snapshot(self) -> list[tuple[float, float, float, float]]:
        with self._lock:
            return list(self._buffer)

    def _reader_loop(self) -> None:
        while True:
            with self._lock:
                if not self._running or self._ser is None:
                    break
                ser = self._ser
            try:
                raw = ser.readline()
                if not raw:
                    continue
                line = raw.decode("utf-8", errors="replace").strip()
                if not line or line.startswith("#") or line.startswith("k,"):
                    continue
                parts = line.split(",")
                if len(parts) == 4:
                    r = float(parts[1])
                    y = float(parts[2])
                    u = float(parts[3])
                    t_rel = time.monotonic() - self._t0
                    with self._lock:
                        self._buffer.append((t_rel, r, y, u))
            except Exception:
                time.sleep(0.05)


LIVE = LiveSerialController()
atexit.register(LIVE.disconnect)


def listar_csvs_pid() -> list[str]:
    files = sorted(DADOS_DIR.glob("pid_*.csv"), key=lambda p: p.stat().st_mtime, reverse=True)
    return [p.name for p in files]


def aplicar_preset(nome: str):
    kp, ki, kd, label = PRESETS[nome]
    return kp, ki, kd, label


def plotar_ensaio_unico(t_s: np.ndarray, r: np.ndarray, y: np.ndarray, u: np.ndarray, titulo: str):
    fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(9.5, 5.8))
    ax1.step(t_s, r, where="post", color="black", linestyle="--", linewidth=1.4, label="r[k] - Referencia (RPM)")
    ax1.plot(t_s, y, color="tab:blue", linewidth=1.7, label="y[k] - Velocidade medida (RPM)")
    ax1.set_ylabel("Velocidade (RPM)")
    ax1.set_title(titulo)
    ax1.grid(True, linestyle="--", alpha=0.5)
    ax1.legend(loc="best")

    ax2.step(t_s, u, where="post", color="tab:orange", linewidth=1.5, label="u[k] - PWM (%)")
    ax2.set_xlabel("Tempo (s)")
    ax2.set_ylabel("Sinal de Controle u[k] (% PWM)")
    ax2.set_ylim(-5, 105)
    ax2.grid(True, linestyle="--", alpha=0.5)
    ax2.legend(loc="best")

    fig.tight_layout()
    return fig


def rodar_ensaio_padronizado(port: str, kp: float, ki: float, kd: float, label: str):
    # Garante que a sessao ao vivo nao esteja segurando a porta
    if LIVE.is_connected:
        LIVE.disconnect()

    label_clean = "".join(c if (c.isalnum() or c in "_-") else "_" for c in (label or "pid"))
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = DADOS_DIR / f"pid_{label_clean}_{timestamp}.csv"
    png_path = DADOS_DIR / f"pid_{label_clean}_{timestamp}.png"

    amostras = []
    try:
        with serial.Serial(port, BAUD_RATE, timeout=1.0) as ser:
            time.sleep(1.5)
            ser.reset_input_buffer()

            ser.write(f"g {kp:.6f} {ki:.6f} {kd:.6f}\n".encode("ascii"))
            ser.flush()
            time.sleep(0.2)
            ser.reset_input_buffer()

            ser.write(b"t\n")
            ser.flush()

            iniciado = False
            deadline = time.monotonic() + 16.0
            while time.monotonic() < deadline:
                raw = ser.readline()
                if not raw:
                    continue
                line = raw.decode("utf-8", errors="replace").strip()
                if not line:
                    continue
                if line.startswith("#START"):
                    iniciado = True
                    continue
                if line.startswith("#END") or line.startswith("#ABORTED"):
                    break
                if line.startswith("#") or line.startswith("k,"):
                    continue
                if iniciado:
                    parts = line.split(",")
                    if len(parts) == 4:
                        try:
                            amostras.append((int(parts[0]), float(parts[1]), float(parts[2]), float(parts[3])))
                        except ValueError:
                            pass
    except Exception as exc:
        choices = listar_csvs_pid()
        return f"Erro na comunicacao serial: {exc}", "", None, gr.update(choices=choices)

    if not amostras:
        choices = listar_csvs_pid()
        return "Nenhuma amostra recebida do ESP32. Verifique a porta e a alimentacao.", "", None, gr.update(choices=choices)

    with csv_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["k", "t_s", "r_rpm", "y_rpm", "u_pwm"])
        for k, r, y, u in amostras:
            writer.writerow([k, f"{k * TS_MS / 1000.0:.3f}", f"{r:.2f}", f"{y:.2f}", f"{u:.2f}"])

    arr = np.array(amostras, dtype=float)
    t_s = arr[:, 0] * (TS_MS / 1000.0)
    r_rpm, y_rpm, u_pwm = arr[:, 1], arr[:, 2], arr[:, 3]
    m = calcular_metricas_degrau(t_s, r_rpm, y_rpm)

    titulo = (
        f"Malha Fechada PID ({label_clean}) | T_s={TS_MS/1000.0:.2f}s | Kp={kp:.4f}, Ki={ki:.4f}, Kd={kd:.5f}\n"
        f"Mp={m['mp_pct']:.1f}% | T_p={m['tp_s']:.2f}s | T_acom(±2%)={m['t_acom2_s']:.2f}s | "
        f"T_acom(±5%)={m['t_acom5_s']:.2f}s | e_ss={m['ess_rpm']:+.2f} RPM"
    )
    fig = plotar_ensaio_unico(t_s, r_rpm, y_rpm, u_pwm, titulo)
    fig.savefig(png_path, dpi=150)

    tabela_md = (
        "### Métricas no Degrau Principal (`650 → 1100 RPM`)\n"
        "| Métrica | Valor |\n"
        "|---|---|\n"
        f"| **Período de amostragem (`T_s`)** | `{TS_MS/1000.0:.3f} s` (`{TS_MS} ms`) |\n"
        f"| **Ganhos** | `Kp={kp:.5f}`, `Ki={ki:.5f}`, `Kd={kd:.6f}` |\n"
        f"| **Sobressinal (`Mp`)** | **`{m['mp_pct']:.2f}%`** (pico `{m['y_max']:.1f} RPM`) |\n"
        f"| **Tempo de pico (`T_p`)** | **`{m['tp_s']:.3f} s`** (`{m['tp_s']*1000:.0f} ms`) |\n"
        f"| **Tempo de subida (`T_r`, 10→90%)** | **`{m['tr_s']:.3f} s`** (`{m['tr_s']*1000:.0f} ms`) |\n"
        f"| **Tempo de acomodação `T_acom` (±2%)** | **`{m['t_acom2_s']:.3f} s`** (`{m['t_acom2_s']*1000:.0f} ms`) |\n"
        f"| **Tempo de acomodação `T_acom` (±5%)** | **`{m['t_acom5_s']:.3f} s`** (`{m['t_acom5_s']*1000:.0f} ms`) |\n"
        f"| **Erro em regime (`e_ss`)** | **`{m['ess_rpm']:+.2f} RPM`** (`{m['ess_pct']:.2f}%`) |\n"
        f"| **Esforço `u_max` / `u_med`** | `{np.max(u_pwm):.1f}%` / `{np.mean(u_pwm):.1f}%` |\n"
    )

    choices = listar_csvs_pid()
    status = f"Ensaio concluído! {len(amostras)} amostras salvas em `{csv_path.name}`."
    return status, tabela_md, fig, gr.update(choices=choices, value=choices[:3])


def comparar_ensaios(nomes_csv: list[str]):
    if not nomes_csv:
        return "Selecione pelo menos um arquivo CSV para comparar.", None

    fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(10.0, 6.2))
    linhas_md = [
        "### Tabela Comparativa (Degrau `650 → 1100 RPM`, `T_s = 0,02 s`)",
        "| Ensaio | Mp (%) | T_p (s) | T_r (s) | T_acom ±2% (s) | T_acom ±5% (s) | e_ss (RPM) | u_max (%) |",
        "|---|---:|---:|---:|---:|---:|---:|---:|",
    ]

    ref_plotada = False
    for nome in nomes_csv:
        path = DADOS_DIR / nome
        if not path.exists():
            continue
        rows = []
        with path.open("r", encoding="utf-8") as f:
            for row in csv.DictReader(f):
                rows.append((float(row["t_s"]), float(row["r_rpm"]), float(row["y_rpm"]), float(row["u_pwm"])))
        if not rows:
            continue
        arr = np.array(rows, dtype=float)
        t_s, r_rpm, y_rpm, u_pwm = arr[:, 0], arr[:, 1], arr[:, 2], arr[:, 3]
        rotulo = nome.replace("pid_", "").replace(".csv", "")

        if not ref_plotada:
            ax1.step(t_s, r_rpm, where="post", color="black", linestyle="--", linewidth=1.4, label="r[k] - Referencia")
            ref_plotada = True

        ax1.plot(t_s, y_rpm, linewidth=1.6, label=rotulo)
        ax2.step(t_s, u_pwm, where="post", linewidth=1.3, label=rotulo)

        m = calcular_metricas_degrau(t_s, r_rpm, y_rpm)
        linhas_md.append(
            f"| `{rotulo}` | {m['mp_pct']:.2f}% | {m['tp_s']:.3f} | {m['tr_s']:.3f} | "
            f"{m['t_acom2_s']:.3f} | {m['t_acom5_s']:.3f} | {m['ess_rpm']:+.2f} | {np.max(u_pwm):.1f}% |"
        )

    ax1.set_ylabel("Velocidade (RPM)")
    ax1.set_title("Comparação Experimental de Sintonias PID (ESP32 + PICDEM)")
    ax1.grid(True, linestyle="--", alpha=0.5)
    ax1.legend(loc="best", fontsize=9)

    ax2.set_xlabel("Tempo (s)")
    ax2.set_ylabel("Sinal de Controle u[k] (% PWM)")
    ax2.set_ylim(-5, 105)
    ax2.grid(True, linestyle="--", alpha=0.5)
    ax2.legend(loc="best", fontsize=9)

    fig.tight_layout()
    fig.savefig(DADOS_DIR / "comparacao_pid.png", dpi=150)
    return "\n".join(linhas_md), fig


def live_conectar(port: str) -> str:
    return LIVE.connect(port)


def live_desconectar() -> str:
    return LIVE.disconnect()


def live_aplicar(kp: float, ki: float, kd: float, ref_rpm: float) -> str:
    if not LIVE.is_connected:
        return "Conecte-se na porta serial primeiro."
    LIVE.send_command(f"g {kp:.6f} {ki:.6f} {kd:.6f}")
    time.sleep(0.05)
    LIVE.send_command(f"r {ref_rpm:.1f}")
    return f"Aplicado: r={ref_rpm:.0f} RPM | Kp={kp:.4f}, Ki={ki:.4f}, Kd={kd:.5f}"


def live_parar() -> str:
    if not LIVE.is_connected:
        return "Desconectado."
    LIVE.send_command("0")
    return "MOTOR PARADO (comando '0' enviado)."


def live_salvar_csv() -> str:
    snap = LIVE.get_snapshot()
    if not snap:
        return "Sem dados no buffer ao vivo para salvar."
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = DADOS_DIR / f"live_perturbacao_{timestamp}.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["k", "t_s", "r_rpm", "y_rpm", "u_pwm"])
        for idx, (t_rel, r, y, u) in enumerate(snap):
            writer.writerow([idx, f"{t_rel:.3f}", f"{r:.2f}", f"{y:.2f}", f"{u:.2f}"])
    return f"Janela ao vivo salva ({len(snap)} amostras) em `{csv_path.name}`."


def live_atualizar_plot():
    snap = LIVE.get_snapshot()
    if not LIVE.is_connected:
        return gr.skip(), gr.skip()
    if not snap:
        return "**Status:** Conectado — envie uma referência (> 0 RPM) para iniciar a telemetria.", gr.skip()

    arr = np.array(snap, dtype=float)
    t_s = arr[:, 0] - arr[0, 0]
    r_rpm, y_rpm, u_pwm = arr[:, 1], arr[:, 2], arr[:, 3]
    erro = r_rpm[-1] - y_rpm[-1]
    resumo = (
        f"**Ao vivo:** Referência = `{r_rpm[-1]:.0f} RPM` | "
        f"Medida = **`{y_rpm[-1]:.1f} RPM`** | "
        f"Erro = `{erro:+.1f} RPM` | "
        f"PWM = `{u_pwm[-1]:.1f}%`"
    )
    fig = plotar_ensaio_unico(t_s, r_rpm, y_rpm, u_pwm, "Telemetria em Tempo Real — ESP32 PID (Ts = 20 ms)")
    return resumo, fig


def build_ui() -> gr.Blocks:
    with gr.Blocks(title="Sistemas de Controle II - G4 | Painel PID ESP32") as demo:
        gr.Markdown(
            "# Sistemas de Controle II — Grupo G4 (Planta Física Real)\n"
            "Painel supervisório para o **Controlador PID Discreto em Tempo Real no ESP32** "
            "(`Ts = 20 ms`, `PPR = 2`, `PICDEM Mechatronics`)."
        )

        port_input = gr.Textbox(value="/dev/ttyUSB0", label="Porta Serial do ESP32", scale=1)

        with gr.Tabs():
            with gr.Tab("1. Ensaio Padronizado & Comparação"):
                with gr.Row():
                    preset_dd = gr.Dropdown(
                        choices=list(PRESETS.keys()),
                        value="PID Refinado (Recomendado)",
                        label="Preset de Sintonia Empírica",
                    )
                    label_in = gr.Textbox(value="pid_refinado", label="Rótulo do ensaio (arquivo CSV/PNG)")

                with gr.Row():
                    kp_in = gr.Number(value=0.0250, label="Kp (%PWM / RPM)", precision=5)
                    ki_in = gr.Number(value=0.4500, label="Ki (%PWM / (RPM·s))", precision=5)
                    kd_in = gr.Number(value=0.00030, label="Kd (%PWM·s / RPM)", precision=6)

                preset_dd.change(
                    fn=aplicar_preset,
                    inputs=[preset_dd],
                    outputs=[kp_in, ki_in, kd_in, label_in],
                )

                btn_run = gr.Button("Rodar Ensaio Padronizado (650 → 1100 → 750 → 0 RPM | 11 s)", variant="primary")
                status_out = gr.Textbox(label="Status do Ensaio", interactive=False)
                metrics_md = gr.Markdown()
                plot_single = gr.Plot(label="Resposta em Malha Fechada")

                gr.Markdown("---\n## Comparação de Ensaios Salvos (`python/dados/`)")
                saved_init = listar_csvs_pid()
                csv_selector = gr.CheckboxGroup(
                    choices=saved_init,
                    value=saved_init[:3],
                    label="Selecione os ensaios para sobrepor no mesmo gráfico",
                )
                with gr.Row():
                    btn_cmp = gr.Button("Gerar Gráfico Comparativo", variant="secondary")
                    btn_refresh = gr.Button("Atualizar Lista de CSVs")
                cmp_md = gr.Markdown()
                plot_cmp = gr.Plot(label="Comparação de Sintonias")

                btn_run.click(
                    fn=rodar_ensaio_padronizado,
                    inputs=[port_input, kp_in, ki_in, kd_in, label_in],
                    outputs=[status_out, metrics_md, plot_single, csv_selector],
                )
                btn_cmp.click(fn=comparar_ensaios, inputs=[csv_selector], outputs=[cmp_md, plot_cmp])
                btn_refresh.click(fn=lambda: gr.update(choices=listar_csvs_pid()), outputs=[csv_selector])

            with gr.Tab("2. Controle ao Vivo & Teste de Perturbação"):
                with gr.Row():
                    btn_conn = gr.Button("Conectar Serial", variant="primary")
                    btn_disc = gr.Button("Desconectar (Segurança)", variant="secondary")
                    btn_stop = gr.Button("PARAR MOTOR (0 RPM)", variant="stop")
                live_status = gr.Textbox(value="Desconectado", label="Status da Conexão", interactive=False)

                with gr.Row():
                    live_kp = gr.Number(value=0.0250, label="Kp", precision=5)
                    live_ki = gr.Number(value=0.4500, label="Ki", precision=5)
                    live_kd = gr.Number(value=0.00030, label="Kd", precision=6)
                live_ref = gr.Slider(minimum=0, maximum=1300, step=50, value=900, label="Referência r[k] (RPM)")

                with gr.Row():
                    btn_apply = gr.Button("Aplicar Ganhos + Referência", variant="primary")
                    btn_clear = gr.Button("Limpar Gráfico")
                    btn_save_live = gr.Button("Salvar Janela em CSV")

                live_kpi = gr.Markdown("**Status:** Desconectado.")
                live_plot = gr.Plot(label="Telemetria em Tempo Real")

                btn_conn.click(fn=live_conectar, inputs=[port_input], outputs=[live_status])
                btn_disc.click(fn=live_desconectar, outputs=[live_status])
                btn_apply.click(fn=live_aplicar, inputs=[live_kp, live_ki, live_kd, live_ref], outputs=[live_status])
                btn_stop.click(fn=live_parar, outputs=[live_status])
                btn_clear.click(fn=lambda: (LIVE.clear_buffer(), "Buffer limpo.")[1], outputs=[live_status])
                btn_save_live.click(fn=live_salvar_csv, outputs=[live_status])

                timer = gr.Timer(0.35)
                timer.tick(fn=live_atualizar_plot, outputs=[live_kpi, live_plot])

    return demo


if __name__ == "__main__":
    app = build_ui()
    app.launch(server_name="127.0.0.1", server_port=7860, inbrowser=False)
