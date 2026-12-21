#!/usr/bin/env python3
"""
Sistemas de Controle II - Grupo G4 (Modalidade A - Planta Fisica Real)
Script enxuto de telemetria em tempo real (pyserial + matplotlib) para gravacao
do video de demonstracao e teste de perturbacao de carga / saturacao / anti-windup.

IMPORTANTE:
  O controlador PID deterministico (T_s = 0.02 s) roda 100% no ESP32.
  Este script apenas envia referencia/ganhos e plota (k, r[k], y[k], u[k]) ao vivo.

Controles no teclado (com a janela do grafico em foco):
  1 -> r = 650 RPM
  2 -> r = 900 RPM
  3 -> r = 1100 RPM
  4 -> r = 1400 RPM (forca saturacao u[k] = 100% para evidenciar anti-windup!)
  0 -> PARAR motor (0 RPM)
  q -> Parar motor, salvar CSV + PNG (300 DPI) e sair

Uso:
  python/.venv/bin/python python/telemetria_tempo_real.py --ref 900
"""

import argparse
from collections import deque
import csv
from datetime import datetime
from pathlib import Path
import threading
import time

import matplotlib.animation as animation
import matplotlib.pyplot as plt
import numpy as np
import serial

DADOS_DIR = Path(__file__).resolve().parent / "dados"
FIGURAS_DIR = Path(__file__).resolve().parent / "figuras"
DADOS_DIR.mkdir(parents=True, exist_ok=True)
FIGURAS_DIR.mkdir(parents=True, exist_ok=True)


def main() -> None:
    parser = argparse.ArgumentParser(description="Telemetria em tempo real (pyserial + matplotlib)")
    parser.add_argument("--port", default="/dev/ttyUSB0", help="Porta serial (padrao: /dev/ttyUSB0)")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate (padrao: 115200)")
    parser.add_argument("--kp", type=float, default=0.0250, help="Kp (padrao: 0.0250)")
    parser.add_argument("--ki", type=float, default=0.4500, help="Ki (padrao: 0.4500)")
    parser.add_argument("--kd", type=float, default=0.0003, help="Kd (padrao: 0.0003)")
    parser.add_argument("--ref", type=float, default=900.0, help="Referencia inicial em RPM (padrao: 900)")
    parser.add_argument("--window", type=int, default=600, help="Janela visivel em amostras (padrao: 600 = 12 s)")
    args = parser.parse_args()

    lock = threading.Lock()
    vis_buf: deque[tuple[float, float, float, float]] = deque(maxlen=args.window)
    all_samples: list[tuple[int, float, float, float, float]] = []
    running = True
    t0 = time.monotonic()

    print(f"[INFO] Conectando em {args.port} ({args.baud} baud)...")
    ser = serial.Serial(args.port, args.baud, timeout=0.2)
    time.sleep(1.5)
    ser.reset_input_buffer()

    def send_cmd(cmd: str) -> None:
        ser.write((cmd + "\n").encode("ascii"))
        ser.flush()
        print(f"[TX] {cmd}")

    send_cmd(f"g {args.kp:.6f} {args.ki:.6f} {args.kd:.6f}")
    time.sleep(0.15)
    send_cmd(f"r {args.ref:.1f}")

    def reader_thread() -> None:
        nonlocal running
        while running:
            try:
                raw = ser.readline()
                if not raw:
                    continue
                line = raw.decode("utf-8", errors="replace").strip()
                if not line or line.startswith("#") or line.startswith("k,"):
                    continue
                parts = line.split(",")
                if len(parts) == 4:
                    k = int(parts[0])
                    r = float(parts[1])
                    y = float(parts[2])
                    u = float(parts[3])
                    t_rel = time.monotonic() - t0
                    with lock:
                        vis_buf.append((t_rel, r, y, u))
                        all_samples.append((k, t_rel, r, y, u))
            except Exception:
                if not running:
                    break

    th = threading.Thread(target=reader_thread, daemon=True)
    th.start()

    fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(10.0, 6.2))
    line_r, = ax1.plot([], [], "k--", linewidth=1.4, label="r[k] - Referência (RPM)")
    line_y, = ax1.plot([], [], color="tab:blue", linewidth=1.8, label="y[k] - Velocidade medida (RPM)")
    ax1.set_ylabel("Velocidade (RPM)")
    ax1.set_ylim(-50, 1550)
    ax1.grid(True, linestyle="--", alpha=0.45)
    ax1.legend(loc="upper left", fontsize=9)

    line_u, = ax2.plot([], [], color="tab:orange", linewidth=1.6, label="u[k] - PWM (%)")
    ax2.axhline(100.0, color="red", linestyle="--", linewidth=1.2, label="Saturação (100% PWM)")
    ax2.axhline(0.0, color="red", linestyle=":", linewidth=1.0, label="Saturação (0% PWM)")
    ax2.set_xlabel("Tempo (s)")
    ax2.set_ylabel("Sinal de Controle u[k] (% PWM)")
    ax2.set_ylim(-5, 108)
    ax2.grid(True, linestyle="--", alpha=0.45)
    ax2.legend(loc="upper left", fontsize=9)

    title_txt = ax1.set_title(
        "Telemetria em Tempo Real — ESP32 PID (T_s = 0,02 s) | Teclas: [1]650 [2]900 [3]1100 [4]1400 [0]Parar [q]Salvar+Sair"
    )

    def on_key(event) -> None:
        if event.key == "1":
            send_cmd("r 650")
        elif event.key == "2":
            send_cmd("r 900")
        elif event.key == "3":
            send_cmd("r 1100")
        elif event.key == "4":
            send_cmd("r 1400")
        elif event.key == "0":
            send_cmd("0")
        elif event.key == "q":
            plt.close(fig)

    fig.canvas.mpl_connect("key_press_event", on_key)

    def update(_frame):
        with lock:
            snap = list(vis_buf)
        if not snap:
            return line_r, line_y, line_u
        arr = np.array(snap, dtype=float)
        ts, rs, ys, us = arr[:, 0], arr[:, 1], arr[:, 2], arr[:, 3]
        line_r.set_data(ts, rs)
        line_y.set_data(ts, ys)
        line_u.set_data(ts, us)
        ax1.set_xlim(max(0.0, ts[-1] - 12.0), max(12.0, ts[-1] + 0.2))
        title_txt.set_text(
            f"ESP32 PID Tempo Real (T_s = 0,02 s) | r={rs[-1]:.0f} RPM | y={ys[-1]:.1f} RPM | u={us[-1]:.1f}% PWM\n"
            "Teclas: [1] 650  [2] 900  [3] 1100  [4] 1400 (saturação)  [0] Parar  [q] Salvar e sair"
        )
        return line_r, line_y, line_u

    _ani = animation.FuncAnimation(fig, update, interval=80, blit=False, cache_frame_data=False)
    fig.tight_layout()

    print("\n[PRONTO] Janela aberta! Teclas: 1=650, 2=900, 3=1100, 4=1400 RPM, 0=Parar, q=Salvar e sair.")
    try:
        plt.show()
    finally:
        running = False
        try:
            send_cmd("0")
            time.sleep(0.15)
            ser.close()
        except Exception:
            pass

    if all_samples:
        ts_str = datetime.now().strftime("%Y%m%d_%H%M%S")
        csv_path = DADOS_DIR / f"live_perturbacao_{ts_str}.csv"
        with csv_path.open("w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(["k", "t_s", "r_rpm", "y_rpm", "u_pwm"])
            for k, t_rel, r, y, u in all_samples:
                writer.writerow([k, f"{t_rel:.3f}", f"{r:.2f}", f"{y:.2f}", f"{u:.2f}"])
        print(f"[OK] {len(all_samples)} amostras salvas em: {csv_path}")

        arr = np.array(all_samples, dtype=float)
        t_s, r_rpm, y_rpm, u_pwm = arr[:, 1], arr[:, 2], arr[:, 3], arr[:, 4]
        fig_out, (a1, a2) = plt.subplots(2, 1, sharex=True, figsize=(10.2, 6.2))
        a1.step(t_s, r_rpm, where="post", color="black", linestyle="--", linewidth=1.4, label="r[k] - Referência (RPM)")
        a1.plot(t_s, y_rpm, color="tab:blue", linewidth=1.7, label="y[k] - Velocidade medida (RPM)")
        a1.set_ylabel("Velocidade (RPM)")
        a1.set_title("Teste de Rejeição a Perturbação de Carga e Atuação do Anti-Windup (T_s = 0,02 s)")
        a1.grid(True, linestyle="--", alpha=0.45)
        a1.legend(loc="best", fontsize=9)

        a2.step(t_s, u_pwm, where="post", color="tab:orange", linewidth=1.6, label="u[k] - PWM (%)")
        a2.axhline(100.0, color="red", linestyle="--", linewidth=1.3, label="Limite de Saturação (100% PWM)")
        a2.axhline(0.0, color="red", linestyle=":", linewidth=1.0, label="Limite Inferior (0% PWM)")
        a2.set_xlabel("Tempo (s)")
        a2.set_ylabel("Sinal de Controle u[k] (% PWM)")
        a2.set_ylim(-5, 108)
        a2.grid(True, linestyle="--", alpha=0.45)
        a2.legend(loc="best", fontsize=9)

        fig_out.tight_layout()
        png_path = FIGURAS_DIR / "08_perturbacao_antiwindup.png"
        fig_out.savefig(png_path, dpi=300)
        print(f"[OK] Grafico 300 DPI salvo em: {png_path} (u_max = {np.max(u_pwm):.1f}%)")


if __name__ == "__main__":
    main()
