#!/usr/bin/env python3
"""
Sistemas de Controle II - Grupo G4 (Modalidade A - Planta Fisica Real)
Coleta e plotagem de curva de reacao em malha aberta (ESP32 -> CSV + PNG).

Uso:
  python/.venv/bin/python python/coleta_degrau.py --mode s
  python/.venv/bin/python python/coleta_degrau.py --mode d --port /dev/ttyUSB0
"""

import argparse
import csv
from datetime import datetime
from pathlib import Path
import time

import matplotlib.pyplot as plt
import numpy as np
import serial


def coletar_ensaio(port: str, baud: int, mode: str, ts_ms: int = 25) -> Path:
    dados_dir = Path(__file__).resolve().parent / "dados"
    dados_dir.mkdir(parents=True, exist_ok=True)

    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = dados_dir / f"degrau_{mode}_{timestamp}.csv"
    png_path = dados_dir / f"degrau_{mode}_{timestamp}.png"

    amostras = []

    print(f"[INFO] Abrindo {port} a {baud} baud...")
    with serial.Serial(port, baud, timeout=1.0) as ser:
        # Aguarda possivel reset automatico da placa ao abrir a porta
        time.sleep(1.5)
        ser.reset_input_buffer()

        print(f"[INFO] Enviando comando '{mode}' para iniciar o ensaio...")
        ser.write(mode.encode("ascii"))
        ser.flush()

        iniciado = False
        try:
            while True:
                raw = ser.readline()
                if not raw:
                    continue
                line = raw.decode("utf-8", errors="replace").strip()
                if not line:
                    continue

                if line.startswith("#START"):
                    print(f"[ESP32] {line}")
                    iniciado = True
                    continue
                if line.startswith("#END"):
                    print(f"[ESP32] {line}")
                    break
                if line.startswith("#ABORTED"):
                    print(f"[ESP32] {line}")
                    break
                if line.startswith("#") or line.startswith("k,"):
                    print(f"[ESP32] {line}")
                    continue

                if iniciado:
                    parts = line.split(",")
                    if len(parts) == 4:
                        try:
                            k = int(parts[0])
                            r = float(parts[1])
                            y = float(parts[2])
                            u = float(parts[3])
                            amostras.append((k, r, y, u))
                        except ValueError:
                            pass
        except KeyboardInterrupt:
            print("\n[WARN] Interrompido pelo usuario! Enviando '0' para parar o motor...")
            ser.write(b"0")
            ser.flush()
            time.sleep(0.2)

    if not amostras:
        raise RuntimeError("Nenhuma amostra valida foi coletada.")

    with csv_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["k", "t_s", "r", "y_rpm", "u_pwm"])
        for k, r, y, u in amostras:
            writer.writerow([k, f"{k * ts_ms / 1000.0:.3f}", f"{r:.2f}", f"{y:.2f}", f"{u:.2f}"])

    print(f"[OK] {len(amostras)} amostras salvas em: {csv_path}")

    arr = np.array(amostras, dtype=float)
    t_s = arr[:, 0] * (ts_ms / 1000.0)
    y_rpm = arr[:, 2]
    u_pwm = arr[:, 3]

    # Resumo rapido de regime permanente
    if mode == "s" and len(arr) >= 240:
        y0 = float(np.mean(y_rpm[80:115]))
        y1 = float(np.mean(y_rpm[220:275]))
        du = 75.0 - 45.0
        k_est = (y1 - y0) / du
        print(f"[RESUMO] Regime 45% PWM: {y0:.1f} RPM | Regime 75% PWM: {y1:.1f} RPM")
        print(f"[RESUMO] Ganho estatico K = {k_est:.2f} RPM/%PWM (Delta_y = {y1 - y0:.1f} RPM)")
    elif mode == "d" and len(arr) >= 160:
        y1 = float(np.mean(y_rpm[140:195]))
        print(f"[RESUMO] Regime 70% PWM: {y1:.1f} RPM")

    fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(9, 6))
    ax1.plot(t_s, y_rpm, color="tab:blue", linewidth=1.6, label="y[k] - Velocidade (RPM)")
    ax1.set_ylabel("Velocidade (RPM)")
    ax1.set_title(f"Curva de Reacao em Malha Aberta (modo '{mode}', Ts = {ts_ms} ms)")
    ax1.grid(True, linestyle="--", alpha=0.5)
    ax1.legend(loc="best")

    ax2.step(t_s, u_pwm, where="post", color="tab:orange", linewidth=1.6, label="u[k] - PWM (%)")
    ax2.set_xlabel("Tempo (s)")
    ax2.set_ylabel("PWM (%)")
    ax2.set_ylim(-5, 105)
    ax2.grid(True, linestyle="--", alpha=0.5)
    ax2.legend(loc="best")

    fig.tight_layout()
    fig.savefig(png_path, dpi=150)
    print(f"[OK] Grafico salvo em: {png_path}")
    plt.show()

    return csv_path


def main() -> None:
    parser = argparse.ArgumentParser(description="Coleta de curva de reacao em malha aberta (ESP32)")
    parser.add_argument("--port", default="/dev/ttyUSB0", help="Porta serial (padrao: /dev/ttyUSB0)")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate (padrao: 115200)")
    parser.add_argument(
        "--mode",
        choices=["s", "d"],
        default="s",
        help="'s' = degrau 45%%->75%% (fora da zona morta) | 'd' = degrau 0%%->70%%",
    )
    args = parser.parse_args()
    coletar_ensaio(args.port, args.baud, args.mode)


if __name__ == "__main__":
    main()
