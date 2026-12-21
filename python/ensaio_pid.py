#!/usr/bin/env python3
"""
Sistemas de Controle II - Grupo G4 (Modalidade A - Planta Fisica Real)
Ensaio em malha fechada (PID discreto no ESP32), calculo de metricas e graficos.

Exemplos de uso:
  python/.venv/bin/python python/ensaio_pid.py --label imc_pi --kp 0.025 --ki 0.45 --kd 0.0
  python/.venv/bin/python python/ensaio_pid.py --label zn_pi --kp 0.0468 --ki 0.567 --kd 0.0
  python/.venv/bin/python python/ensaio_pid.py --label zn_pid --kp 0.0624 --ki 1.260 --kd 0.00077
"""

import argparse
import csv
from datetime import datetime
from pathlib import Path
import time

import matplotlib.pyplot as plt
import numpy as np
import serial


def calcular_metricas_degrau(t_s: np.ndarray, r: np.ndarray, y: np.ndarray, t_ini: float = 3.5, t_fim: float = 7.5) -> dict:
    """Calcula metricas de desempenho no degrau principal (650 -> 1100 RPM)."""
    pre = (t_s >= t_ini - 1.0) & (t_s < t_ini)
    pos = (t_s >= t_ini) & (t_s < t_fim)

    y0 = float(np.mean(y[pre])) if np.any(pre) else 650.0
    r_alvo = float(np.median(r[pos]))
    t_seg = t_s[pos] - t_ini
    y_seg = y[pos]

    delta_r = r_alvo - y0
    y_reg = float(np.mean(y_seg[t_seg >= (t_fim - t_ini) - 1.2]))
    ess_rpm = r_alvo - y_reg
    ess_pct = 100.0 * abs(ess_rpm) / abs(r_alvo) if r_alvo != 0 else 0.0

    # Sobressinal (Mp%) e Tempo de pico (T_p)
    idx_max = int(np.argmax(y_seg))
    y_max = float(y_seg[idx_max])
    tp_s = float(t_seg[idx_max])
    mp_pct = max(0.0, 100.0 * (y_max - r_alvo) / abs(delta_r)) if delta_r > 0 else 0.0

    # Tempo de subida (T_r, 10% -> 90%)
    y10 = y0 + 0.10 * delta_r
    y90 = y0 + 0.90 * delta_r
    idx10 = np.where(y_seg >= y10)[0]
    idx90 = np.where(y_seg >= y90)[0]
    tr_s = float(t_seg[idx90[0]] - t_seg[idx10[0]]) if (len(idx10) > 0 and len(idx90) > 0) else float("nan")

    # Tempo de acomodacao T_acom (+/- 2% e +/- 5% do degrau em torno da referencia)
    def settling_time(tol_frac: float) -> float:
        band = tol_frac * abs(delta_r)
        fora = np.where(np.abs(y_seg - r_alvo) > band)[0]
        if len(fora) == 0:
            return 0.0
        last_out = int(fora[-1])
        if last_out + 1 < len(t_seg):
            return float(t_seg[last_out + 1])
        return float("nan")

    t_acom5_s = settling_time(0.05)
    t_acom2_s = settling_time(0.02)

    return {
        "y0": y0,
        "r_alvo": r_alvo,
        "y_reg": y_reg,
        "y_max": y_max,
        "mp_pct": mp_pct,
        "tp_s": tp_s,
        "tr_s": tr_s,
        "t_acom5_s": t_acom5_s,
        "t_acom2_s": t_acom2_s,
        "ess_rpm": ess_rpm,
        "ess_pct": ess_pct,
    }


def executar_ensaio(port: str, baud: int, kp: float, ki: float, kd: float, label: str, ts_ms: int = 20) -> Path:
    dados_dir = Path(__file__).resolve().parent / "dados"
    dados_dir.mkdir(parents=True, exist_ok=True)

    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = dados_dir / f"pid_{label}_{timestamp}.csv"
    png_path = dados_dir / f"pid_{label}_{timestamp}.png"

    amostras = []

    print(f"[INFO] Abrindo {port} a {baud} baud...")
    with serial.Serial(port, baud, timeout=1.0) as ser:
        time.sleep(1.5)
        ser.reset_input_buffer()

        cmd_g = f"g {kp:.6f} {ki:.6f} {kd:.6f}\n"
        print(f"[INFO] Configurando ganhos: {cmd_g.strip()}")
        ser.write(cmd_g.encode("ascii"))
        ser.flush()
        time.sleep(0.2)

        # Le confirmacao de ganhos
        while ser.in_waiting:
            msg = ser.readline().decode("utf-8", errors="replace").strip()
            if msg:
                print(f"[ESP32] {msg}")

        print("[INFO] Iniciando ensaio automatico de malha fechada (11 s)...")
        ser.write(b"t\n")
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
                if line.startswith("#END") or line.startswith("#ABORTED"):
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
            print("\n[WARN] Interrompido! Enviando '0' para parar o motor...")
            ser.write(b"0\n")
            ser.flush()
            time.sleep(0.2)

    if not amostras:
        raise RuntimeError("Nenhuma amostra valida foi coletada.")

    with csv_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["k", "t_s", "r_rpm", "y_rpm", "u_pwm"])
        for k, r, y, u in amostras:
            writer.writerow([k, f"{k * ts_ms / 1000.0:.3f}", f"{r:.2f}", f"{y:.2f}", f"{u:.2f}"])

    arr = np.array(amostras, dtype=float)
    t_s = arr[:, 0] * (ts_ms / 1000.0)
    r_rpm = arr[:, 1]
    y_rpm = arr[:, 2]
    u_pwm = arr[:, 3]

    m = calcular_metricas_degrau(t_s, r_rpm, y_rpm)
    print("\n================ METRICAS (Degrau 650 -> 1100 RPM) ================")
    print(f"  Amostragem (T_s):         {ts_ms / 1000.0:.3f} s ({ts_ms} ms)")
    print(f"  Ganhos:                   Kp={kp:.5f}, Ki={ki:.5f}, Kd={kd:.6f}")
    print(f"  Sobressinal (Mp):         {m['mp_pct']:.2f}%  (pico = {m['y_max']:.1f} RPM)")
    print(f"  Tempo de pico (T_p):      {m['tp_s']:.3f} s ({m['tp_s']*1000:.1f} ms)")
    print(f"  Tempo de subida (T_r):    {m['tr_s']:.3f} s ({m['tr_s']*1000:.1f} ms)")
    print(f"  Acomodacao T_acom (+/-2%): {m['t_acom2_s']:.3f} s ({m['t_acom2_s']*1000:.1f} ms)")
    print(f"  Acomodacao T_acom (+/-5%): {m['t_acom5_s']:.3f} s ({m['t_acom5_s']*1000:.1f} ms)")
    print(f"  Erro em regime (e_ss):    {m['ess_rpm']:+.2f} RPM ({m['ess_pct']:.2f}%)")
    print(f"  Esforco u_max / u_med:    {np.max(u_pwm):.1f}% / {np.mean(u_pwm):.1f}%")
    print("===================================================================\n")
    print(f"[OK] CSV salvo em: {csv_path}")

    fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(10, 6.5))
    ax1.step(t_s, r_rpm, where="post", color="black", linestyle="--", linewidth=1.4, label="r[k] - Referencia (RPM)")
    ax1.plot(t_s, y_rpm, color="tab:blue", linewidth=1.7, label="y[k] - Velocidade medida (RPM)")
    ax1.set_ylabel("Velocidade (RPM)")
    ax1.set_title(
        f"Malha Fechada PID ({label}) | T_s={ts_ms/1000.0:.2f}s | Kp={kp:.4f}, Ki={ki:.4f}, Kd={kd:.5f}\n"
        f"Mp={m['mp_pct']:.1f}% | T_p={m['tp_s']:.2f}s | T_acom(±2%)={m['t_acom2_s']:.2f}s | e_ss={m['ess_rpm']:+.1f} RPM"
    )
    ax1.grid(True, linestyle="--", alpha=0.5)
    ax1.legend(loc="best")

    ax2.step(t_s, u_pwm, where="post", color="tab:orange", linewidth=1.5, label="u[k] - PWM (%)")
    ax2.set_xlabel("Tempo (s)")
    ax2.set_ylabel("Sinal de Controle u[k] (% PWM)")
    ax2.set_ylim(-5, 105)
    ax2.grid(True, linestyle="--", alpha=0.5)
    ax2.legend(loc="best")

    fig.tight_layout()
    fig.savefig(png_path, dpi=150)
    print(f"[OK] Grafico salvo em: {png_path}")
    plt.show()

    return csv_path


def main() -> None:
    parser = argparse.ArgumentParser(description="Ensaio em malha fechada PID no ESP32")
    parser.add_argument("--port", default="/dev/ttyUSB0", help="Porta serial (padrao: /dev/ttyUSB0)")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate (padrao: 115200)")
    parser.add_argument("--kp", type=float, default=0.0250, help="Ganho proporcional Kp")
    parser.add_argument("--ki", type=float, default=0.4500, help="Ganho integral Ki (1/s)")
    parser.add_argument("--kd", type=float, default=0.0003, help="Ganho derivativo Kd (s)")
    parser.add_argument("--label", default="pid_inicial", help="Rotulo do ensaio para os arquivos CSV/PNG")
    args = parser.parse_args()
    executar_ensaio(args.port, args.baud, args.kp, args.ki, args.kd, args.label)


if __name__ == "__main__":
    main()
