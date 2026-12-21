#!/usr/bin/env python3
"""
Sistemas de Controle II - Grupo G4 (Modalidade A - Planta Fisica Real)
Etapa 3: Analise do Ensaio Empirico Inicial em Malha Aberta (Curva de Reacao).

Carrega o CSV bruto coletado no ESP32 (degrau 45% -> 75% PWM, T_s = 0.025 s),
ajusta o modelo FOPDT G(s) = K * exp(-L*s) / (tau*s + 1), traca a reta tangente
no ponto de inclinacao maxima e calcula explicitamente as sintonias base
(Ziegler-Nichols PI/PID e IMC/Lambda) nas formas padrao (Kp, Ti, Td) e paralela
(Kp, Ki, Kd).
"""

import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.optimize import curve_fit
from scipy.signal import medfilt

DADOS_DIR = Path(__file__).resolve().parent / "dados"
FIGURAS_DIR = Path(__file__).resolve().parent / "figuras"
FIGURAS_DIR.mkdir(parents=True, exist_ok=True)
CSV_DEFAULT = DADOS_DIR / "degrau_s_20261221_140713.csv"


def main() -> None:
    if not CSV_DEFAULT.exists():
        raise FileNotFoundError(f"Arquivo nao encontrado: {CSV_DEFAULT}")

    rows = []
    with CSV_DEFAULT.open("r", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            rows.append((int(r["k"]), float(r["t_s"]), float(r["y_rpm"]), float(r["u_pwm"])))

    arr = np.array(rows, dtype=float)
    t_s = arr[:, 1]
    y_raw = arr[:, 2]
    u_pwm = arr[:, 3]

    # Filtro de mediana (kernel=5) remove picos isolados do ensaio inicial (antes do debounce de 8 ms)
    y_filt = medfilt(y_raw, kernel_size=5)

    t_step = 3.0
    y0 = float(np.mean(y_filt[(t_s >= 1.5) & (t_s < t_step)]))
    y1 = float(np.mean(y_filt[(t_s >= 4.0) & (t_s <= 7.0)]))
    du = 75.0 - 45.0

    mask = t_s >= t_step
    t_rel = t_s[mask] - t_step
    y_seg = y_filt[mask]

    def fopdt(ts: np.ndarray, dy_p: float, L: float, tau: float) -> np.ndarray:
        return y0 + dy_p * (1.0 - np.exp(-np.maximum(0.0, ts - L) / tau))

    popt, _ = curve_fit(
        fopdt,
        t_rel,
        y_seg,
        p0=[y1 - y0, 0.025, 0.035],
        bounds=([0.0, 0.001, 0.005], [3000.0, 0.5, 2.0]),
    )
    dy_fit, L, tau = [float(v) for v in popt]
    K = dy_fit / du
    y_pred = fopdt(t_rel, dy_fit, L, tau)

    rmse = float(np.sqrt(np.mean((y_seg - y_pred) ** 2)))
    r2 = float(1.0 - np.sum((y_seg - y_pred) ** 2) / np.sum((y_seg - np.mean(y_seg)) ** 2))

    # Sintonias empiricas base
    # 1. Ziegler-Nichols Curva de Reacao (PI)
    kp_zn_pi = 0.9 * tau / (K * L)
    ti_zn_pi = L / 0.3
    ki_zn_pi = kp_zn_pi / ti_zn_pi

    # 2. Ziegler-Nichols Curva de Reacao (PID)
    kp_zn_pid = 1.2 * tau / (K * L)
    ti_zn_pid = 2.0 * L
    td_zn_pid = 0.5 * L
    ki_zn_pid = kp_zn_pid / ti_zn_pid
    kd_zn_pid = kp_zn_pid * td_zn_pid

    # 3. IMC / Lambda PI (lambda = 0.08 s)
    lam = 0.08
    kp_imc = tau / (K * (lam + L))
    ti_imc = tau
    ki_imc = kp_imc / ti_imc

    print("====================================================================")
    print(" IDENTIFICACAO EMPIRICA EM MALHA ABERTA (CURVA DE REACAO)")
    print("====================================================================")
    print(f"Arquivo bruto: {CSV_DEFAULT.name} (T_s = 0.025 s, PPR = 2)")
    print(f"Degrau aplicado em t = {t_step:.2f} s: u = 45.0% -> 75.0% PWM (Delta_u = {du:.1f}%)")
    print(f"Regime inicial y0 (45% PWM):  {y0:.2f} RPM")
    print(f"Regime final   y1 (75% PWM):  {y1:.2f} RPM")
    print(f"Modelo FOPDT ajustado: G(s) = {K:.3f} * exp(-{L:.4f}s) / ({tau:.4f}s + 1)")
    print(f"  K   = {K:.3f} RPM/%PWM  (Delta_y = {dy_fit:.2f} RPM)")
    print(f"  L   = {L:.4f} s ({L*1000:.1f} ms)")
    print(f"  T   = {tau:.4f} s ({tau*1000:.1f} ms)  [constante de tempo tau]")
    print(f"  RMSE = {rmse:.2f} RPM | R^2 = {r2:.4f}")
    print("\n--- Sintonias Base (Forma Padrao e Forma Paralela) ---")
    print(f"Ziegler-Nichols PI : Kp={kp_zn_pi:.5f}, Ti={ti_zn_pi:.4f} s, Td=0.0000 s  | Ki={ki_zn_pi:.4f}, Kd=0.000000")
    print(f"Ziegler-Nichols PID: Kp={kp_zn_pid:.5f}, Ti={ti_zn_pid:.4f} s, Td={td_zn_pid:.4f} s | Ki={ki_zn_pid:.4f}, Kd={kd_zn_pid:.6f}")
    print(f"IMC/Lambda PI (0.08s): Kp={kp_imc:.5f}, Ti={ti_imc:.4f} s, Td=0.0000 s  | Ki={ki_imc:.4f}, Kd=0.000000")
    print("====================================================================")

    # Grafico limpo com zoom na transicao e reta tangente
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 6.8), gridspec_kw={"height_ratios": [2.2, 1.0]})

    # Painel superior: Curva completa + ajuste FOPDT
    ax1.plot(t_s, y_filt, color="tab:blue", linewidth=1.6, label="y[k] medido (mediana-5)")
    ax1.plot(t_s[mask], y_pred, color="tab:red", linestyle="--", linewidth=1.8, label=f"Modelo FOPDT (R² = {r2:.3f})")
    ax1.axhline(y0, color="gray", linestyle=":", linewidth=1.0, label=f"y0 = {y0:.1f} RPM (45% PWM)")
    ax1.axhline(y0 + dy_fit, color="green", linestyle=":", linewidth=1.0, label=f"y1 = {y0+dy_fit:.1f} RPM (75% PWM)")

    # Reta tangente no ponto de inclinacao maxima do FOPDT (t = t_step + L, inclinacao = dy_fit / tau)
    t_tang = np.linspace(t_step + L, t_step + L + tau, 50)
    y_tang = y0 + (dy_fit / tau) * (t_tang - (t_step + L))
    ax1.plot(t_tang, y_tang, color="purple", linewidth=2.0, label=f"Reta tangente (L={L*1000:.1f} ms, T={tau*1000:.1f} ms)")
    ax1.axvline(t_step, color="black", linestyle="-.", linewidth=0.9, alpha=0.7)
    ax1.axvline(t_step + L, color="purple", linestyle=":", linewidth=1.0, alpha=0.7)
    ax1.axvline(t_step + L + tau, color="purple", linestyle=":", linewidth=1.0, alpha=0.7)

    ax1.set_xlim(2.5, 4.5)
    ax1.set_ylim(350, 1250)
    ax1.set_ylabel("Velocidade y[k] (RPM)")
    ax1.set_title(
        f"Ensaio Empírico Inicial — Curva de Reação em Malha Aberta (Degrau 45% → 75% PWM, T_s = 0,025 s)\n"
        f"K = {K:.2f} RPM/%PWM | L = {L:.4f} s | T (τ) = {tau:.4f} s | R² = {r2:.3f}"
    )
    ax1.grid(True, linestyle="--", alpha=0.5)
    ax1.legend(loc="lower right", fontsize=9)

    # Painel inferior: Entrada u[k]
    ax2.step(t_s, u_pwm, where="post", color="tab:orange", linewidth=1.7, label="u[k] - PWM (%)")
    ax2.set_xlim(2.5, 4.5)
    ax2.set_ylim(35, 85)
    ax2.set_xlabel("Tempo (s)")
    ax2.set_ylabel("PWM (%)")
    ax2.grid(True, linestyle="--", alpha=0.5)
    ax2.legend(loc="lower right")

    fig.tight_layout()
    out_png = FIGURAS_DIR / "01_identificacao_curva_reacao.png"
    fig.savefig(out_png, dpi=300)
    print(f"[OK] Grafico 300 DPI salvo em: {out_png}")


if __name__ == "__main__":
    main()
