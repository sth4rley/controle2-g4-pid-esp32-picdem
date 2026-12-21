#!/usr/bin/env python3
"""
Sistemas de Controle II - Grupo G4 (Modalidade A - Planta Fisica Real)
Etapa 4: Analise Teorica do Controlador Discreto D(z) com python-control==0.10.2.

Documenta:
  1. Ganhos da sintonia base (Ziegler-Nichols PI/PID) e do ajuste fino (PID Refinado)
     tanto na forma paralela (Kp, Ki, Kd) quanto na forma padrao ISA (Kp, Ti, Td),
     alem de T_s = 0.02 s e filtro derivativo tau_f = 0.04 s.
  2. Funcao de transferencia continua D(s) e discretizacao exata D(z) via Euler
     Backward (identica ao firmware do ESP32) comparada com Tustin (bilinear).
  3. Polos, zeros, equacao a diferencas explicita, Diagrama de Bode de D(s) vs D(z)
     e Mapa de Polos e Zeros de D(z).
  4. Validacao em malha fechada: simulacao discreta no python-control vs dados reais
     coletados na planta fisica (ESP32 + PICDEM Mechatronics).
"""

import csv
from pathlib import Path

import control as ct
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from ensaio_pid import calcular_metricas_degrau

DADOS_DIR = Path(__file__).resolve().parent / "dados"
FIGURAS_DIR = Path(__file__).resolve().parent / "figuras"
FIGURAS_DIR.mkdir(parents=True, exist_ok=True)

# Parametros globais do controlador no ESP32
T_S = 0.02        # Periodo de amostragem (20 ms = 50 Hz)
TAU_F = 0.04      # Constante de tempo do filtro derivativo (40 ms)
ALPHA_D = T_S / (TAU_F + T_S)  # 0.02 / 0.06 = 1/3

# Modelo FOPDT identificado na Etapa 3 (degrau 45% -> 75% PWM)
K_PLANTA = 23.011     # RPM / %PWM
L_PLANTA = 0.0247     # s (atraso aparente)
TAU_PLANTA = 0.0296   # s (constante de tempo)

# Sintonias documentadas: nome -> (Kp, Ki, Kd)
SINTONIAS = {
    "Ziegler-Nichols PI (Base)": (0.04677, 0.56720, 0.000000),
    "Ziegler-Nichols PID (Base)": (0.06236, 1.26040, 0.000771),
    "IMC / Lambda PI (Suave)": (0.01227, 0.41490, 0.000000),
    "PID Refinado (Final ESP32)": (0.02500, 0.45000, 0.000300),
}


def build_ds(kp: float, ki: float, kd: float, tau_f: float) -> ct.TransferFunction:
    """Constroi D(s) = Kp + Ki/s + Kd*s / (tau_f*s + 1)."""
    s = ct.tf("s")
    d_s = kp + ki / s
    if kd > 0.0:
        d_s = d_s + (kd * s) / (tau_f * s + 1.0)
    return ct.minreal(d_s, verbose=False)


def build_dz_backward_euler(kp: float, ki: float, kd: float, ts: float, tau_f: float) -> ct.TransferFunction:
    """
    Constroi D(z) exato correspondente a discretizacao Euler Backward do firmware ESP32:
      s <- (z - 1) / (T_s * z)
      I(z) = Ki * T_s * z / (z - 1)
      D_f(z) = Kd * ((z - 1) / (T_s * z)) / (1 + tau_f * (z - 1) / (T_s * z))
             = Kd * (z - 1) / ((tau_f + T_s)*z - tau_f)
    """
    z = ct.tf([1.0, 0.0], [1.0], ts)
    p_z = kp
    i_z = ki * ts * z / (z - 1.0)
    d_z = p_z + i_z
    if kd > 0.0:
        d_filt_z = kd * (z - 1.0) / ((tau_f + ts) * z - tau_f)
        d_z = d_z + d_filt_z
    return ct.minreal(d_z, verbose=False)


def main() -> None:
    print("==========================================================================")
    print(f" ANALISE TEORICA DE D(z) | python-control v{ct.__version__}")
    print("==========================================================================")
    print(f"Periodo de amostragem T_s = {T_S:.3f} s ({T_S*1000:.0f} ms, f_s = {1.0/T_S:.0f} Hz)")
    print(f"Filtro derivativo: tau_f = {TAU_F:.3f} s -> alpha_d = T_s/(tau_f+T_s) = {ALPHA_D:.4f}\n")

    print("--- Tabela de Ganhos: Forma Paralela (Kp, Ki, Kd) e Padrao ISA (Kp, Ti, Td) ---")
    print(f"{'Sintonia':30s} | {'Kp':>8s} | {'Ki':>8s} | {'Kd':>9s} || {'Ti (s)':>8s} | {'Td (s)':>8s} | {'N=Td/tf':>7s}")
    print("-" * 96)
    for nome, (kp, ki, kd) in SINTONIAS.items():
        ti = kp / ki if ki > 0 else float("inf")
        td = kd / kp if kp > 0 else 0.0
        n_filt = td / TAU_F if (kd > 0 and TAU_F > 0) else 0.0
        print(f"{nome:30s} | {kp:8.5f} | {ki:8.5f} | {kd:9.6f} || {ti:8.4f} | {td:8.4f} | {n_filt:7.3f}")

    # Analise detalhada do controlador final (PID Refinado)
    kp, ki, kd = SINTONIAS["PID Refinado (Final ESP32)"]
    d_s = build_ds(kp, ki, kd, TAU_F)
    d_z_be = build_dz_backward_euler(kp, ki, kd, T_S, TAU_F)
    d_z_tustin = ct.c2d(d_s, T_S, method="tustin")

    print("\n--- Funcao de Transferencia do PID Refinado (Final ESP32) ---")
    print("D(s) continuo:")
    print(d_s)
    print("\nD(z) discreto — Euler Backward (exato do firmware ESP32):")
    print(d_z_be)
    num_be = np.squeeze(d_z_be.num)
    den_be = np.squeeze(d_z_be.den)
    print(f"Coeficientes numerador   B(z): {np.round(num_be, 6)}")
    print(f"Coeficientes denominador A(z): {np.round(den_be, 6)}")
    print("Polos de D(z) [Backward Euler]:", np.round(ct.poles(d_z_be), 5))
    print("Zeros de D(z) [Backward Euler]:", np.round(ct.zeros(d_z_be), 5))

    print("\nD(z) discreto — Tustin (Bilinear, para comparacao):")
    print(d_z_tustin)
    print("Polos de D(z) [Tustin]:", np.round(ct.poles(d_z_tustin), 5))
    print("Zeros de D(z) [Tustin]:", np.round(ct.zeros(d_z_tustin), 5))

    # Equacao a diferencas explicita implementada no ESP32
    print("\n--- Equacoes a Diferencas Implementadas no ESP32 (T_s = 0.02 s) ---")
    print("  e[k]    = r[k] - y[k]")
    print(f"  P[k]    = {kp:.5f} * e[k]")
    print(f"  I[k]    = I[k-1] + {ki * T_S:.6f} * e[k]    (com anti-windup por clamping em [0, 100]%)")
    print(f"  d_f[k]  = {ALPHA_D:.4f} * (-(y[k] - y[k-1])/{T_S:.2f}) + {1.0 - ALPHA_D:.4f} * d_f[k-1]")
    print(f"  D[k]    = {kd:.6f} * d_f[k]")
    print("  u[k]    = sat_0^100( P[k] + I[k] + D[k] )")

    # 1. Grafico 1 (300 DPI): Mapa de Polos e Zeros de D(z) no plano-z
    fig_pz, ax_pz = plt.subplots(figsize=(6.2, 6.0))
    theta = np.linspace(0, 2 * np.pi, 300)
    ax_pz.plot(np.cos(theta), np.sin(theta), "k--", linewidth=1.1, alpha=0.65, label="Círculo unitário |z| = 1")
    poles_be = ct.poles(d_z_be)
    zeros_be = ct.zeros(d_z_be)
    ax_pz.scatter(np.real(poles_be), np.imag(poles_be), marker="x", s=120, color="tab:red", linewidths=2.3, label="Polos de D(z)")
    ax_pz.scatter(np.real(zeros_be), np.imag(zeros_be), marker="o", s=100, facecolors="none", edgecolors="tab:blue", linewidths=2.1, label="Zeros de D(z)")
    ax_pz.annotate("p₁ = 1,000", (1.0, 0.0), textcoords="offset points", xytext=(-10, 12), fontsize=9.5, color="tab:red")
    ax_pz.annotate("p₂ = 0,667", (float(np.real(poles_be[1])), 0.0), textcoords="offset points", xytext=(-45, 12), fontsize=9.5, color="tab:red")
    ax_pz.annotate(
        f"z₁,₂ = {np.real(zeros_be[0]):.3f} ± {abs(np.imag(zeros_be[0])):.3f}j",
        (float(np.real(zeros_be[0])), float(np.imag(zeros_be[0]))),
        textcoords="offset points",
        xytext=(-40, 14),
        fontsize=9.5,
        color="tab:blue",
    )
    ax_pz.axhline(0, color="gray", linewidth=0.7)
    ax_pz.axvline(0, color="gray", linewidth=0.7)
    ax_pz.set_aspect("equal", "box")
    ax_pz.set_xlim(-1.2, 1.25)
    ax_pz.set_ylim(-1.2, 1.2)
    ax_pz.set_xlabel("Re(z)")
    ax_pz.set_ylabel("Im(z)")
    ax_pz.set_title(f"Mapa de Polos e Zeros de D(z) — Euler Backward (T_s = {T_S:.2f} s)")
    ax_pz.grid(True, linestyle="--", alpha=0.45)
    ax_pz.legend(loc="lower left", fontsize=9)
    fig_pz.tight_layout()
    out_pz = FIGURAS_DIR / "02_dz_polos_zeros.png"
    fig_pz.savefig(out_pz, dpi=300)
    print(f"\n[OK] Mapa de Polos e Zeros (300 DPI) salvo em: {out_pz}")

    # 2. Grafico 2 (300 DPI): Diagrama de Bode de D(z) vs D(s)
    w = np.logspace(-1, np.log10(0.99 * np.pi / T_S), 300)
    mag_s, phase_s, _ = ct.frequency_response(d_s, w)
    mag_be, phase_be, _ = ct.frequency_response(d_z_be, w)
    mag_tu, phase_tu, _ = ct.frequency_response(d_z_tustin, w)

    fig_bode, (ax_mag, ax_ph) = plt.subplots(2, 1, sharex=True, figsize=(8.8, 6.0))
    ax_mag.semilogx(w, 20 * np.log10(np.abs(mag_s)), "k-", linewidth=1.8, label="D(s) contínuo")
    ax_mag.semilogx(w, 20 * np.log10(np.abs(mag_be)), "b--", linewidth=1.8, label="D(z) Euler Backward (ESP32)")
    ax_mag.semilogx(w, 20 * np.log10(np.abs(mag_tu)), "r:", linewidth=1.6, label="D(z) Tustin (comparação)")
    ax_mag.set_ylabel("Magnitude (dB)")
    ax_mag.set_title(f"Diagrama de Bode — D(s) vs D(z) (PID Refinado, T_s = {T_S:.2f} s, τ_f = {TAU_F:.2f} s)")
    ax_mag.grid(True, which="both", linestyle="--", alpha=0.45)
    ax_mag.legend(loc="best", fontsize=9)

    ax_ph.semilogx(w, np.degrees(phase_s), "k-", linewidth=1.8)
    ax_ph.semilogx(w, np.degrees(phase_be), "b--", linewidth=1.8)
    ax_ph.semilogx(w, np.degrees(phase_tu), "r:", linewidth=1.6)
    ax_ph.set_xlabel("Frequência ω (rad/s) — até ω_Nyquist = π/T_s ≈ 157 rad/s")
    ax_ph.set_ylabel("Fase (graus)")
    ax_ph.grid(True, which="both", linestyle="--", alpha=0.45)

    fig_bode.tight_layout()
    out_bode = FIGURAS_DIR / "03_dz_bode.png"
    fig_bode.savefig(out_bode, dpi=300)
    print(f"[OK] Diagrama de Bode (300 DPI) salvo em: {out_bode}")

    # 2. Validacao em malha fechada: Simulacao discreta (python-control) vs Planta Real (ESP32)
    csv_reais = sorted(DADOS_DIR.glob("pid_pid_refinado_*.csv"), key=lambda p: p.stat().st_mtime, reverse=True)
    if csv_reais:
        csv_real = csv_reais[0]
        rows = []
        with csv_real.open("r", encoding="utf-8") as f:
            for row in csv.DictReader(f):
                rows.append((float(row["t_s"]), float(row["r_rpm"]), float(row["y_rpm"]), float(row["u_pwm"])))
        arr = np.array(rows, dtype=float)
        t_real, r_real, y_real, u_real = arr[:, 0], arr[:, 1], arr[:, 2], arr[:, 3]

        # Planta discretizada por ZOH + 1 amostra de atraso (L = 24.7 ms ~ 1*T_s = 20 ms)
        s = ct.tf("s")
        g_no_delay = K_PLANTA / (TAU_PLANTA * s + 1.0)
        g_z = ct.c2d(g_no_delay, T_S, method="zoh") * ct.tf([1.0], [1.0, 0.0], T_S)

        # Malha fechada discreta T(z) = (D(z)*G(z)) / (1 + D(z)*G(z))
        # (Simulacao incremental em torno do ponto de operacao 650 RPM -> 1100 RPM)
        t_cl = ct.feedback(d_z_be * g_z, 1)
        print("\nPolos de Malha Fechada T(z) = D(z)G(z)/(1+D(z)G(z)):")
        cl_poles = ct.poles(t_cl)
        print("  Polos:", np.round(cl_poles, 4))
        print(f"  |p|_max = {np.max(np.abs(cl_poles)):.4f} (< 1.0 => Malha fechada ESTAVEL)")

        # Simula degrau de +450 RPM (650 -> 1100 RPM) em t = 3.5 s..7.5 s
        mask_step = (t_real >= 3.5) & (t_real < 7.5)
        t_seg = t_real[mask_step] - 3.5
        y_seg_real = y_real[mask_step]
        r_seg = r_real[mask_step]

        t_sim_out, y_sim_delta = ct.step_response(t_cl, T=t_seg)
        y_sim = 650.0 + 450.0 * y_sim_delta

        m_real = calcular_metricas_degrau(t_real, r_real, y_real)
        # Metricas da simulacao no mesmo formato
        y_max_s = float(np.max(y_sim))
        tp_s = float(t_sim_out[int(np.argmax(y_sim))])
        mp_s = max(0.0, 100.0 * (y_max_s - 1100.0) / 450.0)
        fora2 = np.where(np.abs(y_sim - 1100.0) > 0.02 * 450.0)[0]
        t_acom2_sim = float(t_sim_out[fora2[-1] + 1]) if (len(fora2) > 0 and fora2[-1] + 1 < len(t_sim_out)) else 0.0

        print("\n--- Comparacao Degrau 650 -> 1100 RPM: Simulacao D(z)G(z) vs Planta Real ---")
        print(f"  Simulacao (python-control): Mp={mp_s:.2f}%, T_p={tp_s:.3f}s, T_acom(±2%)={t_acom2_sim:.3f}s")
        print(f"  Planta Real (ESP32):        Mp={m_real['mp_pct']:.2f}%, T_p={m_real['tp_s']:.3f}s, T_acom(±2%)={m_real['t_acom2_s']:.3f}s, e_ss={m_real['ess_rpm']:+.2f} RPM")

        fig2, ax = plt.subplots(figsize=(9.5, 4.8))
        ax.step(t_seg, r_seg, where="post", color="black", linestyle="--", linewidth=1.3, label="Referência r[k] (1100 RPM)")
        ax.plot(t_seg, y_seg_real, color="tab:blue", linewidth=1.8, label=f"Planta Real ESP32 (Mp={m_real['mp_pct']:.1f}%, T_acom±2%={m_real['t_acom2_s']:.2f}s)")
        ax.plot(t_sim_out, y_sim, color="tab:red", linestyle="-.", linewidth=1.8, label=f"Simulação D(z)G(z) (Mp={mp_s:.1f}%, T_acom±2%={t_acom2_sim:.2f}s)")
        ax.axhspan(1100.0 - 9.0, 1100.0 + 9.0, color="green", alpha=0.12, label="Faixa ±2% (±9 RPM)")
        ax.set_xlim(0.0, 1.5)
        ax.set_ylim(600, 1200)
        ax.set_xlabel("Tempo após o degrau (s)")
        ax.set_ylabel("Velocidade (RPM)")
        ax.set_title(f"Validação em Malha Fechada (T_s = {T_S:.2f} s) — Simulação Discreta vs Planta Real")
        ax.grid(True, linestyle="--", alpha=0.5)
        ax.legend(loc="lower right", fontsize=9)
        fig2.tight_layout()

        out_val = FIGURAS_DIR / "04_validacao_sim_vs_real.png"
        fig2.savefig(out_val, dpi=300)
        print(f"[OK] Grafico de validacao (300 DPI) salvo em: {out_val}")


if __name__ == "__main__":
    main()
