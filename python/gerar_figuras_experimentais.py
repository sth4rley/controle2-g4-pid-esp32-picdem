#!/usr/bin/env python3
"""
Sistemas de Controle II - Grupo G4 (Modalidade A - Planta Fisica Real)
Etapa 5: Gera graficos experimentais finais em alta resolucao (300 DPI) em python/figuras/:
  - 05_resposta_sintonia_base.png
  - 06_resposta_ajuste_fino.png
  - 07_comparacao_base_vs_refinado.png
  - 08_perturbacao_antiwindup.png (quando houver CSV de perturbacao/saturacao)
"""

import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from ensaio_pid import calcular_metricas_degrau

DADOS_DIR = Path(__file__).resolve().parent / "dados"
FIGURAS_DIR = Path(__file__).resolve().parent / "figuras"
FIGURAS_DIR.mkdir(parents=True, exist_ok=True)


def carregar_csv(path: Path) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    rows = []
    with path.open("r", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            rows.append((float(row["t_s"]), float(row["r_rpm"]), float(row["y_rpm"]), float(row["u_pwm"])))
    arr = np.array(rows, dtype=float)
    return arr[:, 0], arr[:, 1], arr[:, 2], arr[:, 3]


def plotar_isolado(csv_path: Path, titulo_base: str, out_path: Path) -> dict:
    t_s, r_rpm, y_rpm, u_pwm = carregar_csv(csv_path)
    m = calcular_metricas_degrau(t_s, r_rpm, y_rpm)

    fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(10.0, 6.2))
    ax1.step(t_s, r_rpm, where="post", color="black", linestyle="--", linewidth=1.4, label="r[k] - Referência (RPM)")
    ax1.plot(t_s, y_rpm, color="tab:blue", linewidth=1.7, label="y[k] - Velocidade medida (RPM)")
    ax1.axhspan(1100.0 - 9.0, 1100.0 + 9.0, xmin=3.5 / 11.0, xmax=7.5 / 11.0, color="green", alpha=0.10, label="Faixa ±2% (±9 RPM)")
    ax1.set_ylabel("Velocidade (RPM)")
    ax1.set_title(
        f"{titulo_base} (T_s = 0,02 s)\n"
        f"Mp = {m['mp_pct']:.2f}% | T_p = {m['tp_s']:.3f} s | T_r = {m['tr_s']:.3f} s | "
        f"T_acom(±2%) = {m['t_acom2_s']:.3f} s | T_acom(±5%) = {m['t_acom5_s']:.3f} s | e_ss = {m['ess_rpm']:+.2f} RPM"
    )
    ax1.grid(True, linestyle="--", alpha=0.45)
    ax1.legend(loc="lower right", fontsize=9)

    ax2.step(t_s, u_pwm, where="post", color="tab:orange", linewidth=1.6, label="u[k] - PWM (%)")
    ax2.axhline(100.0, color="red", linestyle=":", linewidth=1.0, alpha=0.7, label="Saturação (0% / 100%)")
    ax2.axhline(0.0, color="red", linestyle=":", linewidth=1.0, alpha=0.7)
    ax2.set_xlabel("Tempo (s)")
    ax2.set_ylabel("Sinal de Controle u[k] (% PWM)")
    ax2.set_ylim(-5, 105)
    ax2.grid(True, linestyle="--", alpha=0.45)
    ax2.legend(loc="lower right", fontsize=9)

    fig.tight_layout()
    fig.savefig(out_path, dpi=300)
    plt.close(fig)
    print(f"[OK] {out_path.name}: Mp={m['mp_pct']:.2f}%, T_p={m['tp_s']:.3f}s, T_r={m['tr_s']:.3f}s, "
          f"T_acom(±2%)={m['t_acom2_s']:.3f}s, T_acom(±5%)={m['t_acom5_s']:.3f}s, e_ss={m['ess_rpm']:+.2f} RPM, "
          f"u_max={np.max(u_pwm):.1f}%, u_med={np.mean(u_pwm):.1f}%")
    return {**m, "u_max": float(np.max(u_pwm)), "u_med": float(np.mean(u_pwm)), "csv": csv_path.name}


def main() -> None:
    # Prioriza zn_pi (estavel) como sintonia base; caso contrario zn_pid ou pid_inicial
    base_candidates = (
        sorted(DADOS_DIR.glob("pid_zn_pi_*.csv"), key=lambda p: p.stat().st_mtime, reverse=True)
        + sorted(DADOS_DIR.glob("pid_zn_pid_*.csv"), key=lambda p: p.stat().st_mtime, reverse=True)
        + sorted(DADOS_DIR.glob("pid_pid_inicial_*.csv"), key=lambda p: p.stat().st_mtime, reverse=True)
    )
    ref_candidates = sorted(DADOS_DIR.glob("pid_pid_refinado_*.csv"), key=lambda p: p.stat().st_mtime, reverse=True)

    if not base_candidates or not ref_candidates:
        raise FileNotFoundError("CSVs de sintonia base/refinada nao encontrados em python/dados/.")

    csv_base = base_candidates[0]
    # Escolhe o melhor/mais limpo refinado (143202 tem Mp=1.89%, T_acom(±2%)=0.300s)
    csv_ref = DADOS_DIR / "pid_pid_refinado_20261221_143202.csv"
    if not csv_ref.exists():
        csv_ref = ref_candidates[0]

    label_base = "Sintonia Base (Ziegler-Nichols PI)" if "zn_pi" in csv_base.name else (
        "Sintonia Base (Ziegler-Nichols PID)" if "zn_pid" in csv_base.name else "Sintonia Inicial (pid_inicial)"
    )
    label_ref = "Ajuste Fino (PID Refinado)"

    print("==========================================================================")
    print(" GERACAO DE FIGURAS EXPERIMENTAIS FINAIS (300 DPI)")
    print("==========================================================================")
    m_base = plotar_isolado(csv_base, label_base, FIGURAS_DIR / "05_resposta_sintonia_base.png")
    m_ref = plotar_isolado(csv_ref, label_ref, FIGURAS_DIR / "06_resposta_ajuste_fino.png")

    # Grafico 07: Sobreposicao Base vs Refinado
    tb, rb, yb, ub = carregar_csv(csv_base)
    tr, rr, yr, ur = carregar_csv(csv_ref)

    fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(10.2, 6.4))
    ax1.step(tr, rr, where="post", color="black", linestyle="--", linewidth=1.4, label="r[k] - Referência (RPM)")
    ax1.plot(tb, yb, color="tab:red", alpha=0.85, linewidth=1.5, label=f"{label_base} (Mp={m_base['mp_pct']:.1f}%, T_acom±2%={m_base['t_acom2_s']:.2f}s)")
    ax1.plot(tr, yr, color="tab:blue", linewidth=1.8, label=f"{label_ref} (Mp={m_ref['mp_pct']:.1f}%, T_acom±2%={m_ref['t_acom2_s']:.2f}s)")
    ax1.set_ylabel("Velocidade (RPM)")
    ax1.set_title("Comparação Experimental em Malha Fechada — Sintonia Base vs. Ajuste Fino (T_s = 0,02 s)")
    ax1.grid(True, linestyle="--", alpha=0.45)
    ax1.legend(loc="lower right", fontsize=9)

    ax2.step(tb, ub, where="post", color="tab:red", alpha=0.8, linewidth=1.4, label=f"u[k] - {label_base}")
    ax2.step(tr, ur, where="post", color="tab:blue", linewidth=1.6, label=f"u[k] - {label_ref}")
    ax2.axhline(100.0, color="gray", linestyle=":", linewidth=1.0)
    ax2.set_xlabel("Tempo (s)")
    ax2.set_ylabel("Sinal de Controle u[k] (% PWM)")
    ax2.set_ylim(-5, 105)
    ax2.grid(True, linestyle="--", alpha=0.45)
    ax2.legend(loc="lower right", fontsize=9)

    fig.tight_layout()
    out_cmp = FIGURAS_DIR / "07_comparacao_base_vs_refinado.png"
    fig.savefig(out_cmp, dpi=300)
    plt.close(fig)
    print(f"[OK] {out_cmp.name} salvo com sucesso.")

    # Grafico 08: Perturbacao e Anti-Windup (se existir CSV)
    pert_candidates = sorted(DADOS_DIR.glob("live_perturbacao_*.csv"), key=lambda p: p.stat().st_mtime, reverse=True)
    if pert_candidates:
        csv_pert = pert_candidates[0]
        tp, rp, yp, up = carregar_csv(csv_pert)
        fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(10.2, 6.2))
        ax1.step(tp, rp, where="post", color="black", linestyle="--", linewidth=1.4, label="r[k] - Referência (RPM)")
        ax1.plot(tp, yp, color="tab:blue", linewidth=1.7, label="y[k] - Velocidade medida (RPM)")
        ax1.set_ylabel("Velocidade (RPM)")
        ax1.set_title("Teste de Rejeição a Perturbação de Carga e Atuação do Anti-Windup (T_s = 0,02 s)")
        ax1.grid(True, linestyle="--", alpha=0.45)
        ax1.legend(loc="best", fontsize=9)

        ax2.step(tp, up, where="post", color="tab:orange", linewidth=1.6, label="u[k] - PWM (%)")
        ax2.axhline(100.0, color="red", linestyle="--", linewidth=1.3, label="Limite de Saturação (100% PWM)")
        ax2.axhline(0.0, color="red", linestyle=":", linewidth=1.0, label="Limite Inferior (0% PWM)")
        ax2.set_xlabel("Tempo (s)")
        ax2.set_ylabel("Sinal de Controle u[k] (% PWM)")
        ax2.set_ylim(-5, 108)
        ax2.grid(True, linestyle="--", alpha=0.45)
        ax2.legend(loc="best", fontsize=9)

        fig.tight_layout()
        out_pert = FIGURAS_DIR / "08_perturbacao_antiwindup.png"
        fig.savefig(out_pert, dpi=300)
        plt.close(fig)
        print(f"[OK] {out_pert.name} salvo com sucesso (u_max = {np.max(up):.1f}%).")
    else:
        print("[INFO] Nenhum CSV live_perturbacao_*.csv encontrado ainda para gerar 08_perturbacao_antiwindup.png.")


if __name__ == "__main__":
    main()
