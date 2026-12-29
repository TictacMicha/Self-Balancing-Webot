"""Script untuk membuat grafik respons PID dari file telemetry_pid.csv.

Cara pakai:
    1. Jalankan simulasi di Webots beberapa detik (uji gangguan dengan Alt + Klik Kiri
       atau dekatkan halangan ke sensor US-020).
    2. Pause/Stop simulasi agar file telemetry_pid.csv tersimpan penuh.
    3. Jalankan script ini:
           python controllers/my_controller/plot_telemetry.py
    4. Grafik tersimpan di controllers/my_controller/pid_response.png
"""

import csv
import os
import sys

try:
    import matplotlib.pyplot as plt
except ImportError:
    print("Error: matplotlib belum terpasang. Install dengan: pip install matplotlib")
    sys.exit(1)

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
CSV_PATH = os.path.join(BASE_DIR, "telemetry_pid.csv")
OUT_PATH = os.path.join(BASE_DIR, "pid_response.png")


def main():
    if not os.path.exists(CSV_PATH):
        print(f"File tidak ditemukan: {CSV_PATH}")
        print("Jalankan simulasi Webots terlebih dahulu untuk menghasilkan telemetry_pid.csv.")
        sys.exit(1)

    times = []
    pitches = []
    p_terms = []
    i_terms = []
    d_terms = []
    vel_cmds = []
    wheel_vels = []
    dists = []

    with open(CSV_PATH, mode="r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            times.append(float(row["time_s"]))
            pitches.append(float(row["pitch_deg"]))
            p_terms.append(float(row["P_term"]))
            i_terms.append(float(row["I_term"]))
            d_terms.append(float(row["D_term"]))
            vel_cmds.append(float(row["velocity_cmd_rad_s"]))
            wheel_vels.append(float(row["wheel_vel_rad_s"]))
            dists.append(float(row["us020_dist_m"]))

    if not times:
        print("File telemetry_pid.csv masih kosong. Jalankan simulasi lebih lama.")
        sys.exit(1)

    fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    fig.suptitle("Respons Kendali PID Robot Self-Balancing (Simulasi Webots)", fontsize=13, fontweight="bold")

    # 1. Sudut Pitch
    axes[0].plot(times, pitches, label="Pitch Aktual (deg)", color="#1f77b4", linewidth=1.6)
    axes[0].axhline(0.0, color="#d62728", linestyle="--", linewidth=1.0, label="Setpoint (0 deg)")
    axes[0].set_ylabel("Sudut Pitch (deg)")
    axes[0].grid(True, linestyle=":", alpha=0.6)
    axes[0].legend(loc="upper right")

    # 2. Komponen PID & Output Aktuator
    axes[1].plot(times, vel_cmds, label="Total Output Aktuator (rad/s)", color="#2ca02c", linewidth=1.6)
    axes[1].plot(times, p_terms, label="P Term", color="#ff7f0e", alpha=0.75, linewidth=1.0)
    axes[1].plot(times, i_terms, label="I Term", color="#9467bd", alpha=0.85, linewidth=1.0)
    axes[1].plot(times, d_terms, label="D Term", color="#8c564b", alpha=0.75, linewidth=1.0)
    axes[1].set_ylabel("Sinyal Kendali (rad/s)")
    axes[1].grid(True, linestyle=":", alpha=0.6)
    axes[1].legend(loc="upper right", ncol=2, fontsize=8.5)

    # 3. Kecepatan Roda & Sensor Ultrasonik US-020
    ax3_left = axes[2]
    ax3_right = ax3_left.twinx()

    l1 = ax3_left.plot(times, wheel_vels, label="Kecepatan Roda (rad/s)", color="#17becf", linewidth=1.4)
    l2 = ax3_right.plot(times, dists, label="Jarak US-020 (m)", color="#e377c2", linestyle="-.", linewidth=1.4)
    ax3_right.axhline(0.30, color="#d62728", linestyle=":", linewidth=1.0, label="Ambang Halangan (0.30 m)")

    ax3_left.set_xlabel("Waktu Simulasi (detik)")
    ax3_left.set_ylabel("Kecepatan Roda (rad/s)", color="#17becf")
    ax3_right.set_ylabel("Jarak US-020 (m)", color="#e377c2")
    ax3_left.grid(True, linestyle=":", alpha=0.6)

    lines = l1 + l2
    labels = [l.get_label() for l in lines]
    ax3_left.legend(lines, labels, loc="upper right", fontsize=8.5)

    plt.tight_layout()
    plt.savefig(OUT_PATH, dpi=200)
    print(f"Grafik berhasil disimpan ke: {OUT_PATH}")


if __name__ == "__main__":
    main()
