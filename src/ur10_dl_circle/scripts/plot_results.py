#!/usr/bin/env python3
"""result/ klasöründeki ölçümlerden rapor tablosunu ve grafikleri üretir.

Okur : olcumler.csv (measure_circle.py'nin özet satırları) ve *_iz.csv (tur boyunca uç konumları)
Yazar: sonuclar.md (tablo), ozet.png (tüm çemberler), cember_<n>.png (her çember için iz + hata)
Aynı çember ve etiket birden fazla ölçülmüşse en son ölçüm kullanılır.

Kullanım: python3 plot_results.py [result klasörü]  (varsayılan: paketin result/ klasörü)
"""
import csv
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

RESULTS = os.path.expanduser(sys.argv[1]) if len(sys.argv) > 1 else os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "..", "result")

# Renkler: etiket başına sabit (dl = mavi, moveit = turuncu), yazılar ve eksenler gri tonlarda
COLORS = {"dl": "#257de0", "moveit": "#f47230"}
NAMES = {"dl": "Derin öğrenme ağı", "moveit": "MoveIt (referans)"}
TARGET = "#666666"
INK, INK2, GRID, AXIS = "#191919", "#666666", "#e7e7e7", "#c2c2c2"

plt.rcParams.update({
    "font.size": 10, "text.color": INK, "axes.labelcolor": INK2, "axes.edgecolor": AXIS,
    "xtick.color": INK2, "ytick.color": INK2, "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.8,
    "axes.spines.top": False, "axes.spines.right": False, "legend.frameon": False,
})


def circle_key(row):
    return tuple(float(row[k]) for k in ("center_x", "center_y", "center_z", "radius", "tilt_deg"))


def trace_file(label, key):
    cx, cy, cz, r, t = key
    return os.path.join(RESULTS, f"{label}_c{cx:g}_{cy:g}_{cz:g}_r{r:g}_t{t:g}_iz.csv")


def read_trace(path):
    if not os.path.exists(path):
        return []
    with open(path) as f:
        return [{k: float(v) for k, v in row.items()} for row in csv.DictReader(f)]


def main():
    with open(os.path.join(RESULTS, "olcumler.csv")) as f:
        rows = list(csv.DictReader(f))

    # Her (çember, etiket) için en son ölçüm; çemberler ilk ölçüldükleri sırayla numaralanır
    latest, circles = {}, []
    for row in rows:
        key = circle_key(row)
        latest[(key, row["etiket"])] = row
        if key not in circles:
            circles.append(key)
    labels = [lab for lab in ("dl", "moveit") if any((c, lab) in latest for c in circles)]

    # --- Tablo (markdown) ---
    lines = ["| # | Merkez (x, y, z) m | r (m) | Eğim | Yöntem | Durum | Ort. uzaklık (mm) | En büyük (mm) "
             "| Düzlemden en büyük (mm) | Yarıçaptan en büyük (mm) | Eklem takip hatası (°) |",
             "|---|---|---|---|---|---|---|---|---|---|---|"]
    for i, key in enumerate(circles, 1):
        for lab in labels:
            row = latest.get((key, lab))
            if row is None:
                continue
            done = row["durum"] == "tamam"
            nums = [row[k] if done else "–" for k in ("ort_uzaklik_mm", "max_uzaklik_mm", "max_duzlem_mm", "max_yaricap_mm")]
            lines.append(f"| C{i} | ({key[0]:g}, {key[1]:g}, {key[2]:g}) | {key[3]:g} | {key[4]:g}° | {NAMES[lab]} "
                         f"| {'tamamlandı' if done else 'tamamlanamadı'} | " + " | ".join(nums)
                         + f" | {row['max_takip_hatasi_deg'] if done else '–'} |")
    with open(os.path.join(RESULTS, "sonuclar.md"), "w") as f:
        f.write("# Farklı çemberlerde test sonuçları\n\n"
                "Uzaklık: Gazebo'da tur boyunca /tf'ten okunan l_tip konumunun hedef çembere uzaklığı.\n\n"
                + "\n".join(lines) + "\n")

    # --- Özet grafik: her çember için ortalama ve en büyük uzaklık (iki ayrı panel, aynı birim) ---
    fig, axes = plt.subplots(1, 2, figsize=(11, 4), sharey=False)
    width = 0.8 / len(labels)
    for ax, column, title in ((axes[0], "ort_uzaklik_mm", "Ortalama uzaklık"),
                              (axes[1], "max_uzaklik_mm", "En büyük uzaklık")):
        for j, lab in enumerate(labels):
            xs, ys = [], []
            for i, key in enumerate(circles):
                row = latest.get((key, lab))
                if row is not None and row["durum"] == "tamam":
                    xs.append(i + (j - (len(labels) - 1) / 2) * width)
                    ys.append(float(row[column]))
            ax.bar(xs, ys, width=width * 0.9, color=COLORS[lab], label=NAMES[lab], zorder=3)
        for i, key in enumerate(circles):   # tamamlanamayanları işaretle
            for lab in labels:
                row = latest.get((key, lab))
                if row is not None and row["durum"] != "tamam":
                    ax.annotate("tamamlanamadı", (i, 0), xytext=(0, 4), textcoords="offset points",
                                rotation=90, ha="center", va="bottom", color=INK2, fontsize=8)
                    break
        ax.set_xticks(range(len(circles)), [f"C{i}" for i in range(1, len(circles) + 1)])
        ax.set_ylabel("mm")
        ax.set_title(title, loc="left", color=INK)
        ax.grid(axis="x", visible=False)
    axes[0].legend(loc="upper left")
    fig.suptitle("Uç ile hedef çember arasındaki uzaklık (Gazebo, /tf)", x=0.01, ha="left", color=INK)
    fig.tight_layout()
    fig.savefig(os.path.join(RESULTS, "ozet.png"), dpi=300)
    plt.close(fig)

    # --- Her çember: solda 3B iz, sağda tur boyunca hata ---
    for i, key in enumerate(circles, 1):
        cx, cy, cz, r, tilt = key
        t = math.radians(tilt)
        phis = [2 * math.pi * k / 200 for k in range(201)]
        target = [[cx + r * math.cos(p), cy + r * math.sin(p) * math.cos(t), cz + r * math.sin(p) * math.sin(t)]
                  for p in phis]

        fig = plt.figure(figsize=(11, 4.2))
        ax3 = fig.add_subplot(1, 2, 1, projection="3d")
        ax3.plot(*zip(*target), color=TARGET, linewidth=2, linestyle="--", label="Hedef çember")
        ax2 = fig.add_subplot(1, 2, 2)
        for lab in labels:
            trace = read_trace(trace_file(lab, key))
            row = latest.get((key, lab))
            if not trace or row is None or row["durum"] != "tamam":
                continue
            ax3.plot([p["x"] for p in trace], [p["y"] for p in trace], [p["z"] for p in trace],
                     color=COLORS[lab], linewidth=1.5, label=NAMES[lab])
            trace = sorted(trace, key=lambda p: p["phi_deg"])
            ax2.plot([p["phi_deg"] for p in trace], [p["uzaklik_mm"] for p in trace],
                     color=COLORS[lab], linewidth=2, label=NAMES[lab])
        # Üç eksen aynı ölçekte: çemberin merkezinde, yarıçaptan biraz geniş bir küp
        half = r * 1.15
        ax3.set_xlim(cx - half, cx + half)
        ax3.set_ylim(cy - half, cy + half)
        ax3.set_zlim(cz - half, cz + half)
        ax3.set_box_aspect((1, 1, 1))
        ax3.set_xlabel("x (m)")
        ax3.set_ylabel("y (m)")
        ax3.set_zlabel("z (m)")
        ax3.set_title("Ucun yolu", loc="left", color=INK)
        ax3.legend(loc="upper left", fontsize=8)
        ax2.set_xlim(0, 360)
        ax2.set_xticks(range(0, 361, 60))
        ax2.set_ylim(bottom=0)
        ax2.set_xlabel("Çember üzerindeki açı φ (°)")
        ax2.set_ylabel("Çembere uzaklık (mm)")
        ax2.set_title("Tur boyunca hata", loc="left", color=INK)
        if ax2.lines:
            ax2.legend(loc="upper right")
        else:
            ax2.text(180, 0.5, "Tur tamamlanamadı", ha="center", color=INK2, transform=ax2.get_xaxis_transform())
        fig.suptitle(f"C{i}: merkez ({cx:g}, {cy:g}, {cz:g}) m, r = {r:g} m, eğim = {tilt:g}°",
                     x=0.01, ha="left", color=INK)
        fig.tight_layout()
        fig.savefig(os.path.join(RESULTS, f"cember_{i}.png"), dpi=300)
        plt.close(fig)

    print(f"Yazıldı: {RESULTS}/sonuclar.md, ozet.png, cember_1..{len(circles)}.png")


if __name__ == "__main__":
    main()
