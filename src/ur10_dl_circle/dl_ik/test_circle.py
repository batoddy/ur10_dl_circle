"""Eğitilmiş ağı çemberler üzerinde test eder (Gazebo'suz, sadece FK ile).

Her çember için: çember noktaları + teğet yönelim → ağ → eklem açıları → FK → hata.
Çember geometrisi sphere_trajectory.cpp'deki Circle::tipPose ile aynıdır.

Çalıştırma:  python test_circle.py
"""

import math
from pathlib import Path

import torch

from fk import fk_frames, pose_errors
from generate_data import GROUND_FRAMES
from model import load_model, predict

HERE = Path(__file__).parent
NUM_POINTS = 72

# (merkez x, merkez y, merkez z, yarıçap, eğim derece)
CIRCLES = [
    (0.6, 0.3, 0.6, 0.35, 45),  # ödevdeki komut (center_x verilmediği için 0.6)
    (0.0, 0.3, 0.6, 0.35, 45),  # PDF metnindeki merkez (x = 0)
    (0.6, 0.0, 0.5, 0.25, 0),
    (0.7, 0.2, 0.4, 0.30, 30),
    (0.5, -0.3, 0.7, 0.20, 90),
]


def cross(a, b):
    """Vektörel çarpım a × b (3 elemanlı listeler)."""
    return [a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0]]


def circle_targets(center, radius, tilt_deg):
    """Çember üzerindeki NUM_POINTS hedef poz (her biri 9 sayı) ve düzlemin normali."""
    tilt = math.radians(tilt_deg)
    normal = [0.0, -math.sin(tilt), math.cos(tilt)]  # u × v,  u = (1, 0, 0), v = (0, cos, sin)
    targets = []
    for k in range(NUM_POINTS):
        phi = 2 * math.pi * k / NUM_POINTS
        radial = [math.cos(phi), math.sin(phi) * math.cos(tilt), math.sin(phi) * math.sin(tilt)]
        position = [center[i] + radius * radial[i] for i in range(3)]
        y_axis = radial                    # merkezden dışarı
        z_axis = [-n for n in normal]      # düzlem normalinin tersi
        x_axis = cross(y_axis, z_axis)     # teğet
        targets.append(position + x_axis + y_axis)  # 3 + 3 + 3 = 9 sayı
    return torch.tensor(targets), normal


def main():
    model, x_mean, x_std = load_model(HERE / "model.pt")

    for cx, cy, cz, radius, tilt in CIRCLES:
        X, normal = circle_targets([cx, cy, cz], radius, tilt)
        with torch.no_grad():
            q = predict(model, X, x_mean, x_std)
            frames = fk_frames(q)

        # Uç hedef pozdan ne kadar uzakta
        pos_mm, rot_deg = pose_errors(frames["l_tip"], X)

        # Uç, kürenin yüzeyinden ve çemberin düzleminden ne kadar sapıyor
        tip = frames["l_tip"][:, :3, 3]
        offset = tip - torch.tensor([cx, cy, cz])
        sphere_mm = (offset.norm(dim=1) - radius).abs() * 1000
        plane_mm = (offset * torch.tensor(normal)).sum(dim=1).abs() * 1000  # nokta çarpım

        # Ardışık noktalar arası en büyük eklem değişimi (ani sıçrama var mı?)
        max_step = 0.0
        for k in range(NUM_POINTS):
            next_k = (k + 1) % NUM_POINTS  # son noktadan sonra ilk nokta (çember kapanıyor)
            for j in range(6):
                d = (q[next_k, j] - q[k, j]).item()
                d = math.atan2(math.sin(d), math.cos(d))  # 359° → -1° gibi sarmaları düzelt
                max_step = max(max_step, abs(d))

        # Robotun en alçak noktası (zemin kontrolü)
        lowest = float("inf")
        for name in GROUND_FRAMES:
            lowest = min(lowest, frames[name][:, 2, 3].min().item())

        print(f"Çember: merkez ({cx}, {cy}, {cz}), yarıçap {radius} m, eğim {tilt}°")
        print(f"  konum hatası:      ortalama {pos_mm.mean():.1f} mm, en büyük {pos_mm.max():.1f} mm")
        print(f"  küreden sapma:     en büyük {sphere_mm.max():.1f} mm")
        print(f"  düzlemden sapma:   en büyük {plane_mm.max():.1f} mm")
        print(f"  yönelim hatası:    en büyük {rot_deg.max():.2f}°")
        print(f"  eklem adımı:       en büyük {max_step:.3f} rad")
        print(f"  en alçak nokta:    {lowest:.2f} m")


if __name__ == "__main__":
    main()
