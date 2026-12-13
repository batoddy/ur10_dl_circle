"""Eğitim verisi üretir: rastgele eklem açıları → FK → (l_tip pozu, açılar).

Çıktı: data/dataset.pt  →  {"X": (N, 9) float32, "Q": (N, 6) float32}
  X: l_tip konumu (3) + R'nin 1. sütunu (3) + R'nin 2. sütunu (3)
  Q: eklem açıları (radyan): shoulder_pan, shoulder_lift, elbow, wrist_1, wrist_2, wrist_3

Çalıştırma:  python generate_data.py
"""

import math
from pathlib import Path

import torch

from fk import fk_frames, pose_features

N_SAMPLES = 3_000_000  # filtrelemeden önce
CHUNK = 100_000        # bellek şişmesin diye parça parça
SEED = 0

MARGIN = 0.15     # tekilliklerden uzak durma payı (rad)
MIN_Z = 0.05      # zemin filtresi (m)
MIN_REACH = 0.15  # omuz tekilliğinden uzak durma payı (m)

# Tek duruş tipi: dirsek q3 > 0, bilek q5 < 0, diğerleri tek tur
PI = math.pi
Q_LOW = torch.tensor([-PI, -PI, MARGIN, -PI, -PI + MARGIN, -PI], dtype=torch.float64)
Q_HIGH = torch.tensor([PI, PI, PI - MARGIN, PI, -MARGIN, PI], dtype=torch.float64)

# Zeminin üstünde olması gereken çerçeveler
GROUND_FRAMES = ["forearm_link", "wrist_1_link", "wrist_2_link", "wrist_3_link", "l_tip"]


def filters(q, frames):
    """Her örnek için iki sonuç: (zeminin üstünde mi, tüm filtrelerden geçti mi)."""
    above_ground = torch.ones(len(q), dtype=torch.bool, device=q.device)
    for name in GROUND_FRAMES:
        z = frames[name][:, 2, 3]
        above_ground = above_ground & (z > MIN_Z)

    # Omuz dalı: bileğin (wrist_2) omzun baktığı yöndeki yatay uzaklığı u.
    # u < 0: kol öne uzanıyor. |u| küçükse bilek taban ekseninin üstünde (omuz tekilliği).
    wrist_x = frames["wrist_2_link"][:, 0, 3]
    wrist_y = frames["wrist_2_link"][:, 1, 3]
    u = -(torch.cos(q[:, 0]) * wrist_x + torch.sin(q[:, 0]) * wrist_y)
    shoulder_ok = u < -MIN_REACH

    return above_ground, above_ground & shoulder_ok


def main():
    torch.manual_seed(SEED)  # her çalıştırmada aynı veri
    device = "cuda" if torch.cuda.is_available() else "cpu"

    # Hocanın hazır duruşu bu veri dağılımının içinde mi?
    ready = torch.tensor([[0, -1.5708, 1.5708, -1.5708, -1.5708, 0]], dtype=torch.float64)
    ready_ok = bool(filters(ready, fk_frames(ready))[1])
    print("Hazır duruş filtrelerden geçiyor mu:", ready_ok)

    X_parts, Q_parts = [], []
    n_above_ground = 0
    for _ in range(N_SAMPLES // CHUNK):
        # Her eklem için [alt, üst] aralığında eşit dağılımlı rastgele açı
        q = Q_LOW + (Q_HIGH - Q_LOW) * torch.rand(CHUNK, 6, dtype=torch.float64)
        q = q.to(device)

        frames = fk_frames(q)
        above_ground, keep = filters(q, frames)
        n_above_ground += int(above_ground.sum())

        X_parts.append(pose_features(frames["l_tip"][keep]).float().cpu())
        Q_parts.append(q[keep].float().cpu())
    X = torch.cat(X_parts)
    Q = torch.cat(Q_parts)

    print("Üretilen:                ", N_SAMPLES)
    print("Zemin filtresinden geçen:", n_above_ground)
    print("Omuz filtresinden geçen: ", len(X), "(kaydedilen)")
    for i, axis in enumerate(["x", "y", "z"]):
        print("  l_tip", axis, "aralığı:", round(X[:, i].min().item(), 2), "...", round(X[:, i].max().item(), 2), "m")

    out = Path(__file__).parent / "data" / "dataset.pt"
    out.parent.mkdir(exist_ok=True)
    torch.save({"X": X, "Q": Q}, out)
    print(out, "kaydedildi")


if __name__ == "__main__":
    main()
