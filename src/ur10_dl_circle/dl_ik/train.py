"""IK ağını eğitir.

Girdi:  data/dataset.pt   (generate_data.py ile üretilir)
Çıktı:  model.pt          (doğrulamada en iyi sonucu veren model)
        train_log.csv     (her epoch'un kaybı ve doğrulama hataları, rapor/grafik için)

Kayıp = açı kaybı + FK_WEIGHT · FK kaybı
  açı kaybı: tahmin edilen sin/cos ile verideki doğru açıların sin/cos'u arasındaki fark
  FK kaybı:  tahmin edilen açılarla FK'dan çıkan poz ile hedef poz arasındaki fark
FK kaybı ilk FK_START_EPOCH epoch boyunca kapalı: başta sin/cos çıktıları anlamsızken
atan2'nin türevi çok büyüyüp eğitimi bozabiliyor.

Çalıştırma:  python train.py
"""

import time
from pathlib import Path

import torch

from fk import fk, pose_errors, pose_features
from model import IKNet, predict, save_model

HERE = Path(__file__).parent

EPOCHS = 100
BATCH = 4096
LR = 1e-3
FK_WEIGHT = 10.0
FK_START_EPOCH = 5
VAL_FRACTION = 0.05
SEED = 0


def main():
    torch.manual_seed(SEED)
    device = "cuda" if torch.cuda.is_available() else "cpu"
    print("Cihaz:", device)

    # Veri: karıştır, %5 doğrulama, kalanı eğitim
    data = torch.load(HERE / "data" / "dataset.pt")
    X = data["X"].to(device)
    Q = data["Q"].to(device)
    perm = torch.randperm(len(X), device=device)
    n_val = int(len(X) * VAL_FRACTION)
    X_val = X[perm[:n_val]]
    X_train = X[perm[n_val:]]
    Q_train = Q[perm[n_val:]]
    n_train = len(X_train)
    print("Eğitim:", n_train, " Doğrulama:", n_val)

    # Normalizasyon (sadece eğitim verisinden) ve hedef sin/cos
    x_mean = X_train.mean(dim=0)
    x_std = X_train.std(dim=0)
    X_train_norm = (X_train - x_mean) / x_std
    target_train = torch.cat([torch.sin(Q_train), torch.cos(Q_train)], dim=1)

    model = IKNet().to(device)
    optimizer = torch.optim.Adam(model.parameters(), lr=LR)
    # Öğrenme oranı eğitim boyunca kosinüs eğrisiyle LR'den 0'a iner
    scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, EPOCHS)

    log = open(HERE / "train_log.csv", "w")
    log.write("epoch,loss,val_pos_mean_mm,val_pos_p95_mm,val_rot_mean_deg,seconds\n")
    best = float("inf")

    for epoch in range(1, EPOCHS + 1):
        start_time = time.time()
        fk_weight = FK_WEIGHT if epoch > FK_START_EPOCH else 0.0

        # --- Eğitim ---
        model.train()
        total_loss = 0.0
        perm = torch.randperm(n_train, device=device)  # her epoch karıştır
        for start in range(0, n_train, BATCH):
            idx = perm[start:start + BATCH]
            out = model(X_train_norm[idx])  # (B, 12) sin/cos

            angle_loss = ((out - target_train[idx]) ** 2).mean()

            q_pred = torch.atan2(out[:, :6], out[:, 6:])  # sin/cos → açı
            pose_pred = pose_features(fk(q_pred))          # bu açılarla uç nereye gidiyor
            fk_loss = ((pose_pred - X_train[idx]) ** 2).mean()

            loss = angle_loss + fk_weight * fk_loss
            optimizer.zero_grad()
            loss.backward()
            optimizer.step()
            total_loss += loss.item() * len(idx)
        scheduler.step()

        # --- Doğrulama: uç hedeften ne kadar uzakta? ---
        model.eval()
        with torch.no_grad():
            q_val = predict(model, X_val, x_mean, x_std)
            pos_mm, rot_deg = pose_errors(fk(q_val), X_val)
        loss_mean = total_loss / n_train
        pos_mean = pos_mm.mean().item()
        pos_p95 = pos_mm.quantile(0.95).item()  # örneklerin %95'i bu hatanın altında
        rot_mean = rot_deg.mean().item()
        seconds = time.time() - start_time

        print(f"epoch {epoch:3d}  kayıp {loss_mean:.5f}  konum hatası ort {pos_mean:.1f} mm"
              f"  %95 {pos_p95:.1f} mm  yönelim ort {rot_mean:.2f}°  ({seconds:.1f} s)")
        log.write(f"{epoch},{loss_mean},{pos_mean},{pos_p95},{rot_mean},{seconds}\n")

        if pos_mean < best:
            best = pos_mean
            save_model(HERE / "model.pt", model, x_mean.cpu(), x_std.cpu())

    log.close()
    print(f"En iyi doğrulama konum hatası: {best:.1f} mm  →  model.pt, train_log.csv kaydedildi")


if __name__ == "__main__":
    main()
