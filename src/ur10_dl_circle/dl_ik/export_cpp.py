"""model.pt içindeki ağırlıkları C++ başlık dosyasına yazar.

Çıktı: ur10_dl_circle/include/ur10_dl_circle/ik_weights.hpp
Her ağırlık, düz (satır satır) bir float dizisi olarak yazılır:
    LAYER1_W[512 * 9]  →  W[i][j] = LAYER1_W[i * 9 + j]
Modeli yeniden eğitince bu betiği tekrar çalıştırıp paketi yeniden derleyin.
"""
import os

import torch

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL_PATH = os.path.join(HERE, "model.pt")
OUT_PATH = os.path.join(HERE, "../include/ur10_dl_circle/ik_weights.hpp")

# model.pt'deki isim → C++'taki isim
NAMES = {
    "layer1.weight": "LAYER1_W", "layer1.bias": "LAYER1_B",
    "layer2.weight": "LAYER2_W", "layer2.bias": "LAYER2_B",
    "layer3.weight": "LAYER3_W", "layer3.bias": "LAYER3_B",
    "layer4.weight": "LAYER4_W", "layer4.bias": "LAYER4_B",
    "output.weight": "OUTPUT_W", "output.bias": "OUTPUT_B",
}


def write_array(f, name, tensor):
    values = tensor.flatten().tolist()
    shape = " x ".join(str(s) for s in tensor.shape)
    f.write(f"// {shape}\n")
    f.write(f"const float {name}[{len(values)}] = {{\n")
    for i in range(0, len(values), 8):  # satır başına 8 sayı
        f.write("  " + ", ".join(f"{v:.9g}" for v in values[i:i + 8]) + ",\n")
    f.write("};\n\n")


def main():
    data = torch.load(MODEL_PATH, map_location="cpu")

    with open(OUT_PATH, "w") as f:
        f.write("// OTOMATİK ÜRETİLDİ: dl_ik/export_cpp.py — elle değiştirmeyin.\n")
        f.write("// Eğitilmiş IK ağının (9 → 512 → 512 → 512 → 512 → 12, SiLU) ağırlıkları.\n")
        f.write("#pragma once\n\n")
        write_array(f, "X_MEAN", data["x_mean"])
        write_array(f, "X_STD", data["x_std"])
        for key, name in NAMES.items():
            write_array(f, name, data["weights"][key])

    print("yazıldı:", os.path.normpath(OUT_PATH))


if __name__ == "__main__":
    main()
