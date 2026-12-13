"""IK ağı: l_tip pozu (9) → eklem açılarının sin ve cos'u (12).

Açıları doğrudan değil sin/cos olarak tahmin ediyoruz: 179° ile -179° sayı olarak uzak ama
gerçekte yan yana; sin/cos'ta bu sıçrama yok. Açıya dönüş atan2 ile.

Girdi ağa verilmeden önce normalize edilir: (X - x_mean) / x_std. x_mean ve x_std eğitim
verisinden hesaplanır ve model.pt içinde ağırlıklarla birlikte saklanır.
"""

import torch
from torch import nn


class IKNet(nn.Module):
    """Girdi: normalize edilmiş l_tip pozu (N, 9).  Çıktı: (N, 12) = [sin q1..q6, cos q1..q6]."""

    def __init__(self):
        super().__init__()
        self.layer1 = nn.Linear(9, 512)
        self.layer2 = nn.Linear(512, 512)
        self.layer3 = nn.Linear(512, 512)
        self.layer4 = nn.Linear(512, 512)
        self.output = nn.Linear(512, 12)

    def forward(self, x):
        x = torch.nn.functional.silu(self.layer1(x))
        x = torch.nn.functional.silu(self.layer2(x))
        x = torch.nn.functional.silu(self.layer3(x))
        x = torch.nn.functional.silu(self.layer4(x))
        return self.output(x)


def predict(model, X, x_mean, x_std):
    """Ham poz X (N, 9) → eklem açıları (N, 6), radyan."""
    out = model((X - x_mean) / x_std)
    return torch.atan2(out[:, :6], out[:, 6:])  # sin, cos → açı


def save_model(path, model, x_mean, x_std):
    torch.save({"weights": model.state_dict(), "x_mean": x_mean, "x_std": x_std}, path)


def load_model(path):
    data = torch.load(path, map_location="cpu")
    model = IKNet()
    model.load_state_dict(data["weights"])
    model.eval()
    return model, data["x_mean"], data["x_std"]
