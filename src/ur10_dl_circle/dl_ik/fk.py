"""UR10 + L ataşmanı için ileri kinematik (FK), PyTorch ile.

Dönüşümler URDF (/robot_description) ile aynıdır, matrisler: odev_2/fk_transformlar.txt
Toplu çalışır: q'nun şekli (N, 6), sonuç (N, 4, 4). torch ile yazıldığı için türevlenebilir.
"A @ B" Python'da matris çarpımıdır.

Eklem sırası: shoulder_pan, shoulder_lift, elbow, wrist_1, wrist_2, wrist_3

Test:  python fk.py
"""

import math

import torch

# Sabitler (metre)
D1 = 0.1273
A2 = -0.612
A3 = -0.5723
D4 = 0.163941
D5 = 0.1157
D6 = 0.0922
L_TIP = (0.0, 0.15, 0.18)
PI = math.pi


def origin(xyz=(0, 0, 0), rpy=(0, 0, 0)):
    """URDF <origin> etiketi → sabit 4x4 matris: Trans(xyz) · Rz(yaw) · Ry(pitch) · Rx(roll)."""
    r, p, y = rpy
    rx = torch.tensor([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    ry = torch.tensor([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    rz = torch.tensor([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    T = torch.eye(4, dtype=torch.float64)
    T[:3, :3] = rz @ ry @ rx
    T[:3, 3] = torch.tensor(xyz, dtype=torch.float64)
    return T


def rot_z(q):
    """Eklemin dönmesi Rz(q). q: (N,) → (N, 4, 4)."""
    T = torch.zeros(len(q), 4, 4, dtype=q.dtype, device=q.device)
    T[:, 0, 0] = torch.cos(q)
    T[:, 0, 1] = -torch.sin(q)
    T[:, 1, 0] = torch.sin(q)
    T[:, 1, 1] = torch.cos(q)
    T[:, 2, 2] = 1
    T[:, 3, 3] = 1
    return T


# base_link → base_link_inertia
T_BASE = origin(rpy=(0, 0, PI))

# Her eklemin sabit kısmı (URDF <origin>), ardından Rz(q) gelir
JOINTS = [
    ("shoulder_link", origin(xyz=(0, 0, D1))),                       # T01
    ("upper_arm_link", origin(rpy=(PI / 2, 0, 0))),                  # T12
    ("forearm_link", origin(xyz=(A2, 0, 0))),                        # T23
    ("wrist_1_link", origin(xyz=(A3, 0, D4))),                       # T34
    ("wrist_2_link", origin(xyz=(0, -D5, 0), rpy=(PI / 2, 0, 0))),   # T45
    ("wrist_3_link", origin(xyz=(0, D6, 0), rpy=(PI / 2, PI, PI))),  # T56
]

# wrist_3_link → flange → tool0 (dönmeler birbirini götürür, birim matris)
T_WRIST3_TOOL0 = origin(rpy=(0, -PI / 2, -PI / 2)) @ origin(rpy=(PI / 2, 0, PI / 2))
# tool0 → l_attachment (birim) → l_tip
T_TOOL0_TIP = origin(xyz=L_TIP)


def fk_frames(q):
    """Her çerçevenin world'e göre dönüşümü (göreli matrislerin sırayla çarpımı).

    q: (N, 6) → {çerçeve adı: (N, 4, 4)}
    """
    # Sabit matrisler q ile aynı sayı tipine (float32/float64) ve cihaza (CPU/GPU) taşınır
    dtype, device = q.dtype, q.device
    T = T_BASE.to(dtype=dtype, device=device)
    frames = {}
    for i, (name, T_origin) in enumerate(JOINTS):
        T = T @ T_origin.to(dtype=dtype, device=device) @ rot_z(q[:, i])
        frames[name] = T
    frames["tool0"] = T @ T_WRIST3_TOOL0.to(dtype=dtype, device=device)
    frames["l_tip"] = frames["tool0"] @ T_TOOL0_TIP.to(dtype=dtype, device=device)
    return frames


def fk(q):
    """world → l_tip, (N, 4, 4). Konum: T[:, :3, 3], yönelim: T[:, :3, :3]."""
    return fk_frames(q)["l_tip"]


def pose_features(T):
    """Ağın girdisi (N, 9): konum (3) + R'nin 1. sütunu (3) + R'nin 2. sütunu (3)."""
    position = T[:, :3, 3]
    column1 = T[:, :3, 0]
    column2 = T[:, :3, 1]
    return torch.cat([position, column1, column2], dim=1)


def pose_errors(T, X):
    """FK sonucu T (N, 4, 4) ile hedef poz X (N, 9) arasındaki hata.

    Dönüş: konum hatası (N,) mm, yönelim hatası (N,) derece
    """
    pos_mm = (T[:, :3, 3] - X[:, :3]).norm(dim=1) * 1000

    # Hedef döndürme matrisi: verilen iki sütun + üçüncüsü onların vektörel çarpımı
    column1, column2 = X[:, 3:6], X[:, 6:9]
    column3 = torch.linalg.cross(column1, column2)
    R_target = torch.stack([column1, column2, column3], dim=2)

    # İki yönelim arasındaki açı: cos(açı) = (iz(Rᵀ · R_hedef) - 1) / 2
    R_pred = T[:, :3, :3]
    R_diff = R_pred.transpose(1, 2) @ R_target
    trace = R_diff[:, 0, 0] + R_diff[:, 1, 1] + R_diff[:, 2, 2]
    cos_angle = (trace - 1) / 2
    rot_deg = torch.rad2deg(torch.acos(cos_angle.clamp(-1, 1)))  # clamp: yuvarlama hatası ±1'i aşmasın
    return pos_mm, rot_deg


if __name__ == "__main__":
    # Varsayılan duruşta her çerçeve PDF Tablo 2 ile aynı mı? (konum m, rotasyon r-p-y derece)
    table2 = {
        "shoulder_link": ((0, 0, 0.1273), (0, 0, 180)),
        "upper_arm_link": ((0, 0, 0.1273), (-90, 90, 0)),
        "forearm_link": ((0, 0, 0.7393), (-90, 90, 0)),
        "wrist_1_link": ((0, 0.1639, 1.3116), (-90, 0, 0)),
        "wrist_2_link": ((0, 0.1639, 1.4273), (0, 0, 0)),
        "wrist_3_link": ((0, 0.2561, 1.4273), (-90, 0, 0)),
        "tool0": ((0, 0.2561, 1.4273), (-90, 0, 0)),
        "l_tip": ((0, 0.4361, 1.2773), (-90, 0, 0)),
    }
    q = torch.tensor([[0, -PI / 2, 0, -PI / 2, 0, 0]], dtype=torch.float64)
    frames = fk_frames(q)
    print("Varsayılan duruş ↔ PDF Tablo 2")
    for name in table2:
        xyz, rpy_deg = table2[name]
        expected = origin(xyz, [math.radians(a) for a in rpy_deg])
        error = (frames[name][0] - expected).abs().max().item()
        result = "OK  " if error < 1e-3 else "HATA"
        print("  ", result, name, "konum", frames[name][0, :3, 3].numpy().round(4))

    # Türev akıyor mu? (eğitimde FK kaybı için gerekli)
    q = torch.rand(5, 6, dtype=torch.float64, requires_grad=True)
    fk(q)[:, :3, 3].sum().backward()
    gradient_ok = q.grad is not None and bool(torch.isfinite(q.grad).all())
    print("Türev:", "OK" if gradient_ok else "HATA")
