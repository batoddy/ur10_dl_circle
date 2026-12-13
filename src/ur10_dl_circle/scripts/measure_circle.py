#!/usr/bin/env python3
"""Robotun ucu (l_tip) çemberi ne kadar doğru dolaştı, onu ölçer.

Robot hareket etmeye başlayınca /tf'ten world → l_tip konumunu saniyede 50 kez okur. Uç, çemberin
başlangıç noktasına (phi = 0, merkez + r·x) yaklaşmayı bitirip vardığı andan hareket bitene kadarki
ölçümler "tur" sayılır (öncesi, çemberin başına yaklaşma; bkz. lap_start). Hangi node'un robotu hareket ettirdiğine bakmaz: bizim
ur10_node da, hocanın MoveIt'li sphere_trajectory'si de aynı şekilde ölçülür (label parametresi).

Sonuç: ekrana özet + output_dir/olcumler.csv'ye bir satır + output_dir/<etiket>_<çember>_iz.csv.
"""
import csv
import math
import os
import time

import rclpy
from control_msgs.msg import JointTrajectoryControllerState
from rclpy.node import Node
import tf2_ros

START_RADIUS = 0.02   # uç başlangıç noktasına bu kadar (m) yaklaşınca tur başlamış sayılır
IDLE_TIME = 3.0       # controller'ın istediği açı bu kadar (s) değişmezse hareket bitmiş sayılır
MAX_TIME = 120.0      # en fazla bu kadar (s) bekle
BIN_DEG = 5           # turun tamamlandığını anlamak için çember 5°'lik dilimlere bölünür


class MeasureCircle(Node):
    def __init__(self):
        super().__init__("measure_circle")
        p = lambda name, default: self.declare_parameter(name, default).value
        self.center = [p("center_x", 0.6), p("center_y", 0.0), p("center_z", 0.5)]
        self.radius = p("radius", 0.25)
        self.tilt_deg = p("tilt_deg", 45.0)
        self.label = p("label", "dl")
        # Varsayılan: paketin result/ klasörü (launch workspace kökünden çalıştırılır)
        self.output_dir = os.path.abspath(os.path.expanduser(p("output_dir", "src/ur10_dl_circle/result")))

        # Çember düzlemi: u = x ekseni, v = (0, cos t, sin t), normal = u × v (ur10_node ile aynı)
        t = math.radians(self.tilt_deg)
        self.u = [1.0, 0.0, 0.0]
        self.v = [0.0, math.cos(t), math.sin(t)]
        self.n = [0.0, -math.sin(t), math.cos(t)]
        self.start_point = [self.center[i] + self.radius * self.u[i] for i in range(3)]

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_subscription(JointTrajectoryControllerState,
                                 "/scaled_joint_trajectory_controller/controller_state", self.on_state, 50)
        self.create_timer(0.02, self.on_timer)

        self.first_reference = None   # controller'ın ilk istediği açılar (hareketi algılamak için)
        self.last_reference = None
        self.moving = False
        self.last_change = None       # istenen açının en son değiştiği an (duvar saati)
        self.max_tracking_error = 0.0  # hareket boyunca en büyük eklem takip hatası (rad)
        self.samples = []             # (zaman, x, y, z)
        self.last_stamp = None
        self.started = time.time()
        self.done = False
        self.get_logger().info(
            f"Ölçüm bekleniyor: merkez ({self.center[0]}, {self.center[1]}, {self.center[2]}), "
            f"r {self.radius} m, eğim {self.tilt_deg}°, etiket '{self.label}'")

    def on_state(self, msg):
        reference = list(msg.reference.positions)
        if self.first_reference is None:
            self.first_reference = reference
        if self.last_reference is not None and any(abs(a - b) > 1e-6 for a, b in zip(reference, self.last_reference)):
            self.last_change = time.time()
        if not self.moving and any(abs(a - b) > 1e-5 for a, b in zip(reference, self.first_reference)):
            self.moving = True
            self.last_change = time.time()
            self.get_logger().info("Hareket başladı, ölçülüyor...")
        if self.moving:
            for e in msg.error.positions:
                self.max_tracking_error = max(self.max_tracking_error, abs(e))
        self.last_reference = reference

    def on_timer(self):
        if self.done:
            return
        if self.moving:
            try:
                tf = self.tf_buffer.lookup_transform("world", "l_tip", rclpy.time.Time())
                stamp = tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9
                if stamp != self.last_stamp:
                    p = tf.transform.translation
                    self.samples.append((stamp, p.x, p.y, p.z))
                    self.last_stamp = stamp
            except tf2_ros.TransformException:
                pass
            if time.time() - self.last_change > IDLE_TIME:
                self.finish()
        if time.time() - self.started > MAX_TIME:
            self.get_logger().error("Süre doldu, hareket algılanamadı veya bitmedi.")
            self.finish()

    def circle_errors(self, x, y, z):
        """(çembere uzaklık, düzlemden sapma, yarıçaptan sapma, çember üzerindeki açı phi), metre/derece."""
        w = [x - self.center[0], y - self.center[1], z - self.center[2]]
        plane = sum(w[i] * self.n[i] for i in range(3))              # düzlemin normali yönündeki uzaklık
        in_plane = [w[i] - plane * self.n[i] for i in range(3)]       # düzleme izdüşüm
        radial = math.sqrt(sum(c * c for c in in_plane)) - self.radius
        phi = math.degrees(math.atan2(sum(w[i] * self.v[i] for i in range(3)),
                                      sum(w[i] * self.u[i] for i in range(3)))) % 360.0
        return math.hypot(plane, radial), plane, radial, phi

    def covers_circle(self, samples):
        """Bu ölçümler çemberin bütün 5°'lik dilimlerinden geçiyor mu?"""
        bins = {int(self.circle_errors(x, y, z)[3] // BIN_DEG) % (360 // BIN_DEG) for _, x, y, z in samples}  # 360° → 0. dilim
        return len(bins) == 360 // BIN_DEG

    def lap_start(self):
        """Turun başladığı ölçümün sırası.

        Uç başlangıç noktasının yakınına (START_RADIUS) birkaç kez gelmiş olabilir (önceki turdan orada
        durması, yaklaşma, tur sonu). Her gelişte noktaya en çok yaklaştığı an (= yaklaşmanın bittiği an)
        aday; ondan sonra çemberin tamamı dolaşılmışsa tur oradan başlar. Sondan başa bakılır, yani tam
        turdan hemen önceki geliş seçilir. Tam tur yoksa ilk geliş kullanılır.
        """
        near = [i for i, s in enumerate(self.samples) if math.dist(s[1:], self.start_point) < START_RADIUS]
        visits = []  # ardışık yakın ölçüm grupları
        for i in near:
            if visits and i == visits[-1][-1] + 1:
                visits[-1].append(i)
            else:
                visits.append([i])
        starts = [min(v, key=lambda i: math.dist(self.samples[i][1:], self.start_point)) for v in visits]
        for k in reversed(starts):
            if self.covers_circle(self.samples[k:]):
                return k
        return starts[0] if starts else len(self.samples)

    def finish(self):
        self.done = True
        lap = self.samples[self.lap_start():]

        rows = []
        bins = set()
        for stamp, x, y, z in lap:
            dist, plane, radial, phi = self.circle_errors(x, y, z)
            rows.append((stamp - lap[0][0], x, y, z, phi, dist * 1000, plane * 1000, radial * 1000))
            bins.add(int(phi // BIN_DEG) % (360 // BIN_DEG))  # 360° → 0. dilim
        completed = len(bins) == 360 // BIN_DEG

        name = (f"{self.label}_c{self.center[0]:g}_{self.center[1]:g}_{self.center[2]:g}"
                f"_r{self.radius:g}_t{self.tilt_deg:g}")
        os.makedirs(self.output_dir, exist_ok=True)
        with open(os.path.join(self.output_dir, name + "_iz.csv"), "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["t_s", "x", "y", "z", "phi_deg", "uzaklik_mm", "duzlem_mm", "yaricap_mm"])
            writer.writerows(rows)

        if rows:
            mean = sum(r[5] for r in rows) / len(rows)
            worst = max(r[5] for r in rows)
            plane_max = max(abs(r[6]) for r in rows)
            radial_max = max(abs(r[7]) for r in rows)
        else:
            mean = worst = plane_max = radial_max = float("nan")
        status = "TAMAMLANDI" if completed else f"EKSİK (çemberin %{100 * len(bins) * BIN_DEG // 360}'i)"
        tracking_deg = math.degrees(self.max_tracking_error)

        summary_path = os.path.join(self.output_dir, "olcumler.csv")
        new_file = not os.path.exists(summary_path)
        with open(summary_path, "a", newline="") as f:
            writer = csv.writer(f)
            if new_file:
                writer.writerow(["zaman", "etiket", "center_x", "center_y", "center_z", "radius", "tilt_deg",
                                 "durum", "ornek", "ort_uzaklik_mm", "max_uzaklik_mm", "max_duzlem_mm",
                                 "max_yaricap_mm", "max_takip_hatasi_deg"])
            writer.writerow([time.strftime("%Y-%m-%d %H:%M:%S"), self.label, *self.center, self.radius,
                             self.tilt_deg, "tamam" if completed else "eksik", len(rows), f"{mean:.2f}",
                             f"{worst:.2f}", f"{plane_max:.2f}", f"{radial_max:.2f}", f"{tracking_deg:.2f}"])

        self.get_logger().info(
            f"\nÇember ({self.center[0]}, {self.center[1]}, {self.center[2]}) r={self.radius} "
            f"eğim={self.tilt_deg}° [{self.label}]: {status}\n"
            f"  çembere uzaklık: ortalama {mean:.1f} mm, en büyük {worst:.1f} mm ({len(rows)} ölçüm)\n"
            f"  düzlemden sapma: en büyük {plane_max:.1f} mm | yarıçaptan sapma: en büyük {radial_max:.1f} mm\n"
            f"  eklem takip hatası: en büyük {tracking_deg:.2f}°\n"
            f"  kaydedildi: {summary_path}")


def main():
    rclpy.init()
    node = MeasureCircle()
    while rclpy.ok() and not node.done:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
