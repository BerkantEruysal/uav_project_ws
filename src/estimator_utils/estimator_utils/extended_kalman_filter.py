import numpy as np
import time
import math
import os
import json
import glob

class UAVHunterEKF:
    """
    Avcı İHA için CTRV (Constant Turn Rate and Velocity) tabanlı EKF.
    Ölçüm: Sadece [x, y, z]^T (1 Hz GPS)
    Durum: [x, y, v, yaw, yaw_rate, z, vz]^T
    """
    def __init__(self, dt=1.0, param_file=None):
        # Durum Vektörü: x, y, hız(v), yönelme_açısı(yaw), dönüş_oranı(yaw_rate), z, z_hızı(vz)
        self.x = np.zeros((7, 1))
        
        self.P = np.eye(7) * 500.0
        self.dt = dt
        
        # Ölçüm Matrisi H (Lineer olduğu için standart matris kullanabiliriz)
        # Sadece x, y ve z'yi ölçüyoruz (0., 1. ve 5. indeksler)
        self.H = np.zeros((3, 7))
        self.H[0, 0] = 1.0
        self.H[1, 1] = 1.0
        self.H[2, 5] = 1.0
        
        self.r_xy_sq = 10.0**2
        self.r_z_sq = 15.0**2
        self.q_base = 0.1
        self.q_v = 2.0
        self.q_yaw_rate = 0.5

        # Parametreleri yükle
        self._load_params(param_file)
        
        # GPS Gürültü Kovaryansı (x, y, z eksenlerindeki metre cinsinden GPS sapması)
        self.R = np.diag([self.r_xy_sq, self.r_xy_sq, self.r_z_sq]) 
        
        # Proses Gürültüsü Q (Hedefin aniden hızlanması veya dönüşe başlaması toleransı)
        self.Q = np.eye(7) * self.q_base
        self.Q[2, 2] = self.q_v  # Doğrusal ivmelenme gürültüsü
        self.Q[4, 4] = self.q_yaw_rate  # Dönüş ivmelenmesi gürültüsü
        
        self.is_initialized = False
        self.last_update_time = None

    def _load_params(self, param_file):
        params_dir = os.path.expanduser('~/uav_project_ws/config/ekf_params')
        if param_file is None:
            # En son güncellenen dosyayı bul
            if os.path.isdir(params_dir):
                files = glob.glob(os.path.join(params_dir, '*.json'))
                if files:
                    param_file = max(files, key=os.path.getctime)
        else:
            if not os.path.isabs(param_file):
                param_file = os.path.join(params_dir, param_file)
        
        if param_file and os.path.isfile(param_file):
            try:
                with open(param_file, 'r') as f:
                    params = json.load(f)
                    self.r_xy_sq = params.get('R_xy', 10.0)**2
                    self.r_z_sq = params.get('R_z', 15.0)**2
                    self.q_base = params.get('Q_base', 0.1)
                    self.q_v = params.get('Q_v', 2.0)
                    self.q_yaw_rate = params.get('Q_yaw', 0.5)
            except Exception as e:
                print(f"Error loading {param_file}: {e}")

    def _normalize_angle(self, angle):
        while angle > math.pi: angle -= 2.0 * math.pi
        while angle < -math.pi: angle += 2.0 * math.pi
        return angle

    def predict(self, dt):
        """Non-lineer CTRV hareket modeli ile tahminde bulunur."""
        px, py, v, yaw, yaw_rate, pz, vz = self.x.flatten()
        
        # 1. Non-lineer durum geçişi f(x)
        x_pred = np.zeros((7, 1))
        
        # Sıfıra bölme hatasını engellemek için dönüş oranını kontrol et
        if abs(yaw_rate) > 0.001:
            x_pred[0, 0] = px + (v / yaw_rate) * (math.sin(yaw + yaw_rate * dt) - math.sin(yaw))
            x_pred[1, 0] = py + (v / yaw_rate) * (-math.cos(yaw + yaw_rate * dt) + math.cos(yaw))
        else:
            # Düz uçuş durumu (LKF mantığı)
            x_pred[0, 0] = px + v * math.cos(yaw) * dt
            x_pred[1, 0] = py + v * math.sin(yaw) * dt
            
        x_pred[2, 0] = v
        x_pred[3, 0] = self._normalize_angle(yaw + yaw_rate * dt)
        x_pred[4, 0] = yaw_rate
        x_pred[5, 0] = pz + vz * dt
        x_pred[6, 0] = vz
        
        # 2. Jacobian Matrisi F_j'nin hesaplanması
        F_j = np.eye(7)
        if abs(yaw_rate) > 0.001:
            F_j[0, 2] = (math.sin(yaw + yaw_rate * dt) - math.sin(yaw)) / yaw_rate
            F_j[0, 3] = (v / yaw_rate) * (math.cos(yaw + yaw_rate * dt) - math.cos(yaw))
            # Jacobian'ın geri kalanı oldukça uzundur, hesaplama maliyetini düşürmek için 
            # SymPy ile türetilmiş tam matris formülleri buraya eklenir.
            # Şimdilik sade tutuyoruz.
            
        F_j[5, 6] = dt # Z ekseni sabit hız
        
        self.x = x_pred
        self.P = F_j @ self.P @ F_j.T + self.Q

    def update(self, meas_x, meas_y, meas_z, current_time=None):
        """GPS verisi ile EKF'yi günceller."""
        z = np.array([[meas_x], [meas_y], [meas_z]])
        
        if not self.is_initialized:
            self.x[0, 0] = meas_x
            self.x[1, 0] = meas_y
            self.x[5, 0] = meas_z
            self.is_initialized = True
            self.last_update_time = current_time if current_time else time.time()
            return meas_x, meas_y, meas_z

        dt = current_time - self.last_update_time if current_time else self.dt
        if dt > 0:
            self.predict(dt)
        self.last_update_time = current_time if current_time else time.time()

        # Ölçüm modeli lineer olduğu için direkt H matrisini kullanıyoruz
        y = z - (self.H @ self.x)
        S = self.H @ self.P @ self.H.T + self.R
        K = self.P @ self.H.T @ np.linalg.inv(S)
        
        self.x = self.x + (K @ y)
        self.x[3, 0] = self._normalize_angle(self.x[3, 0]) # Yaw açısını düzelt
        
        I = np.eye(self.P.shape[0])
        self.P = (I - K @ self.H) @ self.P

        return float(self.x[0, 0]), float(self.x[1, 0]), float(self.x[5, 0])