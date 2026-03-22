import numpy as np
import time

class LinearKalmanFilter:
    """
    Basit Lineer Kalman Filtresi.
    Durum Vektörü (State): [x, y, z, vx, vy, vz]^T
    Ölçüm Vektörü (Measurement): [x, y, z]^T
    """
    def __init__(self, process_noise_std=1.0, measurement_noise_std=15.0, dt=1.0):
        # 6 boyutlu durum vektörü: pozisyon ve hız
        self.x = np.zeros((6, 1))
        
        # Durum kovaryans matrisi
        self.P = np.eye(6) * 500.0  # Başlangıçta belirsizlik yüksek
        
        self.dt = dt
        
        # Durum geçiş matrisi (State Transition Model)
        self.F = np.eye(6)
        self.F[0, 3] = dt
        self.F[1, 4] = dt
        self.F[2, 5] = dt
        
        # Ölçüm matrisi (Sadece pozisyonu gözlemliyoruz)
        self.H = np.zeros((3, 6))
        self.H[0, 0] = 1.0
        self.H[1, 1] = 1.0
        self.H[2, 2] = 1.0
        
        # Ölçüm gürültüsü kovaryansı (R)
        self.R = np.eye(3) * (measurement_noise_std ** 2)
        
        # Proses gürültüsü kovaryansı (Q)
        # İvmelenmeyi gürültü olarak kabul eden sabit hız modeli
        self._update_Q(dt, process_noise_std)
        self.process_noise_std = process_noise_std
        
        self.is_initialized = False
        self.last_update_time = None
        
    def _update_Q(self, dt, std_dev):
        G = np.array([
            [0.5 * dt**2, 0, 0],
            [0, 0.5 * dt**2, 0],
            [0, 0, 0.5 * dt**2],
            [dt, 0, 0],
            [0, dt, 0],
            [0, 0, dt]
        ])
        self.Q = G @ G.T * (std_dev ** 2)

    def reset(self):
        self.is_initialized = False
        
    def predict(self, dt=None):
        if dt is not None and dt > 0 and abs(dt - self.dt) > 0.001:
            self.dt = dt
            self.F[0, 3] = dt
            self.F[1, 4] = dt
            self.F[2, 5] = dt
            self._update_Q(dt, self.process_noise_std)

        # Durum tahmini: x = F * x
        self.x = self.F @ self.x
        
        # Kovaryans tahmini: P = F * P * F^T + Q
        self.P = self.F @ self.P @ self.F.T + self.Q
        
    def update(self, px, py, pz, current_time=None):
        """
        Radar ölçümü ile filtreyi günceller.
        Return: (filtered_x, filtered_y, filtered_z)
        """
        z = np.array([[px], [py], [pz]])
        
        if not self.is_initialized:
            self.x[0, 0] = px
            self.x[1, 0] = py
            self.x[2, 0] = pz
            self.x[3, 0] = 0.0
            self.x[4, 0] = 0.0
            self.x[5, 0] = 0.0
            self.is_initialized = True
            
            if current_time is not None:
                self.last_update_time = current_time
            else:
                self.last_update_time = time.time()
                
            return float(px), float(py), float(pz)
        
        # Gelen ölçümün zaman farkına göre prediction adımını çalıştır
        if current_time is not None and self.last_update_time is not None:
            dt = current_time - self.last_update_time
            if dt > 0:
                self.predict(dt)
            self.last_update_time = current_time
        else:
            self.predict()
            
        # Measurement update adımını (Correction) çalıştır
        # y = z - H * x (İnovasyon / Fark)
        y = z - (self.H @ self.x)
        
        # S = H * P * H^T + R (İnovasyon kovaryansı)
        S = self.H @ self.P @ self.H.T + self.R
        
        # K = P * H^T * S^-1 (Kalman Kazancı)
        K = self.P @ self.H.T @ np.linalg.inv(S)
        
        # x = x + K * y (Yeni Durum)
        self.x = self.x + (K @ y)
        
        # P = (I - K * H) * P (Yeni Kovaryans)
        I = np.eye(self.P.shape[0])
        self.P = (I - K @ self.H) @ self.P
        
        return float(self.x[0, 0]), float(self.x[1, 0]), float(self.x[2, 0])
        
    def get_state(self):
        """Mevcut (tahmin edilmiş veya güncellenmiş) x,y,z,vx,vy,vz döndürür."""
        return self.x.flatten().tolist()

    def predict_state_only(self, dt):
        """
        Durum matrisini kalıcı olarak etkilemeden (self.x, self.P değişmez), 
        dt saniye sonrası için sadece pozisyon tahmini (x, y, z) döndürür.
        """
        if not self.is_initialized:
            return 0.0, 0.0, 0.0
            
        F = np.eye(6)
        F[0, 3] = dt
        F[1, 4] = dt
        F[2, 5] = dt
        
        x_pred = F @ self.x
        return float(x_pred[0, 0]), float(x_pred[1, 0]), float(x_pred[2, 0])
