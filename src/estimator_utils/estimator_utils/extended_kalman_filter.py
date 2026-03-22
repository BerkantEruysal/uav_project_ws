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
        
        # NOT: Proses gürültüsü Q artık _build_Q(dt) metodu ile dinamik olarak oluşturuluyor.
        # Sabit Q matrisi kaldırıldı — dt'ye bağlı fiziksel model kullanılıyor.
        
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

    def _build_Q(self, dt):
        """CTRV modeli için dt-bağımlı proses gürültüsü matrisi oluşturur.
        
        3 bağımsız gürültü kaynağı modelleniyor:
          - Lineer ivme gürültüsü (x, y, v'yi etkiler)
          - Açısal ivme gürültüsü (yaw, yaw_rate'i etkiler)
          - Dikey ivme gürültüsü (z, vz'yi etkiler)
        
        Q = G @ diag(q_v, q_yaw_rate, q_base) @ G^T
        """
        G = np.zeros((7, 3))
        # Lineer ivme -> x, y pozisyonu ve hız
        G[0, 0] = 0.5 * dt**2
        G[1, 0] = 0.5 * dt**2
        G[2, 0] = dt
        # Açısal ivme -> yaw ve yaw_rate
        G[3, 1] = 0.5 * dt**2
        G[4, 1] = dt
        # Dikey ivme -> z ve vz
        G[5, 2] = 0.5 * dt**2
        G[6, 2] = dt
        
        noise_cov = np.diag([self.q_v, self.q_yaw_rate, self.q_base])
        return G @ noise_cov @ G.T

    def predict(self, dt):
        """Non-lineer CTRV hareket modeli ile tahminde bulunur ve tam Jacobian hesaplar."""
        px, py, v, yaw, yaw_rate, pz, vz = self.x.flatten()
        
        x_pred = np.zeros((7, 1))
        F_j = np.eye(7)  # 7x7 Birim matris ile başla (Köşegenler 1)
        
        # Sıfıra bölme hatasını engellemek için dönüş oranını (yaw_rate) kontrol et
        if abs(yaw_rate) > 0.001:
            # --- 1. Durum Geçişi (State Transition) - Dönüş Durumu ---
            x_pred[0, 0] = px + (v / yaw_rate) * (math.sin(yaw + yaw_rate * dt) - math.sin(yaw))
            x_pred[1, 0] = py + (v / yaw_rate) * (-math.cos(yaw + yaw_rate * dt) + math.cos(yaw))
            
            # --- 2. Tam Jacobian (F_j) Matrisi - Dönüş Durumu ---
            # px'in v, yaw ve yaw_rate'e göre türevleri
            F_j[0, 2] = (math.sin(yaw + yaw_rate * dt) - math.sin(yaw)) / yaw_rate
            F_j[0, 3] = (v / yaw_rate) * (math.cos(yaw + yaw_rate * dt) - math.cos(yaw))
            F_j[0, 4] = (dt * v * math.cos(yaw + yaw_rate * dt)) / yaw_rate - (v * (math.sin(yaw + yaw_rate * dt) - math.sin(yaw))) / (yaw_rate**2)
            
            # py'nin v, yaw ve yaw_rate'e göre türevleri
            F_j[1, 2] = (-math.cos(yaw + yaw_rate * dt) + math.cos(yaw)) / yaw_rate
            F_j[1, 3] = (v / yaw_rate) * (math.sin(yaw + yaw_rate * dt) - math.sin(yaw))
            F_j[1, 4] = (dt * v * math.sin(yaw + yaw_rate * dt)) / yaw_rate - (v * (-math.cos(yaw + yaw_rate * dt) + math.cos(yaw))) / (yaw_rate**2)
            
        else:
            # --- 1. Durum Geçişi - Düz Uçuş Durumu (yaw_rate ~ 0) ---
            x_pred[0, 0] = px + v * math.cos(yaw) * dt
            x_pred[1, 0] = py + v * math.sin(yaw) * dt
            
            # --- 2. Tam Jacobian (F_j) Matrisi - Düz Uçuş (L'Hopital Limiti) ---
            # px'in v, yaw ve yaw_rate'e göre türevleri
            F_j[0, 2] = math.cos(yaw) * dt
            F_j[0, 3] = -v * math.sin(yaw) * dt
            F_j[0, 4] = -0.5 * v * (dt**2) * math.sin(yaw)
            
            # py'nin v, yaw ve yaw_rate'e göre türevleri
            F_j[1, 2] = math.sin(yaw) * dt
            F_j[1, 3] = v * math.cos(yaw) * dt
            F_j[1, 4] = 0.5 * v * (dt**2) * math.cos(yaw)
            
        # --- Ortak Durumlar (Hem dönüş hem düz uçuş için geçerli) ---
        x_pred[2, 0] = v
        x_pred[3, 0] = self._normalize_angle(yaw + yaw_rate * dt)
        x_pred[4, 0] = yaw_rate
        x_pred[5, 0] = pz + vz * dt
        x_pred[6, 0] = vz
        
        # Ortak Jacobian elemanları (Zamanla değişen açı ve Z ekseni)
        F_j[3, 4] = dt  # yaw'ın yaw_rate'e göre türevi
        F_j[5, 6] = dt  # pz'nin vz'ye göre türevi
        
        # --- 3. Kovaryans ve Durum Güncellemesi ---
        self.x = x_pred
        Q_dt = self._build_Q(dt)
        self.P = F_j @ self.P @ F_j.T + Q_dt
    def update(self, meas_x, meas_y, meas_z, current_time=None):
        """GPS verisi ile EKF'yi günceller."""
        z = np.array([[meas_x], [meas_y], [meas_z]])
        
        if not self.is_initialized:
            # --- YENİ DİNAMİK BAŞLATMA (DYNAMIC INITIALIZATION) ---
            # Durum 0: Hiç veri yok, ilk veri geldi
            if not hasattr(self, 'first_meas'):
                self.first_meas = (meas_x, meas_y, meas_z, current_time if current_time else time.time())
                # Filtreyi henüz "initialized" yapmıyoruz, ikinci veriyi bekliyoruz
                self.x[0, 0] = meas_x
                self.x[1, 0] = meas_y
                self.x[5, 0] = meas_z
                return float(meas_x), float(meas_y), float(meas_z)
            else:
                # Durum 1: İkinci veri geldi, artık YAW ve HIZI hesaplayabiliriz!
                dt_init = (current_time if current_time else time.time()) - self.first_meas[3]
                if dt_init <= 0:
                    dt_init = self.dt # Zaman farkı sıfırsa default dt kullan
                    
                dx = meas_x - self.first_meas[0]
                dy = meas_y - self.first_meas[1]
                dz = meas_z - self.first_meas[2]
                
                # Başlangıç Yönelimi (Yaw) - atan2 ile gerçek açıyı buluruz
                initial_yaw = math.atan2(dy, dx)
                
                # Başlangıç Hızı (Velocity)
                initial_v = math.sqrt(dx**2 + dy**2) / dt_init
                
                # Durum vektörünü gerçeğe en yakın şekilde doldur
                self.x[0, 0] = meas_x
                self.x[1, 0] = meas_y
                self.x[2, 0] = initial_v if initial_v > 5.0 else 15.0 # Hedef çok yavaşsa min 15.0 ata
                self.x[3, 0] = initial_yaw
                self.x[5, 0] = meas_z
                self.x[6, 0] = dz / dt_init
                
                # Gürültülü ölçümlerden hesaplanan yaw/v güvenilmez.
                # Başlangıç belirsizliğini yüksek tutarak filtrenin hızlı adaptasyon yapmasını sağla.
                self.P[2, 2] = 100.0        # Hız belirsizliği (m/s)^2
                self.P[3, 3] = math.pi**2   # Yaw belirsizliği ≈ ±π
                self.P[4, 4] = 1.0          # Yaw rate belirsizliği
                
                self.is_initialized = True
                self.last_update_time = current_time if current_time else time.time()
                return float(meas_x), float(meas_y), float(meas_z)
            # ------------------------------------------------------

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
        
        # Joseph formülasyonu: sayısal olarak kararlı kovaryans güncellemesi
        I = np.eye(self.P.shape[0])
        I_KH = I - K @ self.H
        self.P = I_KH @ self.P @ I_KH.T + K @ self.R @ K.T
        self.P = 0.5 * (self.P + self.P.T)  # Simetri garantisi

        return float(self.x[0, 0]), float(self.x[1, 0]), float(self.x[5, 0])

    def predict_state_only(self, dt):
        """
        Durum matrisini kalıcı olarak etkilemeden (self.x, self.P değişmez), 
        dt saniye sonrası için sadece pozisyon tahmini (x, y, z) döndürür.
        CTRV kinematik modelini kullanır.
        """
        if not self.is_initialized:
            return 0.0, 0.0, 0.0

        px, py, v, yaw, yaw_rate, pz, vz = self.x.flatten()
        
        x_pred = np.zeros((7, 1))
        
        if abs(yaw_rate) > 0.001:
            x_pred[0, 0] = px + (v / yaw_rate) * (math.sin(yaw + yaw_rate * dt) - math.sin(yaw))
            x_pred[1, 0] = py + (v / yaw_rate) * (-math.cos(yaw + yaw_rate * dt) + math.cos(yaw))
        else:
            x_pred[0, 0] = px + v * math.cos(yaw) * dt
            x_pred[1, 0] = py + v * math.sin(yaw) * dt
            
        x_pred[5, 0] = pz + vz * dt
        
        return float(x_pred[0, 0]), float(x_pred[1, 0]), float(x_pred[5, 0])