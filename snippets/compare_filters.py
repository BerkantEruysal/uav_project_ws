import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
from sklearn.metrics import mean_squared_error, mean_absolute_error
from mpl_toolkits.mplot3d import Axes3D

import sys
import os
sys.path.append(os.path.dirname(os.path.abspath(__file__)))

# Yeni yazacağınız EKF algoritmasını buraya dahil ediyoruz
from extended_kalman_filter import ExtendedKalmanFilter

def main():
    # 1. Veriyi Oku
    # Gerçek dosya yolunuzu buraya yazabilirsiniz. Örnek olarak aktif log dosyanızı koyduk.
    file_path = '/home/arwen/uav_project_ws/logs/test/kalman_filter_log_20260319_173815.csv'
    
    try:
        df = pd.read_csv(file_path)
    except FileNotFoundError:
        print(f"Hata: {file_path} bulunamadı!")
        return

    # Eksenler
    axes = ['X', 'Y', 'Z']
    
    # 2. Algoritmaları Çalıştır (Simülasyondan İzole)
    # EKF sınıfından bir nesne oluşturuyoruz.
    ekf = ExtendedKalmanFilter()
    
    # EKF'nin ürettiği sonuçları tutacağımız sözlük
    ekf_results = {
        'Filtered_X': [],
        'Filtered_Y': [],
        'Filtered_Z': []
    }
    
    print("Izole ortamda EKF filtresi çalıştırılıyor...")
    for index, row in df.iterrows():
        # Sensörden gelmiş gibi sadece gürültülü veriyi alıyoruz
        noisy_measurement = [row['Noisy_X'], row['Noisy_Y'], row['Noisy_Z']]
        
        # EKF Kodunu implemente ettikten sonra buraları aktif edebilirsiniz:
        # ekf.predict()
        # estimated_state = ekf.update(noisy_measurement)
        # result_x.append(estimated_state[0]) ...
        
        # Şimdilik template boş olduğu için yer tutucu olarak gürültülü veriyi ekliyoruz
        ekf_results['Filtered_X'].append(row['Noisy_X']) 
        ekf_results['Filtered_Y'].append(row['Noisy_Y'])
        ekf_results['Filtered_Z'].append(row['Noisy_Z'])
        
    df['EKF_Filtered_X'] = ekf_results['Filtered_X']
    df['EKF_Filtered_Y'] = ekf_results['Filtered_Y']
    df['EKF_Filtered_Z'] = ekf_results['Filtered_Z']

    # 3. İstatistiksel Hata Metrikleri (RMSE) Kıyaslaması
    print("\n--- Filtre Performans Kıyaslaması ---")
    for ax in axes:
        true_val = df[f'True_{ax}']
        noisy_val = df[f'Noisy_{ax}']
        kf_val = df[f'Filtered_{ax}'] # Log dosyasında zaten var olan Standart KF sonucu
        ekf_val = df[f'EKF_Filtered_{ax}'] # İzole ortamda yeni ürettiğimiz EKF sonucu
        
        rmse_noisy = np.sqrt(mean_squared_error(true_val, noisy_val))
        rmse_kf = np.sqrt(mean_squared_error(true_val, kf_val))
        rmse_ekf = np.sqrt(mean_squared_error(true_val, ekf_val))
        
        print(f"\nEksen {ax}:")
        print(f"  Gürültülü RMSE: {rmse_noisy:.4f}")
        print(f"  KF RMSE       : {rmse_kf:.4f} (İyileşme: %{100*(rmse_noisy-rmse_kf)/rmse_noisy:.2f})")
        print(f"  EKF RMSE      : {rmse_ekf:.4f} (İyileşme: %{100*(rmse_noisy-rmse_ekf)/rmse_noisy if rmse_noisy != 0 else 0:.2f})")

    # 4. Görselleştirme ile Kıyaslama
    
    # A. Zaman Serisi Grafiği
    plt.figure(figsize=(12, 6))
    plt.plot(df.index, df['True_X'], label='Gerçek (True_X)', color='green', linewidth=2)
    plt.scatter(df.index, df['Noisy_X'], label='Gürültülü (Noisy_X)', color='red', s=10, alpha=0.3)
    plt.plot(df.index, df['Filtered_X'], label='Standart KF Filtrelenmiş', color='blue', linestyle='--')
    plt.plot(df.index, df['EKF_Filtered_X'], label='EKF Filtrelenmiş', color='purple', linestyle='-.')
    plt.title('X Ekseni: Standart KF ve EKF Karşılaştırması')
    plt.xlabel('Zaman Adımı')
    plt.ylabel('Değer')
    plt.legend()
    plt.grid(True)
    plt.show()

    # B. 3D Yörünge Grafiği
    fig = plt.figure(figsize=(10, 8))
    ax3d = fig.add_subplot(111, projection='3d')
    ax3d.plot(df['True_X'], df['True_Y'], df['True_Z'], label='Gerçek Rota', color='green')
    ax3d.plot(df['Filtered_X'], df['Filtered_Y'], df['Filtered_Z'], label='Standart KF Rota', color='blue', alpha=0.7)
    ax3d.plot(df['EKF_Filtered_X'], df['EKF_Filtered_Y'], df['EKF_Filtered_Z'], label='EKF Rota', color='purple', alpha=0.7)
    ax3d.set_title('3D Uçuş Yörüngesi Karşılaştırması')
    ax3d.set_xlabel('X')
    ax3d.set_ylabel('Y')
    ax3d.set_zlabel('Z')
    ax3d.legend()
    plt.show()

if __name__ == "__main__":
    main()
