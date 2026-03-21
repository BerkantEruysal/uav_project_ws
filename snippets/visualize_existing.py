import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
from sklearn.metrics import mean_squared_error, mean_absolute_error
from mpl_toolkits.mplot3d import Axes3D

# Senkronize test verisi için log dosyası
file_path = '/home/arwen/uav_project_ws/logs/test/kalman_filter_log_20260319_173815.csv'

try:
    df = pd.read_csv(file_path)
except FileNotFoundError:
    print(f"Log dosyası bulunamadı: {file_path}")
    exit(1)

# Eksenler
axes = ['X', 'Y', 'Z']

# 2. İstatistiksel Hata Metrikleri (RMSE ve MAE)
print("--- Kalman Filtresi Performans Metrikleri ---")
for ax in axes:
    true_val = df[f'True_{ax}']
    noisy_val = df[f'Noisy_{ax}']
    filtered_val = df[f'Filtered_{ax}']
    
    rmse_noisy = np.sqrt(mean_squared_error(true_val, noisy_val))
    rmse_filtered = np.sqrt(mean_squared_error(true_val, filtered_val))
    mae_filtered = mean_absolute_error(true_val, filtered_val)
    
    print(f"\nEksen {ax}:")
    print(f"  Gürültülü RMSE: {rmse_noisy:.4f}")
    print(f"  Filtrelenmiş RMSE: {rmse_filtered:.4f} (İyileşme: %{100*(rmse_noisy-rmse_filtered)/rmse_noisy:.2f})")
    print(f"  Filtrelenmiş MAE: {mae_filtered:.4f}")

# 3. Görselleştirme

# A. Zaman Serisi Grafiği (Örnek: X Ekseni)
plt.figure(figsize=(12, 6))
plt.plot(df.index, df['True_X'], label='Gerçek (True_X)', color='green', linewidth=2)
plt.scatter(df.index, df['Noisy_X'], label='Gürültülü (Noisy_X)', color='red', s=10, alpha=0.3)
plt.plot(df.index, df['Filtered_X'], label='Filtrelenmiş (Filtered_X)', color='blue', linestyle='--')
plt.title('X Ekseni Zaman Serisi Analizi')
plt.xlabel('Zaman Adımı')
plt.ylabel('Değer')
plt.legend()
plt.grid(True)
plt.show()

# B. 3D Yörünge Grafiği
fig = plt.figure(figsize=(10, 8))
ax3d = fig.add_subplot(111, projection='3d')
ax3d.plot(df['True_X'], df['True_Y'], df['True_Z'], label='Gerçek Rota', color='green')
ax3d.plot(df['Filtered_X'], df['Filtered_Y'], df['Filtered_Z'], label='Filtrelenmiş Rota', color='blue', alpha=0.7)
ax3d.set_title('3D Uçuş Yörüngesi')
ax3d.set_xlabel('X')
ax3d.set_ylabel('Y')
ax3d.set_zlabel('Z')
ax3d.legend()
plt.show()

# C. Hata Dağılım Grafiği (Error Histogram)
plt.figure(figsize=(12, 4))
for i, ax in enumerate(axes):
    error = df[f'True_{ax}'] - df[f'Filtered_{ax}']
    plt.subplot(1, 3, i+1)
    plt.hist(error, bins=30, color='skyblue', edgecolor='black')
    plt.title(f'{ax} Ekseni Hata Dağılımı')
    plt.axvline(0, color='red', linestyle='--')
plt.tight_layout()
plt.show()
