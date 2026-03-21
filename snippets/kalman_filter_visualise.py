import pandas as pd
import numpy as np
import matplotlib.pyplot as plt

df = pd.read_csv('ucus_verisi.csv')

# RMSE Hesaplama Fonksiyonu
def calculate_rmse(true, pred):
    return np.sqrt(np.mean((true - pred)**2))

# X ekseni için performans ölçümü
rmse_noisy = calculate_rmse(df['True_X'], df['Noisy_X'])
rmse_filtered = calculate_rmse(df['True_X'], df['Filtered_X'])

print(f"Gürültülü Veri RMSE: {rmse_noisy:.4f}")
print(f"Filtrelenmiş Veri RMSE: {rmse_filtered:.4f}")
print(f"İyileştirme Oranı: %{((rmse_noisy - rmse_filtered) / rmse_noisy) * 100:.2f}")

# Görselleştirme
plt.figure(figsize=(12, 6))
plt.plot(df['Timestamp'], df['True_X'], label='Gerçek', color='green', alpha=0.8)
plt.scatter(df['Timestamp'], df['Noisy_X'], label='Sensör (Gürültülü)', color='red', s=10, alpha=0.3)
plt.plot(df['Timestamp'], df['Filtered_X'], label='Kalman Filtresi', color='blue', linewidth=2)
plt.legend()
plt.title('X Ekseni Filtreleme Performansı')
plt.show()