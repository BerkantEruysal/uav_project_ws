#!/usr/bin/env python3

import os
import csv
import sys
import argparse

# UAV Projesi içerisindeki import yollarını ekle
sys.path.insert(0, os.path.join(os.path.expanduser('~'), 'uav_project_ws', 'src', 'estimator_utils'))
from estimator_utils.kalman_filter import LinearKalmanFilter
from estimator_utils.extended_kalman_filter import UAVHunterEKF

import glob

def process_test_directory(target_input, pred_time):
    if os.path.isfile(target_input) and target_input.endswith('.csv'):
        base_csv_path = target_input
        target_dir = os.path.dirname(target_input)
    elif os.path.isdir(target_input):
        target_dir = target_input
        # Klasör içindeki csv dosyalarını bul
        csv_files = glob.glob(os.path.join(target_dir, '*.csv'))
        if not csv_files:
            print(f"Hata: {target_dir} klasöründe CSV dosyası bulunamadı!")
            sys.exit(1)
        base_csv_path = os.path.join(target_dir, 'base_data.csv')
        if not os.path.exists(base_csv_path):
            base_csv_path = csv_files[0] # İlk bulduğumuz csv'yi kullanalım
    else:
        print(f"Hata: {target_input} geçerli bir dosya veya klasör değil!")
        sys.exit(1)
        
    print(f"İşlenecek dosya: {base_csv_path}")

    combined_dir = os.path.join(target_dir, 'combined')
    os.makedirs(combined_dir, exist_ok=True)
    
    combined_csv_path = os.path.join(combined_dir, 'combined_filtered.csv')
    
    # Filtreleri başlat
    kf = LinearKalmanFilter(measurement_noise_std=7, process_noise_std=19)
    ekf = UAVHunterEKF(dt=1.0)
    
    with open(base_csv_path, mode='r') as infile, open(combined_csv_path, mode='w', newline='') as outfile:
        reader = csv.reader(infile)
        writer = csv.writer(outfile)
        
        headers = next(reader)
        combined_headers = headers + ['Normal_Filtered_X', 'Normal_Filtered_Y', 'Normal_Filtered_Z', 
                                      'EKF_Filtered_X', 'EKF_Filtered_Y', 'EKF_Filtered_Z',
                                      'Normal_Pred_X', 'Normal_Pred_Y', 'Normal_Pred_Z',
                                      'EKF_Pred_X', 'EKF_Pred_Y', 'EKF_Pred_Z']
        writer.writerow(combined_headers)
        
        for row in reader:
            if not row:
                continue
            
            try:
                current_time = float(row[0])
                noisy_x = float(row[4])
                noisy_y = float(row[5])
                noisy_z = float(row[6])
                
                # Kalman Filter Orijinal Data Çalıştırma
                kf_x, kf_y, kf_z = kf.update(noisy_x, noisy_y, noisy_z, current_time)
                kf_pred_x, kf_pred_y, kf_pred_z = kf.predict_state_only(pred_time)
                
                # Extended Kalman Filter Çalıştırma
                ekf_x, ekf_y, ekf_z = ekf.update(noisy_x, noisy_y, noisy_z, current_time)
                ekf_pred_x, ekf_pred_y, ekf_pred_z = ekf.predict_state_only(pred_time)
                
                new_row = row + [
                    f"{kf_x:.4f}", f"{kf_y:.4f}", f"{kf_z:.4f}",
                    f"{ekf_x:.4f}", f"{ekf_y:.4f}", f"{ekf_z:.4f}",
                    f"{kf_pred_x:.4f}", f"{kf_pred_y:.4f}", f"{kf_pred_z:.4f}",
                    f"{ekf_pred_x:.4f}", f"{ekf_pred_y:.4f}", f"{ekf_pred_z:.4f}"
                ]
                writer.writerow(new_row)
            except ValueError:
                continue
                
    print(f"İşlem tamamlandı. Sonuçlar {combined_csv_path} dosyasına kaydedildi.")

if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='Base CSV verilerini hem LKF hem de EKF ile işler.')
    parser.add_argument('target_dir', type=str, help='İşlenecek test log klasörünün yolu (örneğin: ~/uav_project_ws/logs/test/test_log_2026...)')
    parser.add_argument('--pred-time', type=float, default=2.0, help='İleriye dönük tahmin süresi (varsayılan: 2.0 saniye)')
    args = parser.parse_args()
    
    target_path = os.path.expanduser(args.target_dir)
    process_test_directory(target_path, args.pred_time)
