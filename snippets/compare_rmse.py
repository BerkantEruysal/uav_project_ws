#!/usr/bin/env python3

import csv
import sys
import math
import argparse
import os

def calculate_rmse(squared_errors):
    # İlk 15 kareyi (convergence süresi) atla
    if len(squared_errors) > 15:
        squared_errors = squared_errors[15:]
        
    if not squared_errors:
        return float('inf'), float('inf'), float('inf'), float('inf')
        
    rmse = math.sqrt(sum(s[0] for s in squared_errors) / len(squared_errors))
    rmse_x = math.sqrt(sum(s[1] for s in squared_errors) / len(squared_errors))
    rmse_y = math.sqrt(sum(s[2] for s in squared_errors) / len(squared_errors))
    rmse_z = math.sqrt(sum(s[3] for s in squared_errors) / len(squared_errors))
    
    return rmse, rmse_x, rmse_y, rmse_z

def main():
    parser = argparse.ArgumentParser(description="Compare LKF and EKF performances using a CSV log file.")
    parser.add_argument("csv_path", type=str, help="Path to the combined CSV file")
    
    args = parser.parse_args()
    
    if not os.path.exists(args.csv_path):
        print(f"Hata: Belirtilen dosya bulunamadı -> {args.csv_path}")
        sys.exit(1)
        
    ekf_sq_errors = []
    normal_sq_errors = []
    
    with open(args.csv_path, mode='r') as infile:
        reader = csv.DictReader(infile)
        for row in reader:
            try:
                # Gerçek değerler
                true_x = float(row['True_X'])
                true_y = float(row['True_Y'])
                true_z = float(row['True_Z'])
                
                # EKF tahmin edilen değerler
                ekf_x = float(row['EKF_Filtered_X'])
                ekf_y = float(row['EKF_Filtered_Y'])
                ekf_z = float(row['EKF_Filtered_Z'])
                
                # Standart KF (Lineer) tahmin edilen değerler
                lkf_x = float(row['Normal_Filtered_X'])
                lkf_y = float(row['Normal_Filtered_Y'])
                lkf_z = float(row['Normal_Filtered_Z'])
                
                # EKF Karesel Hata Hesaplaması
                ekf_sq_x = (ekf_x - true_x)**2
                ekf_sq_y = (ekf_y - true_y)**2
                ekf_sq_z = (ekf_z - true_z)**2
                # Z ekseni RMSE hesabında 0.2 katsayısı ile ağırlıklandırıyoruz
                ekf_sq_total = ekf_sq_x + ekf_sq_y + 0.2 * ekf_sq_z
                ekf_sq_errors.append((ekf_sq_total, ekf_sq_x, ekf_sq_y, ekf_sq_z))
                
                # Lineer KF Karesel Hata Hesaplaması
                lkf_sq_x = (lkf_x - true_x)**2
                lkf_sq_y = (lkf_y - true_y)**2
                lkf_sq_z = (lkf_z - true_z)**2
                # Aynı şekilde LKF için Z eksenini 0.2 ile çarpıyoruz
                lkf_sq_total = lkf_sq_x + lkf_sq_y + 0.2 * lkf_sq_z
                normal_sq_errors.append((lkf_sq_total, lkf_sq_x, lkf_sq_y, lkf_sq_z))
                
            except (ValueError, KeyError):
                continue
                
    ekf_rmse, ekf_rmse_x, ekf_rmse_y, ekf_rmse_z = calculate_rmse(ekf_sq_errors)
    lkf_rmse, lkf_rmse_x, lkf_rmse_y, lkf_rmse_z = calculate_rmse(normal_sq_errors)
    
    print("="*50)
    print("🌟 FİLTRE PERFORMANS KARŞILAŞTIRMASI 🌟")
    print(f"📁 Dosya: {args.csv_path}")
    print("="*50)
    
    print("\n[ Extended Kalman Filter (EKF) RMSE ]")
    print(f"  Toplam (Ağırlıklı): {ekf_rmse:.4f}")
    print(f"  X-ekseni:           {ekf_rmse_x:.4f}")
    print(f"  Y-ekseni:           {ekf_rmse_y:.4f}")
    print(f"  Z-ekseni:           {ekf_rmse_z:.4f}")
    
    print("\n[ Lineer Kalman Filter (LKF) RMSE ]")
    print(f"  Toplam (Ağırlıklı): {lkf_rmse:.4f}")
    print(f"  X-ekseni:           {lkf_rmse_x:.4f}")
    print(f"  Y-ekseni:           {lkf_rmse_y:.4f}")
    print(f"  Z-ekseni:           {lkf_rmse_z:.4f}")
    
    print("\n[ İyileşme / Fark (LKF - EKF) ]")
    print("  (Pozitif değerler EKF'nin daha iyi olduğunu gösterir)")
    print(f"  Toplam (Ağırlıklı): {lkf_rmse - ekf_rmse:+.4f}")
    print(f"  X-ekseni:           {lkf_rmse_x - ekf_rmse_x:+.4f}")
    print(f"  Y-ekseni:           {lkf_rmse_y - ekf_rmse_y:+.4f}")
    print(f"  Z-ekseni:           {lkf_rmse_z - ekf_rmse_z:+.4f}")
    print("="*50)

if __name__ == '__main__':
    main()
