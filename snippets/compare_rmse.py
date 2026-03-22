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
    parser.add_argument("--pred-time", type=float, default=2.0, help="Değerlendirme yapılacak tahmin süresi dt_pred (varsayılan: 2.0)")
    
    args = parser.parse_args()
    
    if not os.path.exists(args.csv_path):
        print(f"Hata: Belirtilen dosya bulunamadı -> {args.csv_path}")
        sys.exit(1)
        
    ekf_sq_errors = []
    normal_sq_errors = []
    
    ekf_pred_sq_errors = []
    normal_pred_sq_errors = []
    
    rows = []
    with open(args.csv_path, mode='r') as infile:
        reader = csv.DictReader(infile)
        for row in reader:
            rows.append(row)
            
    if not rows:
        print("Hata: CSV dosyası boş.")
        sys.exit(1)
        
    time_col = list(rows[0].keys())[0]  # Timestamp sütunu genelde ilk sütun olur
    
    for i, row in enumerate(rows):
        try:
            current_time = float(row[time_col])
            
            # Gerçek değerler
            true_x = float(row['True_X'])
            true_y = float(row['True_Y'])
            true_z = float(row['True_Z'])
            
            # EKF tahmin edilen değerler (Anlık / Filtering)
            ekf_x = float(row['EKF_Filtered_X'])
            ekf_y = float(row['EKF_Filtered_Y'])
            ekf_z = float(row['EKF_Filtered_Z'])
            
            # Standart KF (Lineer) tahmin edilen değerler (Anlık / Filtering)
            lkf_x = float(row['Normal_Filtered_X'])
            lkf_y = float(row['Normal_Filtered_Y'])
            lkf_z = float(row['Normal_Filtered_Z'])
            
            # EKF Karesel Hata Hesaplaması
            ekf_sq_x = (ekf_x - true_x)**2
            ekf_sq_y = (ekf_y - true_y)**2
            ekf_sq_z = (ekf_z - true_z)**2
            ekf_sq_total = ekf_sq_x + ekf_sq_y + 0.2 * ekf_sq_z
            ekf_sq_errors.append((ekf_sq_total, ekf_sq_x, ekf_sq_y, ekf_sq_z))
            
            # Lineer KF Karesel Hata Hesaplaması
            lkf_sq_x = (lkf_x - true_x)**2
            lkf_sq_y = (lkf_y - true_y)**2
            lkf_sq_z = (lkf_z - true_z)**2
            lkf_sq_total = lkf_sq_x + lkf_sq_y + 0.2 * lkf_sq_z
            normal_sq_errors.append((lkf_sq_total, lkf_sq_x, lkf_sq_y, lkf_sq_z))
            
            # --- PREDICTION YETENEĞİNİ DEĞERLENDİRME ---
            if 'EKF_Pred_X' in row and row['EKF_Pred_X']:
                ekf_px = float(row['EKF_Pred_X'])
                ekf_py = float(row['EKF_Pred_Y'])
                ekf_pz = float(row['EKF_Pred_Z'])
                
                lkf_px = float(row['Normal_Pred_X'])
                lkf_py = float(row['Normal_Pred_Y'])
                lkf_pz = float(row['Normal_Pred_Z'])
                
                target_time = current_time + args.pred_time
                best_j = -1
                min_time_diff = float('inf')
                
                # Sadece i'den sonrasına bakıp hedef zamana en yakın anı bul
                for j in range(i + 1, len(rows)):
                    future_time = float(rows[j][time_col])
                    diff = abs(future_time - target_time)
                    if diff < min_time_diff:
                        min_time_diff = diff
                        best_j = j
                    elif future_time > target_time + 0.5:
                        break # Uzaklaşıyoruz
                        
                # Sapma kabul edilebilir sınırlardaysa (örn 0.5 saniye) hesapla
                if best_j != -1 and min_time_diff < 0.5:
                    future_row = rows[best_j]
                    future_true_x = float(future_row['True_X'])
                    future_true_y = float(future_row['True_Y'])
                    future_true_z = float(future_row['True_Z'])
                    
                    ekf_p_sq_x = (ekf_px - future_true_x)**2
                    ekf_p_sq_y = (ekf_py - future_true_y)**2
                    ekf_p_sq_z = (ekf_pz - future_true_z)**2
                    ekf_p_sq_total = ekf_p_sq_x + ekf_p_sq_y + 0.2 * ekf_p_sq_z
                    ekf_pred_sq_errors.append((ekf_p_sq_total, ekf_p_sq_x, ekf_p_sq_y, ekf_p_sq_z))
                    
                    lkf_p_sq_x = (lkf_px - future_true_x)**2
                    lkf_p_sq_y = (lkf_py - future_true_y)**2
                    lkf_p_sq_z = (lkf_pz - future_true_z)**2
                    lkf_p_sq_total = lkf_p_sq_x + lkf_p_sq_y + 0.2 * lkf_p_sq_z
                    normal_pred_sq_errors.append((lkf_p_sq_total, lkf_p_sq_x, lkf_p_sq_y, lkf_p_sq_z))
            
        except (ValueError, KeyError):
            continue
            
    ekf_rmse, ekf_rmse_x, ekf_rmse_y, ekf_rmse_z = calculate_rmse(ekf_sq_errors)
    lkf_rmse, lkf_rmse_x, lkf_rmse_y, lkf_rmse_z = calculate_rmse(normal_sq_errors)
    
    ekf_p_rmse, ekf_p_rmse_x, ekf_p_rmse_y, ekf_p_rmse_z = calculate_rmse(ekf_pred_sq_errors)
    lkf_p_rmse, lkf_p_rmse_x, lkf_p_rmse_y, lkf_p_rmse_z = calculate_rmse(normal_pred_sq_errors)
    
    print("="*50)
    print("🌟 FİLTRE VE TAHMİN PERFORMANS KARŞILAŞTIRMASI 🌟")
    print(f"📁 Dosya: {args.csv_path}")
    print("="*50)
    
    print("\n--- 1. ANLIK FİLTRELEME (FILTERING) BAŞARISI (Şimdiki Zaman) ---")
    
    print("\n[ Extended Kalman Filter (EKF) Filtering RMSE ]")
    print(f"  Toplam (Ağırlıklı): {ekf_rmse:.4f}")
    print(f"  X-ekseni:           {ekf_rmse_x:.4f}")
    print(f"  Y-ekseni:           {ekf_rmse_y:.4f}")
    print(f"  Z-ekseni:           {ekf_rmse_z:.4f}")
    
    print("\n[ Lineer Kalman Filter (LKF) Filtering RMSE ]")
    print(f"  Toplam (Ağırlıklı): {lkf_rmse:.4f}")
    print(f"  X-ekseni:           {lkf_rmse_x:.4f}")
    print(f"  Y-ekseni:           {lkf_rmse_y:.4f}")
    print(f"  Z-ekseni:           {lkf_rmse_z:.4f}")
    
    print("\n[ İyileşme / Fark (LKF - EKF) (Pozitif ise EKF daha iyi) ]")
    print(f"  Toplam (Ağırlıklı): {lkf_rmse - ekf_rmse:+.4f}")
    print(f"  X-ekseni:           {lkf_rmse_x - ekf_rmse_x:+.4f}")
    print(f"  Y-ekseni:           {lkf_rmse_y - ekf_rmse_y:+.4f}")
    print(f"  Z-ekseni:           {lkf_rmse_z - ekf_rmse_z:+.4f}")
    
    if ekf_pred_sq_errors:
        print("\n\n" + "-"*50)
        print(f"--- 2. GELECEK TAHMİNİ (PREDICTION) BAŞARISI (+{args.pred_time}sn Sonraki Zaman) ---")
        
        print("\n[ Extended Kalman Filter (EKF) Prediction RMSE ]")
        print(f"  Toplam (Ağırlıklı): {ekf_p_rmse:.4f}")
        print(f"  X-ekseni:           {ekf_p_rmse_x:.4f}")
        print(f"  Y-ekseni:           {ekf_p_rmse_y:.4f}")
        print(f"  Z-ekseni:           {ekf_p_rmse_z:.4f}")
        
        print("\n[ Lineer Kalman Filter (LKF) Prediction RMSE ]")
        print(f"  Toplam (Ağırlıklı): {lkf_p_rmse:.4f}")
        print(f"  X-ekseni:           {lkf_p_rmse_x:.4f}")
        print(f"  Y-ekseni:           {lkf_p_rmse_y:.4f}")
        print(f"  Z-ekseni:           {lkf_p_rmse_z:.4f}")
        
        print("\n[ İyileşme / Fark (LKF - EKF) (Pozitif ise EKF daha iyi) ]")
        print(f"  Toplam (Ağırlıklı): {lkf_p_rmse - ekf_p_rmse:+.4f}")
        print(f"  X-ekseni:           {lkf_p_rmse_x - ekf_p_rmse_x:+.4f}")
        print(f"  Y-ekseni:           {lkf_p_rmse_y - ekf_p_rmse_y:+.4f}")
        print(f"  Z-ekseni:           {lkf_p_rmse_z - ekf_p_rmse_z:+.4f}")
        
    print("="*50)

if __name__ == '__main__':
    main()
