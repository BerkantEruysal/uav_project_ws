#!/usr/bin/env python3

import os
import csv
import sys
import math
import numpy as np
import itertools
import json
import glob
from concurrent.futures import ProcessPoolExecutor, as_completed

sys.path.insert(0, os.path.join(os.path.expanduser('~'), 'uav_project_ws', 'src', 'estimator_utils'))
from estimator_utils.extended_kalman_filter import UAVHunterEKF

def load_data(csv_path):
    data = []
    with open(csv_path, mode='r') as infile:
        reader = csv.DictReader(infile)
        for row in reader:
            try:
                data.append({
                    'time': float(row['Timestamp']),
                    'true_x': float(row['True_X']),
                    'true_y': float(row['True_Y']),
                    'true_z': float(row['True_Z']),
                    'noisy_x': float(row['Noisy_X']),
                    'noisy_y': float(row['Noisy_Y']),
                    'noisy_z': float(row['Noisy_Z'])
                })
            except (ValueError, KeyError):
                continue
    return data

def evaluate_ekf_worker(params):
    """
    Multiprocessing için yardımcı fonksiyon. Parametreleri çözer ve EKF'yi çalıştırır.
    """
    data, r_xy, r_z, q_base, q_v, q_yaw_rate = params
    
    ekf = UAVHunterEKF(dt=1.0)
    # Parametreleri güncelle
    ekf.R = np.diag([r_xy**2, r_xy**2, r_z**2])
    ekf.q_base = q_base
    ekf.q_v = q_v
    ekf.q_yaw_rate = q_yaw_rate
    
    squared_errors = []
    for row in data:
        # EKF'yi çalıştır
        ekf_x, ekf_y, ekf_z = ekf.update(row['noisy_x'], row['noisy_y'], row['noisy_z'], row['time'])
        
        if ekf.is_initialized:
            # Z eksenini 0.2 katsayısı ile baskılıyoruz. Optimizasyon ağırlığını XY düzlemine (avlanma için) veriyoruz.
            sq_err_x = (ekf_x - row['true_x'])**2
            sq_err_y = (ekf_y - row['true_y'])**2
            sq_err_z = (ekf_z - row['true_z'])**2
            sq_err = sq_err_x + sq_err_y + 0.2 * sq_err_z
            squared_errors.append((sq_err, sq_err_x, sq_err_y, sq_err_z))
    
    # İlk 15 kareyi (convergence süresi) atla
    if len(squared_errors) > 15:
        squared_errors = squared_errors[15:]
    
    if squared_errors:
        rmse = math.sqrt(sum(s[0] for s in squared_errors) / len(squared_errors))
        rmse_x = math.sqrt(sum(s[1] for s in squared_errors) / len(squared_errors))
        rmse_y = math.sqrt(sum(s[2] for s in squared_errors) / len(squared_errors))
        rmse_z = math.sqrt(sum(s[3] for s in squared_errors) / len(squared_errors))
    else:
        rmse = rmse_x = rmse_y = rmse_z = float('inf')
    
    # Sonucu sözlük olarak döndür
    return {
        'r_xy': r_xy, 'r_z': r_z, 'q_base': q_base, 'q_v': q_v, 'q_yaw': q_yaw_rate, 'rmse': rmse,
        'rmse_x': rmse_x, 'rmse_y': rmse_y, 'rmse_z': rmse_z
    }

def save_optimized_params(best_params):
    params_dir = os.path.expanduser('~/uav_project_ws/config/ekf_params')
    os.makedirs(params_dir, exist_ok=True)
    
    files = glob.glob(os.path.join(params_dir, 'ekf_params_*.json'))
    max_idx = 0
    for f in files:
        base = os.path.basename(f)
        try:
            num = int(base.replace('ekf_params_', '').replace('.json', ''))
            if num > max_idx:
                max_idx = num
        except ValueError:
            pass
            
    next_idx = max_idx + 1
    new_filename = f"ekf_params_{next_idx:03d}.json"
    new_filepath = os.path.join(params_dir, new_filename)
    
    param_dict = {
        'R_xy': best_params['r_xy'],
        'R_z': best_params['r_z'],
        'Q_base': best_params['q_base'],
        'Q_v': best_params['q_v'],
        'Q_yaw': best_params['q_yaw'],
        'RMSE': best_params['rmse'],
        'RMSE_X': best_params['rmse_x'],
        'RMSE_Y': best_params['rmse_y'],
        'RMSE_Z': best_params['rmse_z']
    }
    
    with open(new_filepath, 'w') as f:
        json.dump(param_dict, f, indent=4)
    print(f"\n[+] Optimum parameters saved to: {new_filepath}")

def main():
    if len(sys.argv) > 1:
        base_csv_path = sys.argv[1]
    else:
        base_csv_path = os.path.expanduser('~/uav_project_ws/logs/test/combined/combined_filtered.csv')
    
    if not os.path.exists(base_csv_path):
        print(f"Error: Dataset {base_csv_path} not found.")
        sys.exit(1)
        
    print(f"Loading data from {base_csv_path}...")
    data = load_data(base_csv_path)
    
    # Parametre ızgarası
    r_xy_vals = [0.1, 0.5, 1.0, 2.5, 5.0, 10.0, 15.0]
    r_z_vals = [5.0, 10.0, 15.0, 20.0, 30.0]
    q_base_vals = [0.01, 0.1, 0.5, 1.0, 2.5, 5.0, 10.0]
    q_v_vals = [0.01, 0.05, 0.1, 0.5, 1.0, 5.0]
    q_yaw_rate_vals = [0.005, 0.01, 0.05, 0.1, 0.5, 2.0]
    
    raw_combinations = list(itertools.product(r_xy_vals, r_z_vals, q_base_vals, q_v_vals, q_yaw_rate_vals))
    print(f"Total combinations to test: {len(raw_combinations)}")
    
    # ProcessPoolExecutor ile çoklu işlemci kullanarak kombinasyonları çöz
    # data listesini her worker'a göndermek için paketliyoruz
    worker_args = [(data, *comb) for comb in raw_combinations]
    
    results = []
    completed = 0
    total = len(worker_args)
    
    print("Optimization started using Multiprocessing...")
    
    # Tüm işlemcileri kullanarak hesaplamayı hızlandır
    with ProcessPoolExecutor() as executor:
        # submit edilen işleri takip et
        futures = {executor.submit(evaluate_ekf_worker, arg): arg for arg in worker_args}
        
        for future in as_completed(futures):
            try:
                res = future.result()
                results.append(res)
                completed += 1
                
                # İlerlemeyi ekrana yazdır
                if completed % 500 == 0 or completed == total:
                    print(f"Progress: {completed}/{total}")
                    
            except Exception as exc:
                print(f"Combination generated an exception: {exc}")

    # RMSE'ye göre sırala (en düşük en iyi)
    results.sort(key=lambda x: x['rmse'])
    
    print("\n--- TOP 10 OPTIMAL PARAMETER SETS ---")
    print(f"{'R_xy':<8} | {'R_z':<8} | {'Q_base':<8} | {'Q_v':<8} | {'Q_yaw':<8} | {'RMSE':<10} | {'RMSE_X':<10} | {'RMSE_Y':<10} | {'RMSE_Z':<10}")
    print("-" * 105)
    for res in results[:10]:
        print(f"{res['r_xy']:<8.1f} | {res['r_z']:<8.1f} | {res['q_base']:<8.2f} | {res['q_v']:<8.1f} | {res['q_yaw']:<8.1f} | {res['rmse']:<10.4f} | {res['rmse_x']:<10.4f} | {res['rmse_y']:<10.4f} | {res['rmse_z']:<10.4f}")
        
    save_optimized_params(results[0])

if __name__ == '__main__':
    main()