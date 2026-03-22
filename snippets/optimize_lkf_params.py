#!/usr/bin/env python3

import os
import csv
import sys
import math
import numpy as np
import itertools
from concurrent.futures import ProcessPoolExecutor, as_completed

sys.path.insert(0, os.path.join(os.path.expanduser('~'), 'uav_project_ws', 'src', 'estimator_utils'))
from estimator_utils.kalman_filter import LinearKalmanFilter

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

def evaluate_lkf_worker(params):
    data, process_noise_std, measurement_noise_std = params
    
    lkf = LinearKalmanFilter(process_noise_std=process_noise_std, measurement_noise_std=measurement_noise_std, dt=1.0)
    
    squared_errors = []
    for row in data:
        lkf_x, lkf_y, lkf_z = lkf.update(row['noisy_x'], row['noisy_y'], row['noisy_z'], row['time'])
        
        if lkf.is_initialized:
            sq_err_x = (lkf_x - row['true_x'])**2
            sq_err_y = (lkf_y - row['true_y'])**2
            sq_err_z = (lkf_z - row['true_z'])**2
            sq_err = sq_err_x + sq_err_y + 0.2 * sq_err_z
            squared_errors.append((sq_err, sq_err_x, sq_err_y, sq_err_z))
    
    if len(squared_errors) > 15:
        squared_errors = squared_errors[15:]
    
    if squared_errors:
        rmse = math.sqrt(sum(s[0] for s in squared_errors) / len(squared_errors))
        rmse_x = math.sqrt(sum(s[1] for s in squared_errors) / len(squared_errors))
        rmse_y = math.sqrt(sum(s[2] for s in squared_errors) / len(squared_errors))
        rmse_z = math.sqrt(sum(s[3] for s in squared_errors) / len(squared_errors))
    else:
        rmse = rmse_x = rmse_y = rmse_z = float('inf')
    
    return {
        'process_noise_std': process_noise_std, 
        'measurement_noise_std': measurement_noise_std, 
        'rmse': rmse,
        'rmse_x': rmse_x, 'rmse_y': rmse_y, 'rmse_z': rmse_z
    }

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
    process_noise_std_vals = [0.1, 0.5, 1.0, 2.0, 5.0, 10.0, 15.0, 20.0, 30.0]
    measurement_noise_std_vals = [1.0, 2.0, 5.0, 10.0, 15.0, 20.0, 30.0, 40.0, 50.0]
    
    raw_combinations = list(itertools.product(process_noise_std_vals, measurement_noise_std_vals))
    print(f"Total combinations to test: {len(raw_combinations)}")
    
    worker_args = [(data, *comb) for comb in raw_combinations]
    
    results = []
    completed = 0
    total = len(worker_args)
    
    print("Optimization started using Multiprocessing...")
    
    with ProcessPoolExecutor() as executor:
        futures = {executor.submit(evaluate_lkf_worker, arg): arg for arg in worker_args}
        
        for future in as_completed(futures):
            try:
                res = future.result()
                results.append(res)
                completed += 1
                
                if completed % 20 == 0 or completed == total:
                    print(f"Progress: {completed}/{total}")
                    
            except Exception as exc:
                print(f"Combination generated an exception: {exc}")

    results.sort(key=lambda x: x['rmse'])
    
    print("\n--- TOP 10 OPTIMAL PARAMETER SETS FOR LINEAR KALMAN FILTER ---")
    print(f"{'Process_Std':<12} | {'Meas_Std':<10} | {'RMSE':<10} | {'RMSE_X':<10} | {'RMSE_Y':<10} | {'RMSE_Z':<10}")
    print("-" * 75)
    for res in results[:10]:
        print(f"{res['process_noise_std']:<12.1f} | {res['measurement_noise_std']:<10.1f} | {res['rmse']:<10.4f} | {res['rmse_x']:<10.4f} | {res['rmse_y']:<10.4f} | {res['rmse_z']:<10.4f}")

if __name__ == '__main__':
    main()
