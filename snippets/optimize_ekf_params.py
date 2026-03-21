#!/usr/bin/env python3

import os
import csv
import sys
import math
import numpy as np
import itertools
import json
import glob

sys.path.append(os.path.join(os.path.expanduser('~'), 'uav_project_ws', 'src', 'estimator_utils'))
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

def evaluate_ekf(data, r_xy, r_z, q_base, q_v, q_yaw_rate):
    ekf = UAVHunterEKF(dt=1.0)
    # Update hardcoded parameters
    ekf.R = np.diag([r_xy**2, r_xy**2, r_z**2])
    ekf.Q = np.eye(7) * q_base
    ekf.Q[2, 2] = q_v
    ekf.Q[4, 4] = q_yaw_rate
    
    squared_errors = []
    for row in data:
        # Run EKF
        ekf_x, ekf_y, ekf_z = ekf.update(row['noisy_x'], row['noisy_y'], row['noisy_z'], row['time'])
        
        # Calculate error (skip the first few steps to let the filter converge)
        if ekf.is_initialized:
            sq_err = (ekf_x - row['true_x'])**2 + (ekf_y - row['true_y'])**2 + (ekf_z - row['true_z'])**2
            squared_errors.append(sq_err)
    
    if len(squared_errors) > 5:
        # Skip the first 5 frames to allow convergence
        squared_errors = squared_errors[5:]
    
    rmse = math.sqrt(sum(squared_errors) / len(squared_errors)) if squared_errors else float('inf')
    return rmse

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
        'RMSE': best_params['rmse']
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
    
    # Define parameter grid
    r_xy_vals = [5.0, 10.0, 15.0]
    r_z_vals = [10.0, 15.0, 20.0]
    q_base_vals = [0.01, 0.1, 1.0]
    q_v_vals = [0.5, 2.0, 5.0]
    q_yaw_rate_vals = [0.1, 0.5, 2.0]
    
    combinations = list(itertools.product(r_xy_vals, r_z_vals, q_base_vals, q_v_vals, q_yaw_rate_vals))
    print(f"Total combinations to test: {len(combinations)}")
    
    results = []
    for i, (r_xy, r_z, q_base, q_v, q_yaw) in enumerate(combinations):
        rmse = evaluate_ekf(data, r_xy, r_z, q_base, q_v, q_yaw)
        results.append({
            'r_xy': r_xy, 'r_z': r_z, 'q_base': q_base, 'q_v': q_v, 'q_yaw': q_yaw, 'rmse': rmse
        })
        if (i+1) % 20 == 0:
            print(f"Progress: {i+1}/{len(combinations)}")
            
    # Sort results by RMSE (lowest is best)
    results.sort(key=lambda x: x['rmse'])
    
    print("\\n--- TOP 10 OPTIMAL PARAMETER SETS ---")
    print(f"{'R_xy':<8} | {'R_z':<8} | {'Q_base':<8} | {'Q_v':<8} | {'Q_yaw':<8} | {'RMSE':<10}")
    print("-" * 65)
    for res in results[:10]:
        print(f"{res['r_xy']:<8.1f} | {res['r_z']:<8.1f} | {res['q_base']:<8.2f} | {res['q_v']:<8.1f} | {res['q_yaw']:<8.1f} | {res['rmse']:<10.4f}")
        
    save_optimized_params(results[0])

if __name__ == '__main__':
    main()
