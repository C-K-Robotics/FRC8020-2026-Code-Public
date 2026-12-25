#!/usr/bin/python3
import numpy as np
from scipy.linalg import lstsq
import casadi as ca
import matplotlib.pyplot as plt
from matplotlib import cm, colors


# User-defined parameters
DISTANCE_AND_RPM_COMPENSATION_DATA = {
    "DISTANCE": [1.66, 1.99, 2.27, 2.51, 2.75, 3.0, 3.42, 3.8, 4.06, 4.21, 4.57, 4.82, 5.12, 5.31],
    "RPM":      [0, 30, 40, 80, 100, 100, 170, 170, 240, 280, 280, 280, 300, 300],
}

def find_RPM_compensation_curve(distance_list, rpm_compensation_list):
    distance_array = np.array(distance_list)
    rpm_compensation_array = np.array(rpm_compensation_list)

    if len(distance_array) != len(rpm_compensation_array):
        raise ValueError("Distance and RPM compensation lists must have the same length.")

    # Construct the design matrices Ax and Ay for linear and quadratic terms respectively
    A = np.column_stack([
        np.ones_like(distance_array),
        distance_array,
        distance_array**2,
        distance_array**3,
    ])

    # Solve the linear least squares problem
    C, residues, rank, s = lstsq(A, rpm_compensation_array)

    # Calculate RSME and R²
    stats = calculate_RSME_and_R_squared(C, A, rpm_compensation_array, residues)

    x_sampled = np.linspace(min(distance_array), max(distance_array), 30)

    return {
        "SHOOTER_RPM_COMPENSATION_COEFFS": C,
        "DISTANCE": distance_array,
        "RPM_COMPENSATION": rpm_compensation_array,
        "STATS": stats,
        "DISTANCE_SAMPLED": x_sampled,
        "RPM_COMPENSATION_SAMPLED": C[0] + C[1] * x_sampled + C[2] * x_sampled**2 + C[3] * x_sampled**3,
    }

def calculate_RSME_and_R_squared(C, A, y, residues):
    n = len(y)
    
    # 1. Handle cases where lstsq doesn't return residues (empty array)
    # or ensure it's treated as a float if it's a 1-element array
    if np.size(residues) > 0:
        ss_res = np.atleast_1d(residues)[0]
    else:
        # Manually calculate Sum of Squared Errors if residues is empty
        # This happens if A is rank-deficient or square
        ss_res = np.sum((y - A @ C)**2)
    
    # 2. Calculate Metrics
    rmse = np.sqrt(ss_res / n)
    ss_tot = np.sum((y - np.mean(y))**2)
    
    # Avoid division by zero if y has no variance
    r_squared = 1 - (ss_res / ss_tot) if ss_tot != 0 else 0.0
    
    return {"RMSE": rmse, "R_SQUARED": r_squared}

def print_number_list_results_with_csv_format(list):
    return "[{}]".format(", ".join([f"{x}" for x in list]))

if __name__ == "__main__":
    sol = find_RPM_compensation_curve(DISTANCE_AND_RPM_COMPENSATION_DATA["DISTANCE"], DISTANCE_AND_RPM_COMPENSATION_DATA["RPM"])

    C = sol['SHOOTER_RPM_COMPENSATION_COEFFS']
    DISTANCE = sol["DISTANCE"]
    RPM = sol["RPM_COMPENSATION"]
    RSME = sol['STATS']['RMSE']
    R_SQUARED = sol['STATS']['R_SQUARED']

    print(f"\nResults:")
    print(f"SHOOTER_RPM_COMPENSATION_COEFFS: {print_number_list_results_with_csv_format(C)}, RSME={RSME}, R²={R_SQUARED}")

    # Plots
    fig, ax = plt.subplots(1, 1, figsize=(15, 8))

    ax.scatter(DISTANCE, RPM, c="r", label="calibration data")
    ax.plot(sol["DISTANCE_SAMPLED"], sol["RPM_COMPENSATION_SAMPLED"], c="b", label="fitted curve")
    ax.grid(True, linestyle=':', alpha=0.6)
    ax.legend(loc="lower right")

    ax.set_title("Distance vs. RPM Compensation", fontsize=12, fontweight='bold')

    ax.set_xlabel("Shooter Distance (m)")
    ax.set_ylabel("Shooter Speed Compensation (RPM)")

    plt.show()
