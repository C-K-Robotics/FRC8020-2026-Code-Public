#!/usr/bin/python3
import numpy as np
from scipy.linalg import lstsq
import casadi as ca
import matplotlib.pyplot as plt
from matplotlib import cm, colors
import pandas as pd
from glob import glob
from pathlib import Path

from shoot_on_the_move_simulation import (
    ball_dynamics, poly_horner,
    SHOOTER_BASE_HEIGHT_METERS, SHOOTER_HOOD_LENGTH_TO_FUEL_CENTER_METERS,
    BALL_MASS_KG, BALL_RADIUS_METERS, BALL_FRONTAL_AREA,
    HUB_EDGE_LENGTH_METERS, HUB_MIN_DIAMETER_METERS, HUB_MAX_DIAMETER_METERS, HUB_SIDE_METERS, TARGET_HEIGHT_METERS,
    AIR_DENSITY_KG_PER_M3, GRAVITY_METERS_PER_S2, MAGNUS_COEFFICIENT, SPIN_FACTOR,
    HSLLIB_PATH
)

# User-defined parameters
ENABLE_PLOTS = True
FREE_VARIABLES = {
    "drag_coefficient": False,
    "magnus_coefficient": False,
    "spin_factor": False,
    "v0": False,
    "theta": False,
}
CSV_FILE_DIR = r"C:\Users\Winston\Downloads\OneDrive_2026-03-13\4 inch 5v wheel"
HORIZONTAL_MASK_METERS = 1.0
MAX_ITER_OF_SOLVER = 100                        # Some problems are just harder to solve than others, so we allow more iterations before giving up.
                                                # You can adjust this based on your needs and solver performance.

# Environmental parameters
"""
Average Drag Coefficient: 0.7035 with std dev 0.1003
Weighted Average Drag Coefficient (weighted by inverse of trajectory error): 0.7100
"""
DRAG_COEFFICIENT_INITIAL_GUESS    = 0.71    # dimensionless, typically around 0.1-0.5 for a sphere at our Reynolds numbers
MAGNUS_COEFFICIENT_INITIAL_GUESS  = 0.2     # dimensionless, varies with spin rate and Reynolds number
SPIN_FACTOR_INITIAL_GUESS         = 0.0    # Amount of backspin imparted on the ball (1.0 = pure backspin, 0.0 = no spin)
SPIN_FACTOR_MAX = 0.1
SPIN_FACTOR_MIN = -0.1

# --- near other user-defined/environment parameters ---
V0_PRIOR_SIGMA_FRAC = 0.02      # 2% allowed launch-speed deviation
THETA_PRIOR_SIGMA_DEG = 0.5     # 0.5 deg allowed launch-angle deviation
PRIOR_WEIGHT = 1.0              # weight on launch-condition priors

def find_all_trajectory_csv_files(directory):
    # Use glob to find all CSV files in the specified directory
    csv_files = glob(f"{directory}/**/*.csv", recursive=True)
    return [Path(f) for f in csv_files if Path(f).is_file()]

def find_initial_conditions_from_gravity_only_model(csv_file_path):
    # Load the CSV, please follow (t,x,y,RPM,DESIRED_ANGLE,FIT_LINEAR_VEL,FIT_ANGLE,COMPRESSION_MM) format for the header
    headers = pd.read_csv(csv_file_path, nrows=0).columns.tolist()
    try:
        rpm = float(headers[3])
        theta = float(headers[4])
        compression_mm = int(headers[7])
    except (ValueError, IndexError):
        print(f"Error reading initial conditions from file {csv_file_path}")
        return None, None

    df = pd.read_csv(csv_file_path, skipinitialspace=True)

    # Rename columns to t, x, y (adjust indices if your export has more columns)
    # Usually: Column 0 = t, Column 1 = x, Column 2 = y
    df.columns = ['t', 'x', 'y'] + list(df.columns[3:])

    # Convert to numeric (in case of 'NaN' or formatting strings)
    df[['t', 'x', 'y']] = df[['t', 'x', 'y']].apply(pd.to_numeric, errors='coerce')

    # 1. Generate some sample data
    tt = df['t'].values
    xx = df['x'].values
    yy = df['y'].values

    mask = abs(xx - xx[0]) <= HORIZONTAL_MASK_METERS  # Use only the portion of the trajectory where the ball has traveled less than X meter horizontally, to focus on the initial conditions before drag/Magnus have a large effect. Adjust this threshold as needed based on your data.
    tt = tt[mask]
    xx = xx[mask]
    yy = yy[mask]

    # Construct the design matrices Ax and Ay for linear and quadratic terms respectively
    AX = np.column_stack([
        np.ones_like(tt),     # Constant (a1)
        tt,                   # t        (a2)
    ])

    AY = np.column_stack([
        np.ones_like(tt),     # Constant (a1)
        tt,                   # t        (a2)
        tt**2,                # t^2      (a3)
    ])

    # Solve the linear least squares problem
    try:
        CX, residues_xx, rank_xx, s_xx = lstsq(AX, xx)
        CY, residues_yy, rank_yy, s_yy = lstsq(AY, yy)
    except Exception as e:
        print(f"Error solving least squares for file {csv_file_path}: {e}")
        return None, None

    effective_initial_velocity_x = CX[1]  # Coefficient of t in x(t)
    effective_initial_velocity_y = CY[1]  # Coefficient of t in y(t)
    effective_initial_velocity = np.sqrt(effective_initial_velocity_x**2 + effective_initial_velocity_y**2)
    effective_launch_angle_rad = np.arctan2(effective_initial_velocity_y, -effective_initial_velocity_x)
    effective_gravity = -2 * CY[2]  # Coefficient of t^2 in y(t) is -0.5 * g
    effective_height = CY[0]  # Coefficient of constant term in y(t) is the initial height
    effective_start_distance = CX[0]  # Coefficient of constant term in x(t) is the initial horizontal position

    initial_conditions = {
        "effective_initial_velocity": effective_initial_velocity,
        "effective_launch_angle_deg": np.degrees(effective_launch_angle_rad),
        "effective_gravity": effective_gravity,
        "effective_height": effective_height,
        "effective_start_distance": effective_start_distance,
        "rpm": rpm,
        "theta": theta,
        "compression_mm": compression_mm
    }
    # print(initial_conditions)

    info = {
        "csv_file": csv_file_path,
        "trajectory": df,
        "initial_conditions": initial_conditions
    }
    return info

def solve_ball_dynamics_coeffs(
        real_info,
        abs_tol=1e-6,
        rel_tol=1e-6):
    
    opti = ca.Opti()  # Opti modeling interface

    drag_coefficient = opti.variable()  # dimensionless, typically around 0.1-0.5 for a sphere at our Reynolds numbers
    magnus_coefficient = opti.variable()  # dimensionless
    spin_factor = opti.variable()  # dimensionless, 0.0 = no spin, 1.0 = pure topspin, -1.0 = pure bottomspin

    # Bounds for physical parameters (you can adjust these based on your knowledge of the system)
    opti.subject_to(opti.bounded(0.06, drag_coefficient, 0.8))
    opti.subject_to(opti.bounded(0.0, magnus_coefficient, 0.5))
    opti.subject_to(opti.bounded(SPIN_FACTOR_MIN, spin_factor, SPIN_FACTOR_MAX))

    # Good initial guesses matter
    opti.set_initial(drag_coefficient, DRAG_COEFFICIENT_INITIAL_GUESS)  # A reasonable starting point for a sphere in air
    opti.set_initial(magnus_coefficient, MAGNUS_COEFFICIENT_INITIAL_GUESS)
    opti.set_initial(spin_factor, SPIN_FACTOR_INITIAL_GUESS)

    if not FREE_VARIABLES["drag_coefficient"]:
        drag_coefficient = DRAG_COEFFICIENT_INITIAL_GUESS
    if not FREE_VARIABLES["magnus_coefficient"]:
        magnus_coefficient = MAGNUS_COEFFICIENT_INITIAL_GUESS
    if not FREE_VARIABLES["spin_factor"]:
        spin_factor = SPIN_FACTOR_INITIAL_GUESS

    real_trajectory = real_info["trajectory"]
    real_initial_conditions = real_info["initial_conditions"]
    real_t = real_trajectory['t'].values
    real_x = real_trajectory['x'].values
    real_z = real_trajectory['y'].values
    T = real_t[-1]
    N = len(real_t)

    # Launch-condition priors from gravity-only fit
    v0_prior = float(real_initial_conditions["effective_initial_velocity"])
    theta_prior = float(np.radians(real_initial_conditions["effective_launch_angle_deg"]))

    # NEW: solve small corrections on launch speed/angle
    v0 = opti.variable()
    theta = opti.variable()

    opti.set_initial(v0, v0_prior)
    opti.set_initial(theta, theta_prior)

    v0_sigma = V0_PRIOR_SIGMA_FRAC * max(v0_prior, 1e-3)
    theta_sigma = np.radians(THETA_PRIOR_SIGMA_DEG)

    # bounded trust region around measured launch conditions
    opti.subject_to(opti.bounded(v0_prior - 1.0 * v0_sigma, v0, v0_prior + 1.0 * v0_sigma))
    opti.subject_to(opti.bounded(theta_prior - 1.0 * theta_sigma, theta, theta_prior + 1.0 * theta_sigma))

    if not FREE_VARIABLES["v0"]:
        v0 = v0_prior

    if not FREE_VARIABLES["theta"]:
        theta = theta_prior

    rpm = real_initial_conditions["rpm"]

    U0 = -(v0 * ca.cos(theta))
    V0 = 0.0
    W0 = v0 * ca.sin(theta)

    # Spin: spin about +Y
    wy = -spin_factor * rpm * (2 * np.pi / 60.0)  # rad/s
    spin = ca.vertcat(0.0, wy, 0.0)

    # Pack parameters (constants + spin)
    par = ca.vertcat(
        BALL_MASS_KG,
        AIR_DENSITY_KG_PER_M3,
        drag_coefficient,
        BALL_FRONTAL_AREA,
        magnus_coefficient,
        BALL_RADIUS_METERS,
        GRAVITY_METERS_PER_S2,
        spin[0], spin[1], spin[2]
    )

    f_ball = ball_dynamics()
    x = ca.MX.sym("x", 6)
    p = ca.MX.sym("p", 10)
    t = ca.MX.sym("t")
    xdot_scaled = t * f_ball(x, p)
    dae_scaled = {"x": x, "p": ca.vertcat(t, p), "ode": xdot_scaled}

    # Use tighter integrator tolerances to reduce the small numerical mismatches
    F = ca.integrator("F", "cvodes", dae_scaled, 0.0, np.linspace(0, 1, N).tolist(),
                      {"abstol": abs_tol, "reltol": rel_tol})

    x0 = ca.vertcat(real_x[0], 0.0, real_z[0], U0, V0, W0)

    # Single-shooting dependent on rpm and theta (symbolic)
    res = F(x0=x0, p=ca.vertcat(T, par))
    X = res["xf"]

    # Terminal constraints: close to real trajectory at all time steps
    # Create a CasADi interpolant from the measured x->z data and evaluate it at the simulated X positions
    # (ca.interpolant returns a CasADi function that can be evaluated on MX/DM)
    # try:
    #     interpolant_z = ca.interpolant("interp_z", "linear", [-real_x], real_z)
    #     interpolated_z = interpolant_z(-X[0, :])
    #     pos_error_z = X[2, :] - interpolated_z
    # except Exception as e:
    #     print(f"Error creating interpolant for file {real_info['csv_file']}: {e}")
    #     return {
    #         "ok": False
    #     }

    # # Minimize the sum of squared residuals
    # obj = ca.sumsqr(pos_error_z)
    # opti.minimize(1000.0*obj)

    # Compare simulated trajectory directly against measured samples (time-indexed)
    sim_x = X[0, :]
    sim_z = X[2, :]

    # Measured arrays as CasADi DM row vectors for broadcasting
    meas_x = ca.DM(real_x).T
    meas_z = ca.DM(real_z).T
    t_row = ca.DM(real_t).T

    # Early-flight weighting (launch characterization)
    lambda_time = 2.0
    w_t = ca.exp(-lambda_time * t_row)

    # Axis scaling (tune if needed)
    sigma_x = 0.02  # meters
    sigma_z = 0.02  # meters

    res_x = (sim_x - meas_x) / sigma_x
    res_z = (sim_z - meas_z) / sigma_z

    # NEW: soft priors for launch-condition correction
    prior_term = ((v0 - v0_prior) / v0_sigma)**2 + ((theta - theta_prior) / theta_sigma)**2

    obj = ca.sum2(w_t * (res_x**2 + res_z**2)) + PRIOR_WEIGHT * prior_term
    opti.minimize(obj)


    solver_options = {
        # "ipopt.ma86_order": "metis",
        # "ipopt.linear_solver": "ma86",
        "ipopt.linear_solver": "ma57",
        "ipopt.hsllib": HSLLIB_PATH,
        "ipopt.max_iter": MAX_ITER_OF_SOLVER
    }

    if HSLLIB_PATH == "": # If no HSL library specified, use default linear solver (which may be less efficient but doesn't require setup)
        solver_options["ipopt.linear_solver"] = "mumps"

    opti.solver("ipopt", solver_options)
    try:
        sol = opti.solve()
    except RuntimeError as e:
        stats = opti.stats()
        status = stats.get("return_status", "unknown")
        print("Solve failed, return_status:", status)

        # dump the latest iterate (what IPOPT had when it gave up)
        print("debug drag_coefficient:", float(opti.debug.value(drag_coefficient)))
        print("debug magnus_coefficient:", float(opti.debug.value(magnus_coefficient)))
        print("debug spin_factor:", float(opti.debug.value(spin_factor)))
        print("debug T:", float(opti.debug.value(T)))
        print("debug v0:", float(opti.debug.value(v0)))
        print("debug theta_deg:", float(np.degrees(opti.debug.value(theta))))

        # check how far from target at the last iterate
        X_dbg = opti.debug.value(X)
        # X_dbg is numeric now; shape may be (6,N) or (N,6) depending on how you store it
        if X_dbg.shape[0] == 6:
            xT, yT, zT, vzT = X_dbg[0, -1], X_dbg[1, -1], X_dbg[2, -1], X_dbg[5, -1]
        else:
            xT, yT, zT, vzT = X_dbg[-1, 0], X_dbg[-1, 1], X_dbg[-1, 2], X_dbg[-1, 5]
        print(f"debug terminal: x={xT:.3f}, y={yT:.3f}, z={zT:.3f}, vz={vzT:.3f}")

        # print constraint violations (you already do this; it’s the best first-line tool)
        opti.debug.show_infeasibilities(1e-6)

        # Return a consistent shape so callers can safely branch on `ok`.
        return {
            "ok": False,
            "status": status,
            "drag": float(opti.debug.value(drag_coefficient)),
            "magnus": float(np.degrees(opti.debug.value(magnus_coefficient))),
            "spin_factor": float(opti.debug.value(spin_factor)),
            "v0": float(opti.debug.value(v0)),
            "theta_deg": float(np.degrees(opti.debug.value(theta))),
            "T": float(opti.debug.value(T))
        }

    return {
        "ok": True,
        "status": "Solve_Succeeded",
        "drag": float(sol.value(drag_coefficient)),
        "magnus": float(sol.value(magnus_coefficient)),
        "spin_factor": float(sol.value(spin_factor)),
        "v0": float(sol.value(v0)),
        "theta_deg": float(np.degrees(sol.value(theta))),
        "magnus*spin_factor": float(sol.value(magnus_coefficient) * sol.value(spin_factor)),
        "T": T,
        "error": float(sol.value(ca.sqrt(obj))),
        "traj": np.array(sol.value(X)).T,
    }

def find_velocity_mapping_RPS_to_MPS(rpm_list, linear_vel_list, angle_list):
    rps_array = np.array(rpm_list) / 60.0
    vel_array = np.array(linear_vel_list)
    angle_array = np.array(angle_list)
    C, stats = polyfit_2nd_order(
        xx=rps_array,  # rps
        yy=angle_array,  # deg
        zz=vel_array,  # m/s
    )
    CINV, stats_inv = polyfit_2nd_order(
        xx=vel_array,  # m/s
        yy=angle_array,  # deg
        zz=rps_array   # rps
    )

    rpm_sampled, theta_sampled, vel_sampled = evaluate_poly2(C, min(rps_array), max(rps_array), min(angle_array), max(angle_array))
    rpm_sampled_inv, theta_sampled_inv, vel_sampled_inv = evaluate_poly2(CINV, min(vel_array), max(vel_array), min(angle_array), max(angle_array))

    sorted_indices = np.argsort(rps_array)
    sorted_rps_array = rps_array[sorted_indices]
    sorted_vel_array = vel_array[sorted_indices]
    sorted_angle_array = angle_array[sorted_indices]

    # # Construct the design matrices Ax and Ay for linear and quadratic terms respectively
    # A = np.column_stack([
    #     np.ones_like(rps_array),
    #     rps_array,
    #     rps_array**2,
    # ])

    # AINV = np.column_stack([
    #     np.ones_like(vel_array),
    #     vel_array,
    #     vel_array**2,
    # ])

    # # Solve the linear least squares problem
    # C, residues, rank, s = lstsq(A, vel_array)
    # CINV, residues_inv, rank_inv, s_inv = lstsq(AINV, rps_array)

    output = {
        "SHOOTER_RPS_MAP_COEFFS": C,
        "SHOOTER_VEL_MAP_COEFFS": CINV,
        "RPS": sorted_rps_array,
        "VEL": sorted_vel_array,
        "THETA": sorted_angle_array,
        "RPS_STATS": stats,
        "VEL_STATS": stats_inv,
        "RPS_MAP_SAMPLED": {"RPS_SAMPLED": rpm_sampled, "THETA_SAMPLED": theta_sampled, "VEL_SAMPLED": vel_sampled},
        "VEL_MAP_SAMPLED": {"RPS_SAMPLED": rpm_sampled_inv, "THETA_SAMPLED": theta_sampled_inv, "VEL_SAMPLED": vel_sampled_inv}
    }

    return output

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

# 2nd order polynomial fit to data
# Assume x_data, y_data, z_data are 1D arrays of length n
def polyfit_2nd_order(xx, yy, zz):
    # Construct the design matrix A for 2nd order (6 columns)
    A = np.column_stack([
        np.ones_like(xx),     # Constant (a1)
        xx,                   # x        (a2)
        yy,                   # y        (a3)
        xx**2,                # x^2      (a4)
        xx*yy,                 # xy       (a5)
        yy**2,                # y^2      (a6)
    ])

    # Solve the linear least squares problem
    # coefficients (C) will be an array of length 6
    C, residues, rank, s = lstsq(A, zz)

    return C, calculate_RSME_and_R_squared(C, A, zz, residues)

def evaluate_poly2(C, X_min, X_max, Y_min, Y_max, N=30):
    x_range = np.linspace(X_min, X_max, N)
    y_range = np.linspace(Y_min, Y_max, N)
    X, Y = np.meshgrid(x_range, y_range)

    Z = (C[0] + C[1]*X + C[2]*Y + C[3]*X**2 + C[4]*X*Y + C[5]*Y**2)
    return X, Y, Z

def annotate_plot(ax, coeffs, rmse, r_squared, color='red'):
    """
    Adds a text box with the fit equation and stats to the plot.
    """
    # Format the equation string (assuming [c0, c1, c2, ...] order)
    # Adjust indexing if your coefficients are [..., c2, c1, c0]
    eq_text = f"Fit:\n$z = ({coeffs[0]:.4e}) + ({coeffs[1]:.4e})x + ({coeffs[2]:.4e})y \n+ ({coeffs[3]:.4e})x^2 + ({coeffs[4]:.4e})xy + ({coeffs[5]:.4e})y^2$"
    stats_text = f"RMSE: {rmse:.4f}\n$R^2$: {r_squared:.4f}"

    full_text = f"{eq_text}\n{stats_text}"

    # Place text in the upper-left (0.05, 0.95) or lower-right (0.6, 0.1)
    ax.text2D(0.05, 0.95, full_text, transform=ax.transAxes, fontsize=6,
          verticalalignment='top', bbox=dict(boxstyle='round', facecolor='white', alpha=0.7))

def print_number_list_results_with_csv_format(list):
    return "[{}]".format(", ".join([f"{x}" for x in list]))


if __name__ == "__main__":
    csv_files = find_all_trajectory_csv_files(CSV_FILE_DIR)

    full_infos = []
    for csv_file in csv_files:
        real_info = find_initial_conditions_from_gravity_only_model(csv_file)
        sol = solve_ball_dynamics_coeffs(real_info)
        print(f"Results for {csv_file}:")
        if sol["ok"]:
            print(f"  Effective Gravity for Finding Initial Conditions: {real_info['initial_conditions']['effective_gravity']:.4f} m/s^2")
            print(f"  Drag coefficient: {sol['drag']:.4f}")
            print(f"  Magnus coefficient: {sol['magnus']:.4f}")
            print(f"  Spin factor: {sol['spin_factor']:.4f}")
            print(f"  Magnus * Spin factor: {sol['magnus*spin_factor']:.4f}")
            print(f"  Total flight time: {sol['T']:.4f} seconds")
            print(f"  Trajectory error: {sol['error']:.4f}")
            print(f"  Corrected v0: {sol['v0']:.4f} m/s, corrected by {(sol['v0'] - real_info['initial_conditions']['effective_initial_velocity']):.4f} m/s from prior")
            print(f"  Corrected theta: {sol['theta_deg']:.4f} deg, corrected by {(sol['theta_deg'] - real_info['initial_conditions']['effective_launch_angle_deg']):.4f} deg from prior")
        full_infos.append({
            "csv_file": csv_file,
            "initial_conditions": real_info["initial_conditions"],
            "real_trajectory": real_info["trajectory"],
            "solution": sol
        })

        if ENABLE_PLOTS:
            fig = plt.figure()
            ax = fig.add_subplot(111)
            # for info in full_infos:
            real_traj = real_info["trajectory"]
            ax.plot(real_traj['x'], real_traj['y'], label=csv_file.name, color="blue")
            if sol["ok"]:
                ax.plot(sol["traj"][:, 0], sol["traj"][:, 2], label="Fitted trajectory", color="orange")
            ax.set_xlabel("X (m)")
            ax.set_ylabel("Z (m)")
            ax.legend()
            plt.show()

    # Velocity Mapping Analysis
    compression_set = set()
    compression_rpm_dict = dict()
    compression_angle_dict = dict()
    compression_vel_dict = dict()
    compression_drag_dict = dict()
    compression_error_dict = dict()
    for info in full_infos:
        prev_compression_set = compression_set.copy()
        compression_mm = info["initial_conditions"]["compression_mm"]
        compression_set.add(compression_mm)
        if not prev_compression_set.issuperset(compression_set):
            # add new compression lookup table
            compression_rpm_dict[compression_mm] = []
            compression_angle_dict[compression_mm] = []
            compression_vel_dict[compression_mm] = []
            compression_drag_dict[compression_mm] = []
            compression_error_dict[compression_mm] = []

        # append to existing table
        compression_rpm_dict[compression_mm].append(info["initial_conditions"]["rpm"])
        compression_angle_dict[compression_mm].append(info["solution"]["theta_deg"])
        compression_vel_dict[compression_mm].append(info["solution"]["v0"])
        compression_drag_dict[compression_mm].append(info["solution"]["drag"])
        compression_error_dict[compression_mm].append(info["solution"]["error"])
    # print(compression_set)

    maps = dict()
    maps_drag = dict()
    average_rpm_list = []
    average_angle_list = []
    average_vel_list = []
    average_drag_list = []
    average_traj_error_list = []
    for compression_mm in compression_set:
        maps[compression_mm] = find_velocity_mapping_RPS_to_MPS(compression_rpm_dict[compression_mm], compression_vel_dict[compression_mm], compression_angle_dict[compression_mm])
        maps_drag[compression_mm] = find_velocity_mapping_RPS_to_MPS(compression_rpm_dict[compression_mm], compression_drag_dict[compression_mm], compression_angle_dict[compression_mm])
        average_rpm_list.extend(compression_rpm_dict[compression_mm])
        average_angle_list.extend(compression_angle_dict[compression_mm])
        average_vel_list.extend(compression_vel_dict[compression_mm])
        average_drag_list.extend(compression_drag_dict[compression_mm])
        average_traj_error_list.extend(compression_error_dict[compression_mm])

    # average map uses -1 as key
    maps[-1] = find_velocity_mapping_RPS_to_MPS(average_rpm_list, average_vel_list, average_angle_list)
    maps_drag[-1] = find_velocity_mapping_RPS_to_MPS(average_rpm_list, average_drag_list, average_angle_list)
    if FREE_VARIABLES["drag_coefficient"]:
        weighted_average_drag = np.average(average_drag_list, weights=[1.0 / (err + 1e-6) for err in average_traj_error_list])
        print(f"Average Drag Coefficient: {np.mean(average_drag_list):.4f} with std dev {np.std(average_drag_list):.4f}")
        print(f"Weighted Average Drag Coefficient (weighted by inverse of trajectory error): {weighted_average_drag:.4f}")

    # Plots
    fig, axes = plt.subplots(2, len(maps), sharex='row', sharey='row', figsize=(15, 8), subplot_kw=dict(projection="3d"))
    for index, (key, map) in enumerate(maps.items()):
        name = (str(key) + " mm") if key != -1 else "averaged"

        C_RPS = map['SHOOTER_RPS_MAP_COEFFS']
        C_VEL = map['SHOOTER_VEL_MAP_COEFFS']
        RPS = map["RPS"]
        THETA = map["THETA"]
        VEL = map["VEL"]
        RSME_RPS = map['RPS_STATS']['RMSE']
        R_SQUARED_RPS = map['RPS_STATS']['R_SQUARED']
        RSME_VEL = map['VEL_STATS']['RMSE']
        R_SQUARED_VEL = map['VEL_STATS']['R_SQUARED']

        print(f"\nVelocity Mapping Results: ---{name}---")
        print(f"SHOOTER_RPS_MAP_COEFFS: {print_number_list_results_with_csv_format(C_RPS)}, RSME={RSME_RPS}, R²={R_SQUARED_RPS}")
        print(f"SHOOTER_VEL_MAP_COEFFS: {print_number_list_results_with_csv_format(C_VEL)}, RSME={RSME_VEL}, R²={R_SQUARED_VEL}")

        # Handle single row vs multiple rows indexing
        if len(maps) > 1:
            ax_rps, ax_vel = axes[0, index], axes[1, index]
        else:
            ax_rps, ax_vel = axes[0], axes[1]

        ax_rps.scatter(RPS, THETA, VEL, c="r", label=name)
        ax_rps.plot_surface(
            map['RPS_MAP_SAMPLED']['RPS_SAMPLED'],
            map['RPS_MAP_SAMPLED']['THETA_SAMPLED'],
            map['RPS_MAP_SAMPLED']['VEL_SAMPLED'],
            rstride=1,
            cstride=1,
            linewidth=0,
            antialiased=True,
            shade=False,
            alpha=0.5,
            label=f"Fitted {name}"
        )
        ax_rps.grid(True, linestyle=':', alpha=0.6)
        ax_rps.legend(loc="lower right")
        annotate_plot(ax_rps, C_RPS, RSME_RPS, R_SQUARED_RPS)

        ax_vel.scatter(VEL, THETA, RPS, c="r", label=name)
        ax_vel.plot_surface(
            map['VEL_MAP_SAMPLED']['RPS_SAMPLED'],
            map['VEL_MAP_SAMPLED']['THETA_SAMPLED'],
            map['VEL_MAP_SAMPLED']['VEL_SAMPLED'],
            rstride=1,
            cstride=1,
            linewidth=0,
            antialiased=True,
            shade=False,
            alpha=0.5,
            label=f"Fitted {name}"
        )
        ax_vel.grid(True, linestyle=':', alpha=0.6)
        ax_vel.legend(loc="lower right")
        annotate_plot(ax_vel, C_VEL, RSME_VEL, R_SQUARED_VEL)

        # --- ALIGNMENT & SPACING FIXES ---
        # 1. Set consistent column titles for the TOP row only
        ax_rps.set_title(name, fontsize=12, fontweight='bold')

        # 2. Add Row Labels to the far left column only
        if index == 0:
            ax_rps.set_zlabel("RPS to Velocity\n\nVelocity (m/s)", fontweight='bold')
            ax_vel.set_zlabel("Velocity to RPS\n\nShooter Speed (RPS)", fontweight='bold')
        
        ax_rps.set_xlabel("Shooter Speed (RPS)")
        ax_vel.set_xlabel("Velocity (m/s)")
        ax_rps.set_ylabel("Theta (deg)")
        ax_vel.set_ylabel("Theta (deg)")

    plt.tight_layout(h_pad=3.0, w_pad=1.5)
    plt.show()
