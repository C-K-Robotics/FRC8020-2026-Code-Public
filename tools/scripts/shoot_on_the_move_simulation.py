#!/usr/bin/python3
import numpy as np
from scipy.linalg import lstsq
import casadi as ca
import matplotlib.pyplot as plt
from matplotlib import cm, colors

from drag_coeff_profile import drag_coefficient_profile

# User-defined parameters
USE_GRAVITY_ONLY = False
USE_DRAG_COEFFICIENT_PROFILE = False
ENABLE_FULL_TRAJECTORY = False
SCORE_RADIUS_TOLERANCE_METERS = 0.35  # radius around target center that counts as a "score"
SCORE_HEIGHT_TOLERANCE_METERS = 0.1
TARGET_RADIAL_SAFETY_MARGIN_METERS  = 0.45
TARGET_HEIGHT_SAFETY_MARGIN_METERS  = 0.4       # additional height added to target height for a minimum peak height constraint
HSLLIB_PATH = r"C:\\msys64\\home\\Winston\\build_from_source\\coinhsl\\build\\mingw64\\bin\\libcoinhsl-2.dll" # Path to HSL library for IPOPT (adjust this to your system)
MAX_ITER_OF_SOLVER = 100                        # Some problems are just harder to solve than others, so we allow more iterations before giving up.
                                                # You can adjust this based on your needs and solver performance.

# Shooter Characterization Parameters
SHOOTER_BASE_HEIGHT_METERS  = 0.34585 + 0.0608  # meters
SHOOTER_HOOD_LENGTH_TO_FUEL_CENTER_METERS = 0.1 # meters, distance from shooter wheel to target center along the shooter's forward axis (X axis in our model)

MIN_SHOOTER_DISTANCE_METERS = 1.210 # meters
MAX_SHOOTER_DISTANCE_METERS = 5.855 # meters
NUM_OF_SHOOTER_DISTANCES    = 10

MIN_ROBOT_VELOCITY_METERS   = -4.0  # meters per second
MAX_ROBOT_VELOCITY_METERS   = 4.0   # meters per second
NUM_OF_ROBOT_VELOCITIES     = 8 + 1

MIN_ELEVATION_ANGLE_DEGREES = 46.4  # degrees
MAX_ELEVATION_ANGLE_DEGREES = 74.4  # degrees

MIN_SHOOTER_SPEED_RPM       = 1500  # rpm
MAX_SHOOTER_SPEED_RPM       = 4000  # rpm

# n-polynomial fit coefficients for exit velocity as a function of shooter RPS (RPM / 60.0)
# NOTE: second term is scientific notation (e-1), not subtraction.
# without correction
# """
# Velocity Mapping Results: ---27 mm---
# SHOOTER_RPS_MAP_COEFFS: [-20.23818082654492, 1.1609302393010583, 0.11904387284782203, -0.0061511146532293726, -0.00712682970026135, 0.0007690739610815012], RSME=0.11250790632282041, R²=0.989092868046304
# SHOOTER_VEL_MAP_COEFFS: [145.96998541372034, -19.348169725886, -1.7393843420282742, 0.5463756733534795, 0.23067785915404926, 0.000832245548373578], RSME=0.8876145753247853, R²=0.9752927218674425

# Velocity Mapping Results: ---23 mm---
# SHOOTER_RPS_MAP_COEFFS: [-12.852831505799672, 1.071633967078287, -0.053319643772270026, -0.005501254068649708, -0.0065412204554679, 0.0018940447391689874], RSME=0.13423524209212728, R²=0.9825798145377981
# SHOOTER_VEL_MAP_COEFFS: [117.4458511392489, -17.41838336509051, -1.088532077644269, 0.46196456887540294, 0.22180627573770062, -0.003628128996844282], RSME=0.9150361603884328, R²=0.9720966735340517

# Velocity Mapping Results: ---15 mm---
# SHOOTER_RPS_MAP_COEFFS: [-7.028822629760275, 0.525105905364503, 0.05625017253279435, -0.004001757695284047, -0.00018640616397125331, -0.0005991835633910592], RSME=0.2153385757421552, R²=0.9613870406889474
# SHOOTER_VEL_MAP_COEFFS: [53.94975588609614, -4.340492624033922, -0.6707447546339748, 0.43157976284607347, 0.03766069725936916, 0.0038587358319990273], RSME=1.2290209519052453, R²=0.9513817359073211

# Velocity Mapping Results: ---averaged---
# SHOOTER_RPS_MAP_COEFFS: [-4.302046350785131, 0.6718270479181115, -0.09504967108485232, -0.004064357697573628, -0.0023242374794982257, 0.001101936115246116], RSME=0.31001554747603904, R²=0.9187534266888088
# SHOOTER_VEL_MAP_COEFFS: [6.294403312421925, -3.5984759250126057, 0.6818072552304085, 0.20760421115873007, 0.07454107834687068, -0.00841013646454769], RSME=1.6670418828147988, R²=0.9104049114590684
# """
# SHOOTER_RPS_MAP_COEFFS_DICT = {
#     # 15: [-7.028822629760275, 0.525105905364503, 0.05625017253279435, -0.004001757695284047, -0.00018640616397125331, -0.0005991835633910592],
#     23: [-12.852831505799672, 1.071633967078287, -0.053319643772270026, -0.005501254068649708, -0.0065412204554679, 0.0018940447391689874],
#     27: [-20.23818082654492, 1.1609302393010583, 0.11904387284782203, -0.0061511146532293726, -0.00712682970026135, 0.0007690739610815012],
# }
# With correction
"""
Velocity Mapping Results: ---27 mm---
SHOOTER_RPS_MAP_COEFFS: [-20.09622110538368, 1.16025181793504, 0.11409938343873151, -0.00584887354193897, -0.007515000611493461, 0.000952879784930527], RSME=0.11516177653793905, R²=0.9885959221171517
SHOOTER_VEL_MAP_COEFFS: [134.60033342124987, -18.077360822563257, -1.5219996217511496, 0.4647383013260909, 0.2323245981835549, -0.0012323306092092423], RSME=0.8885283364873282, R²=0.9752418255153241

Velocity Mapping Results: ---23 mm---
SHOOTER_RPS_MAP_COEFFS: [-18.18827315501615, 1.1950782030202065, 0.03494076968968976, -0.006155575843715788, -0.0076228402115160465, 0.0015714688704724367], RSME=0.13442246085641127, R²=0.9825169790505217
SHOOTER_VEL_MAP_COEFFS: [117.88264762537746, -16.80408837467264, -1.1535234745207532, 0.3902440772485973, 0.23071811009041765, -0.003988193609014701], RSME=1.0032085937459025, R²=0.9664600852667271

Velocity Mapping Results: ---15 mm---
SHOOTER_RPS_MAP_COEFFS: [-4.732919698023435, 0.5072015010796642, -0.0038353669899152693, -0.003880428238500544, 4.8168637504952816e-05, -0.00021743323149131522], RSME=0.2166007084934142, R²=0.9633096605189595
SHOOTER_VEL_MAP_COEFFS: [43.28946013958957, -3.6358940107956754, -0.4087635207571755, 0.40395090321042726, 0.029677661156294444, 0.0023076527386916013], RSME=1.1780154071361826, R²=0.9553334081463343

Velocity Mapping Results: ---averaged---
SHOOTER_RPS_MAP_COEFFS: [-6.201172117214064, 0.7545679386294273, -0.0880748471684249, -0.004368162182345675, -0.003149927043270051, 0.00130531345147189], RSME=0.3024354440640454, R²=0.9241479365879319
SHOOTER_VEL_MAP_COEFFS: [19.538022218283185, -5.803654794124822, 0.5731600794471918, 0.2653698587774087, 0.09181443313563131, -0.00879839145926109], RSME=1.6137345407370427, R²=0.9160432979899011
"""
SHOOTER_RPS_MAP_COEFFS_DICT = {
    15: [-4.732919698023435, 0.5072015010796642, -0.0038353669899152693, -0.003880428238500544, 4.8168637504952816e-05, -0.00021743323149131522],
    # 23: [-18.18827315501615, 1.1950782030202065, 0.03494076968968976, -0.006155575843715788, -0.0076228402115160465, 0.0015714688704724367],
    # 27: [-20.09622110538368, 1.16025181793504, 0.11409938343873151, -0.00584887354193897, -0.007515000611493461, 0.000952879784930527],
}
SPIN_FACTOR                 = 0.0       # Amount of backspin imparted on the ball (1.0 = pure backspin, 0.0 = no spin)


# Ball parameters
# https://en.wikipedia.org/wiki/Drag_coefficient
# https://www.engineeringtoolbox.com/drag-coefficient-d_627.html
BALL_MASS_KG = 0.224                                        # kg
BALL_RADIUS_METERS = 0.075                                  # meters (7.5 cm radius, 15 cm diameter)
BALL_FRONTAL_AREA = np.pi * BALL_RADIUS_METERS**2   # m^2

# Target parameters
# https://firstfrc.blob.core.windows.net/frc2026/Manual/2026GameManual.pdf
HUB_EDGE_LENGTH_METERS  = 47.0 * 0.0254     # HUB_EDGE is a square, as a physical obstacle for the robot
HUB_MIN_DIAMETER_METERS = 41.7 * 0.0254     # HUB is a hexagonal opening, inscribed circle diameter of the hexagonal opening
HUB_MAX_DIAMETER_METERS = HUB_MIN_DIAMETER_METERS / np.cos(np.radians(30))
HUB_SIDE_METERS = HUB_MAX_DIAMETER_METERS / 2.0     # HUB_SIDE is the side length of the hexagonal opening

TARGET_HEIGHT_METERS    = 72.0 * 0.0254

# Deprecation Warning
RPM_BOOST_FOR_DUROMETER_COMPENSATION = 0.0  # rpm, empirically determined boost to compensate for durometer differences
DRAG_COEFFICIENT = 0.47         # dimensionless, typical for a smooth sphere
MAGNUS_COEFFICIENT = 0.2        # dimensionless, varies with spin rate and Reynolds number

# Environmental parameters
AIR_DENSITY_KG_PER_M3 = 1.225   # kg/m^3 at sea level
GRAVITY_METERS_PER_S2 = 9.8066  # m/s^2


# 3rd order polynomial fit to data
# Assume x_data, y_data, z_data are 1D arrays of length n
def polyfit_3rd_order(xx, yy, zz):
    # Construct the design matrix A for 3rd order (10 columns)
    A = np.column_stack([
        np.ones_like(xx),     # Constant (a1)
        xx,                   # x        (a2)
        yy,                   # y        (a3)
        xx**2,                # x^2      (a4)
        xx*yy,                 # xy       (a5)
        yy**2,                # y^2      (a6)
        xx**3,                # x^3      (a7)
        (xx**2)*yy,            # x^2y     (a8)
        xx*(yy**2),            # xy^2     (a9)
        yy**3                 # y^3      (a10)
    ])

    # Solve the linear least squares problem
    # coefficients (C) will be an array of length 10
    C, residues, rank, s = lstsq(A, zz)
    return C

def evaluate_poly3(C, X_min, X_max, Y_min, Y_max, N=30):
    x_range = np.linspace(X_min, X_max, N)
    y_range = np.linspace(Y_min, Y_max, N)
    X, Y = np.meshgrid(x_range, y_range)

    Z = (C[0] + C[1]*X + C[2]*Y + C[3]*X**2 + C[4]*X*Y + C[5]*Y**2 +
            C[6]*X**3 + C[7]*X**2*Y + C[8]*X*Y**2 + C[9]*Y**3)
    return X, Y, Z

def poly_horner(x, c, x_offset=0.0):
    # c is coeffs vector: [c0, c1, ..., cn]
    n = len(c) - 1
    p = c[n]
    for k in range(n-1, -1, -1):
        p = p*(x - x_offset) + c[k]
    return p

def poly2_eval_3d(x, y, C, x_offset=0.0):
    # C is coeffs vector: [c0, c1, ..., cn]
    p = (C[0] + C[1]*(x - x_offset) + C[2]*y + C[3]*(x - x_offset)**2 + C[4]*(x - x_offset)*y + C[5]*y**2)
    return p


# For every feasible ball exit velocity, a required shot angle exists to hit the center of the target
def ball_dynamics():
    # States: position and velocity
    X = ca.MX.sym("X")
    Y = ca.MX.sym("Y")
    Z = ca.MX.sym("Z")
    U = ca.MX.sym("U")  # vx
    V = ca.MX.sym("V")  # vy
    W = ca.MX.sym("W")  # vz
    x = ca.vertcat(X, Y, Z, U, V, W)

    # Parameters (pack however you like)
    m   = ca.MX.sym("m")      # mass
    rho = ca.MX.sym("rho")    # air density
    Cd  = ca.MX.sym("Cd")     # drag coefficient
    A   = ca.MX.sym("A")      # reference area
    Cm  = ca.MX.sym("Cm")     # Magnus coefficient (model-specific)
    r   = ca.MX.sym("r")      # ball radius
    g   = ca.MX.sym("g")      # gravity magnitude (positive scalar)

    wx  = ca.MX.sym("wx")
    wy  = ca.MX.sym("wy")
    wz  = ca.MX.sym("wz")

    p = ca.vertcat(m, rho, Cd, A, Cm, r, g, wx, wy, wz)

    # Vectors
    v = ca.vertcat(U, V, W)
    w = ca.vertcat(wx, wy, wz)

    # speed = ca.norm_2(v)
    eps = 1e-8  # avoids nondifferentiability at speed=0
    speed_smooth = ca.sqrt(ca.dot(v, v) + eps)

    # Accelerations:
    if USE_GRAVITY_ONLY:
        a_drag = ca.vertcat(0, 0, 0)
        a_magnus = ca.vertcat(0, 0, 0)
    else:
        # Drag acceleration: a_D = -(Cd * rho * A / (2m)) * v * ||v||  (quadratic drag)
        if USE_DRAG_COEFFICIENT_PROFILE:
            Cd, Re = drag_coefficient_profile(ca.norm_2(v))
        a_drag = -Cd * rho * A / (2 * m) * v * speed_smooth

        # Magnus acceleration: a_M = (Cm * rho * A * r / (2m)) * (w x v)
        a_magnus = Cm * rho * A * r / (2 * m) * ca.cross(w, v)

    # Gravity acceleration (Z up): a_g = [0,0,-g]
    a_grav = ca.vertcat(0, 0, -g)

    a = a_drag + a_magnus + a_grav

    xdot = ca.vertcat(U, V, W, a[0], a[1], a[2])
    return ca.Function("f_ball", [x, p], [xdot], ["x", "p"], ["xdot"])

def solve_shot_for_distance_and_velocity(
        radial_distance_m,
        radial_velocity_m_per_s=0.0,
        initial_guess_rpm=MIN_SHOOTER_SPEED_RPM,
        initial_guess_theta_deg=MAX_ELEVATION_ANGLE_DEGREES,
        initial_guess_Ts=1.0,
        N = 100,
        w_rob=1.0,
        w_h=1.0,
        smooth_alpha=20.0,
        abs_tol=1e-4,
        rel_tol=1e-4):

    opti = ca.Opti()  # Opti modeling interface

    # Decision variables
    rpm = opti.variable()    # shooter wheel speed in rpm
    theta = opti.variable()  # radians

    # Bounds
    opti.subject_to(opti.bounded(MIN_SHOOTER_SPEED_RPM, rpm, MAX_SHOOTER_SPEED_RPM))
    opti.subject_to(opti.bounded(np.radians(MIN_ELEVATION_ANGLE_DEGREES),
                                 theta,
                                 np.radians(MAX_ELEVATION_ANGLE_DEGREES)))

    # Good initial guesses matter
    opti.set_initial(rpm, initial_guess_rpm)
    opti.set_initial(theta, np.radians(initial_guess_theta_deg))

    cost = 0.0
    TS = dict()
    infos = dict()
    trajs = dict()
    # Convert RPM -> exit speed (m/s)
    for key, shooter_rps_map_coeffs in SHOOTER_RPS_MAP_COEFFS_DICT.items():
        # add flight time as decision variable
        TS[key] = opti.variable()
        opti.subject_to(opti.bounded(0.05, TS[key], 5.0))   # reasonable bounds: 50 ms..5 s
        opti.set_initial(TS[key], initial_guess_Ts)

        v0 = poly2_eval_3d(rpm / 60.0, theta / ca.pi * 180, shooter_rps_map_coeffs, RPM_BOOST_FOR_DUROMETER_COMPENSATION / 60.0)

        # Aim toward the target at X=0 from X=distance (so velocity is negative X)
        U0 = -(v0 * ca.cos(theta) + radial_velocity_m_per_s)
        V0 = 0.0
        W0 = v0 * ca.sin(theta)

        # Spin: spin about +Y
        wy = -SPIN_FACTOR * rpm * (2 * np.pi / 60.0)  # rad/s
        spin = ca.vertcat(0.0, wy, 0.0)

        # Pack parameters (constants + spin)
        par = ca.vertcat(
            BALL_MASS_KG,
            AIR_DENSITY_KG_PER_M3,
            DRAG_COEFFICIENT,
            BALL_FRONTAL_AREA,
            MAGNUS_COEFFICIENT,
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

        x0 = ca.vertcat(radial_distance_m - SHOOTER_HOOD_LENGTH_TO_FUEL_CENTER_METERS * (1 - ca.cos(ca.pi/2 - theta)), 0.0, SHOOTER_BASE_HEIGHT_METERS + SHOOTER_HOOD_LENGTH_TO_FUEL_CENTER_METERS * ca.sin(ca.pi/2 - theta), U0, V0, W0)

        # Single-shooting dependent on rpm and theta (symbolic)
        res = F(x0=x0, p=ca.vertcat(TS[key], par))
        X = res["xf"]

        # TODO: Terminal constraints: hit target center
        opti.subject_to(X[0, -1] <= SCORE_RADIUS_TOLERANCE_METERS)
        opti.subject_to(X[0, -1] >= 0.0)
        opti.subject_to(X[1, -1] == 0.0)                    # Y at target
        opti.subject_to((X[2, -1] - TARGET_HEIGHT_METERS) <= SCORE_HEIGHT_TOLERANCE_METERS)   # Z at target
        opti.subject_to((X[2, -1] - TARGET_HEIGHT_METERS) >= 0.0)   # Z at target

        # Terminal constraint: descending at the target (vz < 0)
        eps_descend = 0.1
        opti.subject_to(X[5, -1] <= -eps_descend)

        # TODO
        # Robustness cost: (dx/dv)^2 + (dx/dtheta)^2
        err = ca.vertcat(
            X[0,-1] - 0.0,
            X[1,-1] - 0.0,
            X[2,-1] - TARGET_HEIGHT_METERS
        )
        x_err = err[0]  # "distance error" along X, constrained to 0

        dx_drpm   = ca.jacobian(x_err, rpm)              # CasADi AD
        dv_drpm   = ca.jacobian(v0, rpm)                # CasADi AD
        dx_dv     = dx_drpm / dv_drpm
        dx_dtheta = ca.jacobian(x_err, theta)            # CasADi AD

        J_rob = dx_dv**2 + dx_dtheta**2

        # Height cost: smooth max of Z along the trajectory
        Zs = X[2, :]  # (1, N+1)
        Zmax = ca.mmax(Zs)
        w_unnorm = ca.exp(smooth_alpha * Zs)
        Zmax_smooth = (1.0/smooth_alpha) * ca.log(ca.sum2(w_unnorm))

        # Radial distance height constraint: to avoid the trajectory going too low near the target 
        # (which would be more likely to hit the target rim instead of going through the center)
        w = w_unnorm / ca.sum2(w_unnorm)  # normalized weights for softmax
        x_at_Zmax_soft = ca.dot(w, X[0, :])
        opti.subject_to(x_at_Zmax_soft >= TARGET_RADIAL_SAFETY_MARGIN_METERS)

        # Minimum height constraint: to ensure the trajectory is not too low
        # (which would be more likely to hit the target rim instead of going through the center)
        opti.subject_to(Zmax >= TARGET_HEIGHT_METERS + TARGET_HEIGHT_SAFETY_MARGIN_METERS)

        J_h = Zmax_smooth

        cost += w_rob * J_rob + w_h * J_h

        infos[key] = ({
            "exit_velocity": v0,
            "T": TS[key],
            "Zmax": Zmax,
            "Zmax_smooth": Zmax_smooth,
            "x_at_Zmax_soft": x_at_Zmax_soft,
            "cost_rob": w_rob * J_rob,
            "cost_h": w_h * J_h,
            "cost": w_rob * J_rob + w_h * J_h
        })

        trajs[key] = X

    opti.minimize(cost)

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
        print("debug rpm:", float(opti.debug.value(rpm)))
        print("debug theta_deg:", float(np.degrees(opti.debug.value(theta))))

        # print constraint violations (you already do this; it’s the best first-line tool)
        opti.debug.show_infeasibilities(1e-6)

        # Return a consistent shape so callers can safely branch on `ok`.
        return {
            "ok": False,
            "status": status,
            "rpm": float(opti.debug.value(rpm)),
            "theta_deg": float(np.degrees(opti.debug.value(theta))),
            "trajs": None,
        }
    
    # If we get here, the solve succeeded and we have a solution in `sol`.
    infos = {k: {subk: float(sol.value(subv)) for subk, subv in v.items()} for k, v in infos.items()}
    trajs = {k: np.array(sol.value(v)).T for k, v in trajs.items()}

    return {
        "ok": True,
        "status": "Solve_Succeeded",
        "radial_distance_m": radial_distance_m,
        "radial_velocity_m_per_s": radial_velocity_m_per_s, #TODO robot velocity
        "rpm": float(sol.value(rpm)),
        "theta_deg": float(np.degrees(sol.value(theta))),
        "cost": float(sol.value(cost)),
        "infos": infos,
        "trajs": trajs,
    }


def simulate_ball_trajectory(shooter_distance, initial_velocity, spin_vector, dt, total_time):
    # Initial state: put Z at shooter height directly (Z is up).
    x = ca.MX.sym("x", 6)
    p = ca.MX.sym("p", 10)

    f_ball = ball_dynamics()

    # New (non-deprecated) way: pass t0, tf as extra arguments.
    dae = {"x": x, "p": p, "ode": f_ball(x, p)}
    # Use explicit integrator options (tf, abstol, reltol) to reduce integration error
    F = ca.integrator("F", "cvodes", dae, 0.0, dt, {"abstol": 1e-6, "reltol": 1e-6})

    xk = ca.DM([shooter_distance, 0, SHOOTER_BASE_HEIGHT_METERS, initial_velocity[0], initial_velocity[1], initial_velocity[2]])

    par = ca.DM([
        BALL_MASS_KG,
        AIR_DENSITY_KG_PER_M3,
        DRAG_COEFFICIENT,
        BALL_FRONTAL_AREA,
        MAGNUS_COEFFICIENT,
        BALL_RADIUS_METERS,
        GRAVITY_METERS_PER_S2,
        spin_vector[0], spin_vector[1], spin_vector[2]  # wx, wy, wz
    ])

    traj = [np.array(xk.full()).squeeze()]  # Store initial state
    t = 0.0
    while t < total_time:
        # Stop if we are at/below ground
        # xk.full()
        z = xk[2].full().item()
        if z <= 0.0:
            break
        # elif abs(z-SHOOTER_BASE_HEIGHT_METERS) > 100.0:
        #     break

        xk = F(x0=xk, p=par)["xf"]
        traj.append(np.array(xk.full()).squeeze())
        t += dt
    traj = np.vstack(traj)
    # Clean up very small Y values to zero for plotting
    traj[:, 1] = np.where(np.abs(traj[:, 1]) < 1e-9, 0.0, traj[:, 1])

    return traj

def print_number_list_results_with_csv_format(list):
    return "[{}]".format(", ".join([f"{x}" for x in list]))


if __name__ == "__main__":
    # Assume no deviation in shot angles or shooter speeds
    reasonable_shooter_distances_meters = np.linspace(MIN_SHOOTER_DISTANCE_METERS, MAX_SHOOTER_DISTANCE_METERS, NUM_OF_SHOOTER_DISTANCES)  # in meters
    reasonable_robot_velocities_m_per_s = np.linspace(MIN_ROBOT_VELOCITY_METERS, MAX_ROBOT_VELOCITY_METERS, NUM_OF_ROBOT_VELOCITIES)  # in meters per second

    sols = []
    S = []
    last_successful_rpm = MIN_SHOOTER_SPEED_RPM
    last_successful_theta_deg = MAX_ELEVATION_ANGLE_DEGREES
    last_successful_Ts = 1.0
    for radial_velocity_m_per_s in reasonable_robot_velocities_m_per_s:
        for distance in reasonable_shooter_distances_meters:
            # For each distance, find the exit velocity and angle needed with mimnimum cost subject to hitting the target at center
            print(f"Solving for distance {distance:.2f} m and radial velocity {radial_velocity_m_per_s:.2f} m/s...")
            sol = solve_shot_for_distance_and_velocity(radial_distance_m=distance, radial_velocity_m_per_s=radial_velocity_m_per_s,
                                                       initial_guess_rpm=last_successful_rpm, initial_guess_theta_deg=last_successful_theta_deg, initial_guess_Ts=last_successful_Ts)
            print(sol)

            if not sol.get("ok", False):
                print(f"Skipping distance {distance:.2f} m due to solve failure: {sol.get('status')}")
                continue

            if ENABLE_FULL_TRAJECTORY:
                dt = 0.01
                total_time = 10.0
                full_trajs = dict()
                for key in SHOOTER_RPS_MAP_COEFFS_DICT.keys():
                    full_trajs[key] = simulate_ball_trajectory(
                        shooter_distance=distance,
                        initial_velocity=np.array([
                            -(poly2_eval_3d(sol["rpm"] / 60.0, sol["theta_deg"], SHOOTER_RPS_MAP_COEFFS_DICT[key], RPM_BOOST_FOR_DUROMETER_COMPENSATION / 60.0)
                                * np.cos(np.radians(sol["theta_deg"])) + radial_velocity_m_per_s),
                            0.0,
                            poly2_eval_3d(sol["rpm"] / 60.0, sol["theta_deg"], SHOOTER_RPS_MAP_COEFFS_DICT[key], RPM_BOOST_FOR_DUROMETER_COMPENSATION / 60.0)
                                * np.sin(np.radians(sol["theta_deg"]))
                        ]),
                        spin_vector=np.array([0.0, -SPIN_FACTOR * sol["rpm"] * (2*np.pi/60.0), 0.0]),
                        dt=dt,
                        total_time=total_time
                    )
                sol["trajs"] = full_trajs

            sols.append(sol)
            S.append([distance, radial_velocity_m_per_s, sol["rpm"], sol["theta_deg"]])
            last_successful_rpm = sol["rpm"]
            last_successful_theta_deg = sol["theta_deg"]
            key_for_T = max(sol["infos"].keys())  # just pick the last one
            last_successful_Ts = sol["infos"][key_for_T]["T"]


    # Plot the trajectory
    fig = plt.figure()
    ax = fig.add_subplot(121, projection="3d")
    for i, sol in enumerate(sols):
        print(f"------------------------------------------------------------------------------------------------")
        print(f"#{i} Distance to target: {sol['radial_distance_m']:.2f} m")
        print(f"Radial velocity: {sol['radial_velocity_m_per_s']:.2f} m/s")
        print(f"Optimal shooter speed: {sol['rpm']:.2f} rpm")
        print(f"Optimal shot angle: {sol['theta_deg']:.2f} degrees")

        for index, ((key, traj), info) in enumerate(zip(sol["trajs"].items(), sol["infos"].values())):
            print(f"------------------------------------------------------------------------------------------------")
            print(f"Trajectory for shooter characterization key={index}:")
            print(f"Total flight time: {info['T']:.2f} seconds")
            print(f"Exit velocity: {info['exit_velocity']:.2f} m/s at angle {sol['theta_deg']:.2f} degrees")
            print(f"Max height: {info['Zmax']:.2f} m (smooth max ({info['x_at_Zmax_soft']:.2f} m, {info['Zmax_smooth']:.2f} m)")
            print(f"Cost: {info['cost']:.4f} (robustness {info['cost_rob']:.4f}, height {info['cost_h']:.4f}), Zmax={info['Zmax']:.2f} m")
            print(f"Final position: X={traj[-1,0]:.2f} m, Y={traj[-1,1]:.2f} m, Z={traj[-1,2]:.2f} m")
            print(f"Final velocity: Vx={traj[-1,3]:.2f} m/s, Vy={traj[-1,4]:.2f} m/s, Vz={traj[-1,5]:.2f} m/s")
            print(f"------------------------------------------------------------------------------------------------")

        ax.plot(traj[:, 0], traj[:, 1], traj[:, 2], label=f"Ball trajectory {i}")

    # (Target X,Y not defined in your snippet; this plots it on the vertical axis only.)
    ax.scatter([0], [0], [TARGET_HEIGHT_METERS], color="r", label="Target")

    # Draw the HUB as a hexagonal prism for visualization
    hub_angles = np.linspace(0, 2*np.pi, 7)  # 6 points + close the loop
    hub_x = HUB_SIDE_METERS * np.cos(hub_angles)
    hub_y = HUB_SIDE_METERS * np.sin(hub_angles)
    ax.plot(hub_x, hub_y, TARGET_HEIGHT_METERS, color="orange", label="HUB")
    # plot inflation of ball radius for safety margin
    ax.plot(hub_x, hub_y, TARGET_HEIGHT_METERS + BALL_RADIUS_METERS, color="magenta", label="HUB (inflated)")

    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.set_zlabel("Z (m)")
    ax.legend()

    ax = fig.add_subplot(122, projection="3d")
    c_vel = polyfit_3rd_order(
        xx=np.array(S)[:, 0],  # distance
        yy=np.array(S)[:, 1],  # radial velocity
        zz=np.array(S)[:, 2],  # rpm
    )
    X_vel, Y_vel, Z_vel = evaluate_poly3(c_vel, MIN_SHOOTER_DISTANCE_METERS, MAX_SHOOTER_DISTANCE_METERS, MIN_ROBOT_VELOCITY_METERS, MAX_ROBOT_VELOCITY_METERS)
    print("Fitted velocity surface coefficients:", print_number_list_results_with_csv_format(c_vel))

    c_angle = polyfit_3rd_order(
        xx=np.array(S)[:, 0],  # distance
        yy=np.array(S)[:, 1],  # radial velocity
        zz=np.array(S)[:, 3],  # angle
    )
    X_angle, Y_angle, Z_angle = evaluate_poly3(c_angle, MIN_SHOOTER_DISTANCE_METERS, MAX_SHOOTER_DISTANCE_METERS, MIN_ROBOT_VELOCITY_METERS, MAX_ROBOT_VELOCITY_METERS)
    print("Fitted angle surface coefficients:", print_number_list_results_with_csv_format(c_angle))

    # Map rpm -> colors
    norm = colors.Normalize(vmin=np.nanmin(np.array(S)[:, 2]), vmax=np.nanmax(np.array(S)[:, 2]))

    ax.scatter(np.array(S)[:, 0], np.array(S)[:, 1], np.array(S)[:, 3], color="r", label="Data points")

    # plot_surface expects facecolors shaped like the surface "quads": (Ny-1, Nx-1, 4)
    # Compute colors from the fitted RPM surface evaluated on the same grid.
    rpm_grid = Z_vel
    rgba_grid = cm.coolwarm(norm(rpm_grid))
    facecolors = rgba_grid[:-1, :-1, :]

    ax.plot_surface(
        X_angle,
        Y_angle,
        Z_angle,
        facecolors=facecolors,
        rstride=1,
        cstride=1,
        linewidth=0,
        antialiased=True,
        shade=False,
        alpha=0.5,
    )

    # Colorbar labeled "Wheels Vel"
    mappable = cm.ScalarMappable(norm=norm, cmap=cm.coolwarm)
    mappable.set_array(Z_vel)
    cbar = fig.colorbar(mappable, ax=ax, shrink=0.7, pad=0.12)
    cbar.set_label("Wheels RPM")

    ax.set_zlim(MIN_ELEVATION_ANGLE_DEGREES - 5, MAX_ELEVATION_ANGLE_DEGREES + 5)

    ax.set_xlabel("Distance to target (m)")
    ax.set_ylabel("Radial Robot velocity (m/s)")
    ax.set_zlabel("Shooter Pitch Elevation Angle (degrees)")
    ax.legend()

    plt.show()
