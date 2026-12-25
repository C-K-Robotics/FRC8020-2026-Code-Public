# https://arxiv.org/pdf/2308.05272, Section 3 Theory

import matplotlib.pyplot as plt
import numpy as np
import casadi as ca

BALL_RADIUS_METERS = 0.075

AIR_KINEMATIC_VISCOSITY_M2_S = 1.48e-5  # m^2/s, kinematic viscosity of air at 15°C

def drag_coefficient_profile(velocity_mps):
    Re = velocity_mps * 2 * BALL_RADIUS_METERS / AIR_KINEMATIC_VISCOSITY_M2_S

    # Coefficients for the drag coefficient profile, Cd = a1 + K*a2/Re + a3*log(Re) + a4*log(Re)^2 + a5*log(Re)^4
    a1 = 3.286  # for a sphere, from the paper
    a2 = 24.205
    a3 = -0.818
    a4 = 0.064
    a5 = -0.000107
    K = 1.0  # shape factor, 1.0 for a sphere

    Cd = a1 + K*a2/Re + a3*ca.log(Re) + a4*ca.log(Re)**2 + a5*ca.log(Re)**4
    return Cd, Re

if __name__ == "__main__":
    velocities = np.linspace(0.001, 20, 1000)  # m/s
    drag_coefficients = []
    reynolds_numbers = []
    for v in velocities:
        Cd, Re = drag_coefficient_profile(v)
        drag_coefficients.append(float(Cd))
        reynolds_numbers.append(float(Re))

    plt.figure(figsize=(10, 6))
    plt.plot(reynolds_numbers, drag_coefficients, label="Drag Coefficient (Cd)")
    plt.xscale("log")
    plt.xlabel("Reynolds Number (Re)")
    plt.ylabel("Drag Coefficient (Cd)")
    plt.title("Drag Coefficient Profile for a Sphere")
    plt.grid(True)
    plt.legend()
    plt.show()