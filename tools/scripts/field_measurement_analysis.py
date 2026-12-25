from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

FIELD_WIDTH = 317.69 * 0.0254
FIELD_LENGTH = 651.22 * 0.0254

WIDTH = 47.0 * 0.0254
HEIGHT = 72.0 * 0.0254
INNER_WIDTH = 41.7 * 0.0254
INNER_HEIGHT = 56.5 * 0.0254

BLUE_HUB_NEAR_CENTER_POSE = {
    "x": 4.0218614,
    "y": 4.0346376,
    "theta": 0.0
}

RED_HUB_NEAR_CENTER_POSE = {
    "x": 12.519177399999998,
    "y": 4.0346376,
    "theta": 180.0
}

BLUE_TOP_CENTER_POINT = {
    "x": BLUE_HUB_NEAR_CENTER_POSE["x"] + WIDTH / 2.0,
    "y": FIELD_WIDTH / 2.0,
    "z": HEIGHT
}

RED_TOP_CENTER_POINT = {
    "x": RED_HUB_NEAR_CENTER_POSE["x"] - WIDTH / 2.0,
    "y": FIELD_WIDTH / 2.0,
    "z": HEIGHT
}


EXPECTED_COLUMNS = [
    "location",
    "measured_vertical_distance_to_shooter_m",
    "measured_horizontal_distance_to_shooter_m",
    "measured_laser_hypotenuse_m",
    "limelight_climb_x_m",
    "limelight_climb_y_m",
    "limelight_shooter_x_m",
    "limelight_shooter_y_m",
    "desired_turret_aim_angle_rad",
    "robot_heading_rad",
]

NUMERIC_COLUMNS = [c for c in EXPECTED_COLUMNS if c != "location"]

# Current shooter camera mount offsets from DT_MK5N.yaml (used for candidate updates)
CURRENT_SHOOTER_LENGTH_OFFSET_M = -0.2543
CURRENT_SHOOTER_WIDTH_OFFSET_M = -0.13283


def load_field_measurement_csv(csv_path: Path) -> pd.DataFrame:
    df = pd.read_csv(csv_path, skipinitialspace=True)

    missing = [c for c in EXPECTED_COLUMNS if c not in df.columns]
    if missing:
        raise ValueError(f"CSV missing required columns: {missing}")

    df = df[EXPECTED_COLUMNS].copy()

    for col in NUMERIC_COLUMNS:
        df[col] = pd.to_numeric(df[col], errors="coerce")

    # Alliance masks from location (this is the correct source of BLUE_/RED_)
    blue_mask = df["location"].str.startswith("BLUE_", na=False)
    red_mask = df["location"].str.startswith("RED_", na=False)

    # Ground truth from measured offsets + alliance hub near-center pose
    df["ground_truth_x_m"] = np.nan
    df["ground_truth_y_m"] = np.nan

    df.loc[blue_mask, "ground_truth_x_m"] = (
        df.loc[blue_mask, "measured_vertical_distance_to_shooter_m"] + BLUE_HUB_NEAR_CENTER_POSE["x"]
    )
    df.loc[blue_mask, "ground_truth_y_m"] = (
        df.loc[blue_mask, "measured_horizontal_distance_to_shooter_m"] + BLUE_HUB_NEAR_CENTER_POSE["y"]
    )

    df.loc[red_mask, "ground_truth_x_m"] = (
        df.loc[red_mask, "measured_vertical_distance_to_shooter_m"] + RED_HUB_NEAR_CENTER_POSE["x"]
    )
    df.loc[red_mask, "ground_truth_y_m"] = (
        df.loc[red_mask, "measured_horizontal_distance_to_shooter_m"] + RED_HUB_NEAR_CENTER_POSE["y"]
    )

    # Limelight errors
    df["limelight_climb_error_x_m"] = df["limelight_climb_x_m"] - df["ground_truth_x_m"]
    df["limelight_climb_error_y_m"] = df["limelight_climb_y_m"] - df["ground_truth_y_m"]
    df["limelight_climb_error_m"] = np.sqrt(
        df["limelight_climb_error_x_m"] ** 2 + df["limelight_climb_error_y_m"] ** 2
    )

    df["limelight_shooter_error_x_m"] = df["limelight_shooter_x_m"] - df["ground_truth_x_m"]
    df["limelight_shooter_error_y_m"] = df["limelight_shooter_y_m"] - df["ground_truth_y_m"]
    df["limelight_shooter_error_m"] = np.sqrt(
        df["limelight_shooter_error_x_m"] ** 2 + df["limelight_shooter_error_y_m"] ** 2
    )

    # Desired turret aim + robot heading
    df.loc[blue_mask, "relative_x_m"] = (
        df.loc[blue_mask, "ground_truth_x_m"] - BLUE_TOP_CENTER_POINT["x"]
    )
    df.loc[blue_mask, "relative_y_m"] = (
        df.loc[blue_mask, "ground_truth_y_m"] - BLUE_TOP_CENTER_POINT["y"]
    )

    df.loc[red_mask, "relative_x_m"] = (
        df.loc[red_mask, "ground_truth_x_m"] - RED_TOP_CENTER_POINT["x"]
    )
    df.loc[red_mask, "relative_y_m"] = (
        df.loc[red_mask, "ground_truth_y_m"] - RED_TOP_CENTER_POINT["y"]
    )

    # Turret aim bias in degrees (wrapped consistently)
    ideal_base_rad = np.arctan2(df["relative_y_m"], df["relative_x_m"])
    field_oriented_ideal_turret_aim_angle_rad = np.arctan2(
        np.sin(ideal_base_rad + np.pi),   # turret-forward offset
        np.cos(ideal_base_rad + np.pi),
    )

    field_oriented_real_turret_aim_angle_rad = np.arctan2(
        np.sin(df["desired_turret_aim_angle_rad"] + df["robot_heading_rad"]),
        np.cos(df["desired_turret_aim_angle_rad"] + df["robot_heading_rad"]),
    )

    turret_aim_bias_rad = np.arctan2(
        np.sin(field_oriented_real_turret_aim_angle_rad - field_oriented_ideal_turret_aim_angle_rad),
        np.cos(field_oriented_real_turret_aim_angle_rad - field_oriented_ideal_turret_aim_angle_rad),
    )

    df["turret_aim_bias_deg"] = np.degrees(turret_aim_bias_rad)

    return df


def _apply_camera_offset_compensation(
    df: pd.DataFrame,
    phi_rad: np.ndarray,
    delta_x_turret_m: float,
    delta_y_turret_m: float,
    suffix: str,
) -> float:
    cos_phi = np.cos(phi_rad)
    sin_phi = np.sin(phi_rad)

    predicted_error_x = cos_phi * delta_x_turret_m - sin_phi * delta_y_turret_m
    predicted_error_y = sin_phi * delta_x_turret_m + cos_phi * delta_y_turret_m

    df[f"predicted_camera_error_x_m{suffix}"] = predicted_error_x
    df[f"predicted_camera_error_y_m{suffix}"] = predicted_error_y

    df[f"limelight_shooter_compensated_x_m{suffix}"] = (
        df["limelight_shooter_x_m"] - df[f"predicted_camera_error_x_m{suffix}"]
    )
    df[f"limelight_shooter_compensated_y_m{suffix}"] = (
        df["limelight_shooter_y_m"] - df[f"predicted_camera_error_y_m{suffix}"]
    )

    df[f"limelight_shooter_compensated_error_x_m{suffix}"] = (
        df[f"limelight_shooter_compensated_x_m{suffix}"] - df["ground_truth_x_m"]
    )
    df[f"limelight_shooter_compensated_error_y_m{suffix}"] = (
        df[f"limelight_shooter_compensated_y_m{suffix}"] - df["ground_truth_y_m"]
    )
    df[f"limelight_shooter_compensated_error_m{suffix}"] = np.sqrt(
        df[f"limelight_shooter_compensated_error_x_m{suffix}"] ** 2
        + df[f"limelight_shooter_compensated_error_y_m{suffix}"] ** 2
    )

    return float(np.sqrt(np.mean(df[f"limelight_shooter_compensated_error_m{suffix}"] ** 2)))


def fit_and_apply_shooter_camera_xy_compensation(df: pd.DataFrame) -> dict:
    """
    Fits a fixed shooter-camera XY mounting bias in turret frame and applies a
    field-oriented correction using turret angle at each sample.

    Initial state assumption: turret angle aligned with robot heading.
    Therefore field turret angle is desired_turret_aim_angle_rad + robot_heading_rad.
    """
    phi_rad = (df["desired_turret_aim_angle_rad"] + df["robot_heading_rad"]).to_numpy()
    error_x = (df["limelight_shooter_x_m"] - df["ground_truth_x_m"]).to_numpy()
    error_y = (df["limelight_shooter_y_m"] - df["ground_truth_y_m"]).to_numpy()

    cos_phi = np.cos(phi_rad)
    sin_phi = np.sin(phi_rad)

    # Rotate field error back into turret frame and average.
    delta_x_turret_m = float(np.mean(cos_phi * error_x + sin_phi * error_y))
    delta_y_turret_m = float(np.mean(-sin_phi * error_x + cos_phi * error_y))

    rmse_before_m = float(np.sqrt(np.mean(df["limelight_shooter_error_m"] ** 2)))

    # Evaluate both signs to guard against frame-sign convention mismatches.
    rmse_after_plus_m = _apply_camera_offset_compensation(
        df, phi_rad, delta_x_turret_m, delta_y_turret_m, suffix="_plus"
    )
    rmse_after_minus_m = _apply_camera_offset_compensation(
        df, phi_rad, -delta_x_turret_m, -delta_y_turret_m, suffix="_minus"
    )

    if rmse_after_plus_m <= rmse_after_minus_m:
        selected_sign = +1
        selected_suffix = "_plus"
    else:
        selected_sign = -1
        selected_suffix = "_minus"

    df["predicted_camera_error_x_m"] = df[f"predicted_camera_error_x_m{selected_suffix}"]
    df["predicted_camera_error_y_m"] = df[f"predicted_camera_error_y_m{selected_suffix}"]
    df["limelight_shooter_compensated_x_m"] = df[
        f"limelight_shooter_compensated_x_m{selected_suffix}"
    ]
    df["limelight_shooter_compensated_y_m"] = df[
        f"limelight_shooter_compensated_y_m{selected_suffix}"
    ]
    df["limelight_shooter_compensated_error_x_m"] = df[
        f"limelight_shooter_compensated_error_x_m{selected_suffix}"
    ]
    df["limelight_shooter_compensated_error_y_m"] = df[
        f"limelight_shooter_compensated_error_y_m{selected_suffix}"
    ]
    df["limelight_shooter_compensated_error_m"] = df[
        f"limelight_shooter_compensated_error_m{selected_suffix}"
    ]

    for suffix in ["_plus", "_minus"]:
        for base_name in [
            "predicted_camera_error_x_m",
            "predicted_camera_error_y_m",
            "limelight_shooter_compensated_x_m",
            "limelight_shooter_compensated_y_m",
            "limelight_shooter_compensated_error_x_m",
            "limelight_shooter_compensated_error_y_m",
            "limelight_shooter_compensated_error_m",
        ]:
            del df[f"{base_name}{suffix}"]

    selected_delta_x = selected_sign * delta_x_turret_m
    selected_delta_y = selected_sign * delta_y_turret_m
    rmse_after_m = float(np.sqrt(np.mean(df["limelight_shooter_compensated_error_m"] ** 2)))

    return {
        "field_turret_angle_formula": "desired_turret_aim_angle_rad + robot_heading_rad",
        "selected_sign": selected_sign,
        "delta_x_turret_m": selected_delta_x,
        "delta_y_turret_m": selected_delta_y,
        "rmse_before_m": rmse_before_m,
        "rmse_after_m": rmse_after_m,
        "rmse_after_plus_m": rmse_after_plus_m,
        "rmse_after_minus_m": rmse_after_minus_m,
        "improvement_pct": (1.0 - rmse_after_m / rmse_before_m) * 100.0 if rmse_before_m > 0 else 0.0,
    }


def print_compensation_summary(summary: dict) -> None:
    delta_x = summary["delta_x_turret_m"]
    delta_y = summary["delta_y_turret_m"]

    print("\n=== Shooter Camera XY Compensation (angle-aware) ===")
    print(f"Field turret angle used: {summary['field_turret_angle_formula']}")
    print(f"Selected sign branch: {summary['selected_sign']:+d}")
    print(f"Fitted turret-frame camera delta_x (m): {delta_x:+.6f}")
    print(f"Fitted turret-frame camera delta_y (m): {delta_y:+.6f}")
    print(f"Shooter RMSE before compensation (m): {summary['rmse_before_m']:.6f}")
    print(f"Shooter RMSE after compensation  (m): {summary['rmse_after_m']:.6f}")
    print(f"Improvement (%): {summary['improvement_pct']:.2f}")
    print(
        f"Sign-check RMSE (+): {summary['rmse_after_plus_m']:.6f}, "
        f"(-): {summary['rmse_after_minus_m']:.6f}"
    )

    # Assuming config convention is +length forward, +width left and mount params are robot-frame
    # offsets that should move opposite the measured camera bias.
    length_candidate = CURRENT_SHOOTER_LENGTH_OFFSET_M - delta_x
    width_candidate = CURRENT_SHOOTER_WIDTH_OFFSET_M - delta_y

    print("\nCandidate DT_MK5N.yaml updates for limelight-shooter (assumed convention):")
    print(f"  lengthOffsetMeters: {CURRENT_SHOOTER_LENGTH_OFFSET_M:+.6f} -> {length_candidate:+.6f}")
    print(f"  widthOffsetMeters:  {CURRENT_SHOOTER_WIDTH_OFFSET_M:+.6f} -> {width_candidate:+.6f}")
    print("  (If this worsens error in robot code, flip the sign of both deltas.)")


def plot_nominal_vs_measured(df: pd.DataFrame) -> None:
    fig, ax = plt.subplots(figsize=(9, 6))

    for prefix, color in [("BLUE_", "blue"), ("RED_", "red")]:
        sub = df[df["location"].str.startswith(prefix, na=False)]
        if sub.empty:
            continue

        # nominal: circle + dashed line
        ax.plot(
            sub["limelight_climb_x_m"],
            sub["limelight_climb_y_m"],
            "o--",
            color=color,
            markerfacecolor="none",
            label=f"{prefix[:-1]} nominal",
        )

        # measured: dot scatter
        ax.scatter(
            sub["limelight_shooter_x_m"],
            sub["limelight_shooter_y_m"],
            color=color,
            marker=".",
            s=80,
            label=f"{prefix[:-1]} measured",
        )

        # ground truth: x marker
        ax.scatter(
            sub["ground_truth_x_m"],
            sub["ground_truth_y_m"],
            color=color,
            marker="x",
            s=60,
            linewidths=1.5,
            label=f"{prefix[:-1]} ground truth",
        )

        # compensated shooter (if available)
        if "limelight_shooter_compensated_x_m" in sub.columns:
            ax.scatter(
                sub["limelight_shooter_compensated_x_m"],
                sub["limelight_shooter_compensated_y_m"],
                color=color,
                marker="+",
                s=90,
                linewidths=1.5,
                label=f"{prefix[:-1]} shooter compensated",
            )

    ax.set_xlabel("Horizontal Distance to Shooter (m)")
    ax.set_ylabel("Vertical Distance to Shooter (m)")
    ax.set_title("Field Measurements: Nominal vs Measured vs Ground Truth")
    ax.grid(True, linestyle=":", alpha=0.6)
    ax.legend()
    ax.axis("equal")
    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    csv_file = Path(__file__).resolve().parents[1] / "calibration" / "mwr_field_measurement.csv"
    df = load_field_measurement_csv(csv_file)
    summary = fit_and_apply_shooter_camera_xy_compensation(df)
    print(f"Loaded {len(df)} rows from: {csv_file}")
    print_compensation_summary(summary)
    plot_nominal_vs_measured(df)
    print(
        df[
            [
                "ground_truth_x_m",
                "ground_truth_y_m",
                "limelight_climb_error_x_m",
                "limelight_climb_error_y_m",
                "limelight_climb_error_m",
                "limelight_shooter_error_x_m",
                "limelight_shooter_error_y_m",
                "limelight_shooter_error_m",
                "limelight_shooter_compensated_error_x_m",
                "limelight_shooter_compensated_error_y_m",
                "limelight_shooter_compensated_error_m",
                "turret_aim_bias_deg",
            ]
        ]
    )

