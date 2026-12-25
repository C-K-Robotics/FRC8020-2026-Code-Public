import numpy as np
import matplotlib.pyplot as plt


# SHOOTER_VELOCITY_RPM_COEFFS = [2342.43910165, 168.15046182, -49.6938947, -63.88781983, 70.69482969,
#         -21.39495806, 8.2507404, -17.84758918, 15.44700541, -4.86952947]
# SHOOTER_ANGLE_DEG_COEFFS = [8.64327188e+01, -3.53649268e+00,  4.65836876e+00, -5.25273993e-01,
#         9.82565095e-01, -5.08614541e-01, 4.74660671e-02, -1.51050915e-01, 1.55514678e-01, -5.91781425e-02]

COEFFS_DICT = {
    # "a": {
    #     "velocity": [2.11405064e+03, 1.52839577e+02, -7.14670152e+01, -2.06018527e+01, -6.21501734e+00, 4.46895495e+00, 2.53266026e+00, -1.67138382e+00, 1.61139687e+00, -4.53281831e-01],
    #     "angle": [9.83229787e+01, -1.28240547e+01, 1.04955246e+01, 1.61955867e+00, -1.39319117e+00, 7.39578644e-01, -1.03428834e-01, 6.51389306e-02, -6.08387629e-02, 2.00002152e-02],
    #     "line_style": ":",
    # },
    # "b": {
    #     "velocity": [1811.47355102, 518.91291289, -588.28251246, -131.64325802, 302.49528541, -185.49994381, 11.38255523, -38.99084942, 47.50033641, -20.28993269],
    #     "angle": [62.94376091, 11.58150256, -15.78990361, -3.39999558, 9.00982449, -5.72469716, 0.23438908, -0.93679432, 1.17338801, -0.48771419],
    #     "line_style": ":",
    # },
    "before-central-illinois-all-kind": {
        "velocity": [757.80099026, 1285.20767159, -1596.15268695, -315.81958577, 794.95632206, -487.89749076, 25.98088166, -98.43032916, 121.43358516, -49.92215595],
        "angle": [68.77971165, 10.00202821, -14.42376624, -3.66732892, 10.13120072, -6.27605587, 0.29933783, -1.25656385, 1.53742515, -0.61707768],
        "line_style": "--",
    },
    "before-central-illinois-all-kind-with-compensation": {
        "velocity": [757.80099026, 1285.20767159, -1596.15268695, -315.81958577, 794.95632206, -487.89749076, 25.98088166, -98.43032916, 121.43358516, -49.92215595],
        "angle": [68.77971165, 10.00202821, -14.42376624, -3.66732892, 10.13120072, -6.27605587, 0.29933783, -1.25656385, 1.53742515, -0.61707768],
        "line_style": "--",
    },
    # "before-central-illinois-15-mm": {
    #     "velocity": [2342.43910165, 168.15046182, -49.6938947, -63.88781983, 70.69482969, -21.39495806, 8.2507404, -17.84758918, 15.44700541, -4.86952947],
    #     "angle": [8.64327188e+01, -3.53649268e+00,  4.65836876e+00, -5.25273993e-01, 9.82565095e-01, -5.08614541e-01, 4.74660671e-02, -1.51050915e-01, 1.55514678e-01, -5.91781425e-02],
    #     "line_style": ":"
    # },
    # "before-central-illinois-23-mm": {
    #     "velocity": [1131.5387352134003, 737.3414228359434, -766.0703081021968, -131.5661938305684, 262.6517109654974, -147.47585266249516, 7.54500595001457, -20.68901216116663, 22.69053120001368, -8.88452586942799],
    #     "angle": [83.51892363557963, -1.0315832477685618, 2.158287861471712, -0.9205403032100293, 1.7897055718473427, -0.8893230469511793, 0.0647305199330368, -0.20349893010631032, 0.20799700437899243, -0.07086886015296034],
    #     "line_style": ":"
    # },
    "mwr-all-kind-0.4-m-height-with-correction": {
        "velocity": [2909.37040113928, -833.0891660019252, 971.9676099392315, 247.48312464934997, -457.1897377271444, 201.5438127608343, -17.337201267071805, 38.062979573408576, -25.311112231080642, 1.4303890036176057],
        "angle": [129.11004661227298, -44.41829911393846, 44.079234151672374, 10.3188445020888, -17.982661393015277, 9.48423253659971, -0.7838557556584504, 1.862913941955953, -1.9189452149123118, 0.6524814665871888],
        "line_style": "-"
    },
    "mwr-all-kind-0.4-m-height-without-correction": {
        "velocity": [2579.65482877066, -716.5981311617811, 682.6802368769809, 247.32940867429173, -341.6076726982765, 156.0397322146683, -18.39294937970726, 24.028832919586293, -10.348286397155206, -6.834151434541717],
        "angle": [121.44555603322469, -43.35844025039735, 40.0963790178538, 11.196633758725769, -18.102408686991478, 10.071341285400768, -0.9305734501974285, 2.0674030729661697, -2.233904480234295, 0.8057029493871224],
        "line_style": "-"
    },
    "mwr-all-kind-0.4-m-height-with-correction-0.47-drag": {
        "velocity": [2567.857703571335, -443.9716323080292, 959.7410636485771, 135.6016677717668, -403.4129628054182, 233.38877279034264, -8.382391690970621, 29.53654259288968, -29.916456185539545, 3.509716145194055],
        "angle": [121.47898698519546, -34.0155499130946, 43.75961006322019, 7.20699162176658, -16.055679089827617, 9.838466600599563, -0.5129412476531954, 1.5127907642721232, -1.8571133162377316, 0.645615398932951],
        "line_style": "-"
    },
    "mwr-all-kind-0.4-m-height-with-correction-0.60-drag": {
        "velocity": [2945.9140806024343, -763.8274455487084, 1197.4698597630959, 215.16351882128575, -533.772134643257, 279.450424290715, -14.214421127741389, 45.00797167549532, -41.186526926023504, 6.639131554452256],
        "angle": [128.6192633950099, -40.59748985272522, 48.39326184956287, 8.877340066962086, -18.876281094333248, 10.848168005548121, -0.6436322379380357, 1.876757921170472, -2.135383978758253, 0.7309356891525591],
        "line_style": "-"
    },
    "mwr-all-kind-0.4-m-height-with-correction-0.65-drag": {
        "velocity": [2901.531723515989, -738.1845011235329, 1133.7303634235134, 209.87076261460513, -507.3451730940273, 258.9081629444025, -13.72821800432871, 42.05410080241413, -36.79581229305802, 4.793892969140558],
        "angle": [128.53874855924377, -40.80392417487399, 48.00534492505673, 8.943520151491288, -18.82474538928522, 10.735127475163821, -0.6495016093562143, 1.8795844524665006, -2.122790159407555, 0.7239682440912829],
        "line_style": "-"
    },
    "mwr-soft-kind-0.4-m-height-without-correction": {
        "velocity": [1776.6773375564405, 24.813553494316427, -54.60078275075843, 12.260492594825543, 4.750776961018922, -7.430074662449393, -0.7220751895818864, -1.596295497412491, 3.0814292217418258, -1.1606462039990855],
        "angle": [106.08822487389696, -23.510199395752018, 15.57688126200637, 3.296264654059483, -3.616788963010165, 1.145433173598485, -0.17290282275435587, 0.20229735500182722, -0.10547776649407403, 0.03524338107659064],
        "line_style": "-"
    },
    "mwr-soft-kind-0.8-m-height-with-correction": {
        "velocity": [1744.4672134621187, 137.40559446697083, -165.59848985812755, -15.727581821573036, 54.62293316699525, -28.180016579673982, 1.0318398081182352, -6.175188880880118, 6.620437929833237, -2.244513392790452],
        "angle": [95.67817675255574, -10.888026177090023, 8.633209472126024, 0.5020584821832039, -0.18812838433758733, -0.12617111558585836, 0.004554344607523575, -0.10371063175574347, 0.13825181586420898, -0.04797774036549285],
        "line_style": "-"
    },
    "mwr-15-mm-0.4-m-height-with-correction": {
        "velocity": [1760.9456150292685, 143.6333566851192, -139.38536669649793, -23.187857256708764, 65.07391488390218, -40.74842496435684, 3.4962968686521663, -12.384142022595963, 14.22571015970076, -5.525665634407655],
        "angle": [116.95974352347504, -32.053533303538956, 21.733463474511797, 4.904159155877798, -6.041517752926684, 2.224922209725806, -0.2608485355986687, 0.40019098277597565, -0.29113499596623704, 0.08523883344182304],
        "line_style": "-"
    },
    "mwr-15-mm-0.4-m-height-with-correction-0.47-drag": {
        "velocity": [1944.3507561386207, -38.86850536497795, -8.826898139086428, 24.429600325153665, -3.7744704554679913, -12.53476598270914, -0.5786321480283512, -3.9907460604973486, 7.352280914389537, -3.550995691249986],
        "angle": [109.93359002838508, -25.860473014787484, 17.78016731382685, 3.473190558637665, -4.176830338553397, 1.4577346170805814, -0.1636451354532653, 0.21706743257270394, -0.11984971259275135, 0.046654610298149546],
        "line_style": "-"
    },
    "mwr-15-mm-0.45-m-height-with-correction-0.47-drag": {
        "velocity": [1945.2662541096347, -27.489070468673084, -32.2955368996338, 21.233083597737114, 7.027981909614714, -16.104622160576955, -0.3753055177505864, -5.121881193297376, 8.097593767454121, -3.6247761732453947],
        "angle": [111.3081996622722, -25.043414164443355, 19.03998425926025, 3.0703353675907294, -4.425361314607082, 1.5987562135461866, -0.12269589280805349, 0.23238986237733972, -0.14229782984484451, 0.03931005310253921],
        "line_style": "-"
    },
    "mwr-15-mm-0.5-m-height-with-correction-0.47-drag": {
        "velocity": [1950.0457195031884, -2.39635490672827, -38.55508222924248, 11.299793776538708, 10.823282474008332, -18.965478536956116, 0.5949200611386942, -5.481591406951492, 8.571709374314988, -3.9516290395215643],
        "angle": [108.66570153000077, -23.054680172058312, 16.767329741847888, 2.8149055325448344, -3.307301218640144, 1.3039964176884824, -0.12438106030857554, 0.11670676328010288, -0.07259586813792396, 0.034808358892046254],
        "line_style": "-"
    },
    "mwr-15-mm-0.65-m-height-with-correction-0.47-drag": {
        "velocity": [2016.2706468418826, -7.105013606428798, -62.85813916801719, 10.65327269067587, 24.186758116353424, -21.408664123462184, 0.512663421977595, -7.029018474163466, 9.207665576252614, -3.653091327058471],
        "angle": [98.37253199041857, -13.413920805719053, 11.058966573047446, 0.6834693793253583, -0.621949958521072, 0.2039285786669185, 0.0166133579251877, -0.1327437463179253, 0.13809747380083737, -0.04228201331115433],
        "line_style": "-"
    },
}

MIN_SHOOTER_DISTANCE_METERS = 1.210 # meters
MAX_SHOOTER_DISTANCE_METERS = 5.855 # meters
NUM_OF_SHOOTER_DISTANCES    = 10

MIN_ELEVATION_ANGLE_DEGREES = 46.4  # degrees
MAX_ELEVATION_ANGLE_DEGREES = 74.4  # degrees

def sampleFrom3DPolynomialSurface(x, y, c):
    return c[0] \
            + y * (c[2] + y * (c[5] + y * c[9])) \
            + x * (c[1] + y * (c[4] + y * c[8])
                        + x * (c[3] + y * c[7] + x * c[6]))

def generateShooterCurve(shooter_velocity_rpm_coeffs, shooter_angle_deg_coeffs):
    shooter_distances = np.linspace(MIN_SHOOTER_DISTANCE_METERS, MAX_SHOOTER_DISTANCE_METERS, NUM_OF_SHOOTER_DISTANCES)
    shooter_velocities_rpm = [sampleFrom3DPolynomialSurface(d, 0.0, shooter_velocity_rpm_coeffs) for d in shooter_distances]
    shooter_angles_deg = [sampleFrom3DPolynomialSurface(d, 0.0, shooter_angle_deg_coeffs) for d in shooter_distances]

    return shooter_distances, shooter_velocities_rpm, shooter_angles_deg

def enable_hover_annotations(fig, ax1, ax2, scatter_meta):
    ann1 = ax1.annotate(
        "",
        xy=(0, 0),
        xytext=(10, 10),
        textcoords="offset points",
        bbox=dict(boxstyle="round", fc="w", alpha=0.85),
        arrowprops=dict(arrowstyle="->")
    )
    ann1.set_visible(False)

    ann2 = ax2.annotate(
        "",
        xy=(0, 0),
        xytext=(10, 10),
        textcoords="offset points",
        bbox=dict(boxstyle="round", fc="w", alpha=0.85),
        arrowprops=dict(arrowstyle="->")
    )
    ann2.set_visible(False)

    # NEW: cross-plot arrows to corresponding point
    cross_on_vel = ax1.annotate(
        "",
        xy=(0, 0),
        xytext=(16, 16),
        textcoords="offset points",
        arrowprops=dict(arrowstyle="->", color="black", lw=1.8)
    )
    cross_on_vel.set_visible(False)

    cross_on_ang = ax2.annotate(
        "",
        xy=(0, 0),
        xytext=(16, 16),
        textcoords="offset points",
        arrowprops=dict(arrowstyle="->", color="black", lw=1.8)
    )
    cross_on_ang.set_visible(False)

    def hide_all():
        changed = False
        for a in (ann1, ann2, cross_on_vel, cross_on_ang):
            if a.get_visible():
                a.set_visible(False)
                changed = True
        if changed:
            fig.canvas.draw_idle()

    def update_annotation(meta, ind):
        idx = ind["ind"][0]
        x = meta["x"][idx]
        y = meta["y"][idx]
        ann = ann1 if meta["ax"] is ax1 else ann2
        other = ann2 if ann is ann1 else ann1
        ann.xy = (x, y)

        if meta["ax"] is ax1:
            # hover velocity -> arrow on angle subplot
            text = (
                f"{meta['label']}\n"
                f"Distance (m): {x:.3f}\n"
                f"Velocity (RPM): {y:.3f}\n"
                f"Angle (deg): {meta['angle'][idx]:.3f}"
            )
            cross_on_ang.xy = (meta["x"][idx], meta["angle"][idx])
            cross_on_ang.set_visible(True)
            cross_on_vel.set_visible(False)
        else:
            # hover angle -> arrow on velocity subplot
            text = (
                f"{meta['label']}\n"
                f"Distance (m): {x:.3f}\n"
                f"Angle (deg): {y:.3f}\n"
                f"Velocity (RPM): {meta['velocity'][idx]:.3f}"
            )
            cross_on_vel.xy = (meta["x"][idx], meta["velocity"][idx])
            cross_on_vel.set_visible(True)
            cross_on_ang.set_visible(False)

        ann.set_text(text)
        ann.set_visible(True)
        other.set_visible(False)
        fig.canvas.draw_idle()

    def on_move(event):
        if event.inaxes not in (ax1, ax2):
            hide_all()
            return

        for sc, meta in scatter_meta:
            if meta["ax"] is not event.inaxes:
                continue
            hit, ind = sc.contains(event)
            if hit:
                update_annotation(meta, ind)
                return

        hide_all()

    fig.canvas.mpl_connect("motion_notify_event", on_move)

if __name__ == "__main__":
    fig_3d, ax_3d = plt.subplots(1, 1, figsize=(12, 6), subplot_kw=dict(projection="3d"))
    all_velocities = []

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 6))
    scatter_meta = []

    for name, coeffs in COEFFS_DICT.items():
        shooter_distances, shooter_velocities_rpm, shooter_angles_deg = generateShooterCurve(coeffs["velocity"], coeffs["angle"])
        if name.find("compensation") != -1:
            DISTANCE_AND_RPM_COMPENSATION_DATA = {
                "DISTANCE": [1.66, 1.99, 2.27, 2.51, 2.75, 3.0, 3.42, 3.8, 4.06, 4.21, 4.57, 4.82, 5.12, 5.31],
                "RPM":      [0, 30, 40, 80, 100, 100, 170, 170, 240, 280, 280, 280, 300, 300],
            }
            rpm_compensation = np.interp(shooter_distances, DISTANCE_AND_RPM_COMPENSATION_DATA["DISTANCE"], DISTANCE_AND_RPM_COMPENSATION_DATA["RPM"])
            shooter_velocities_rpm = shooter_velocities_rpm + rpm_compensation

        vel_arr = np.array(shooter_velocities_rpm)
        ang_arr = np.array(shooter_angles_deg)
        all_velocities.extend(vel_arr.tolist())

        ax1.plot(shooter_distances, shooter_velocities_rpm, linestyle=coeffs["line_style"])
        sc1 = ax1.scatter(shooter_distances, shooter_velocities_rpm, label=f"{name}")
        scatter_meta.append((
            sc1,
            {
                "ax": ax1,
                "label": f"{name}",
                "x": shooter_distances,
                "y": vel_arr,
                "velocity": vel_arr,
                "angle": ang_arr,
                "x_name": "Distance (m)",
                "y_name": "Velocity (RPM)",
            }
        ))

        ax2.plot(shooter_distances, shooter_angles_deg, linestyle=coeffs["line_style"])
        sc2 = ax2.scatter(shooter_distances, shooter_angles_deg, label=f"{name}")
        scatter_meta.append((
            sc2,
            {
                "ax": ax2,
                "label": f"{name}",
                "x": shooter_distances,
                "y": ang_arr,
                "velocity": vel_arr,
                "angle": ang_arr,
                "x_name": "Distance (m)",
                "y_name": "Angle (deg)",
            }
        ))

        ax_3d.plot(shooter_distances, shooter_angles_deg, shooter_velocities_rpm, linestyle=coeffs["line_style"])
        ax_3d.scatter(shooter_distances, shooter_angles_deg, shooter_velocities_rpm, label=name)


    ax1.set_xlabel("Distance (m)")
    ax1.set_ylabel("Velocity (RPM)")
    ax1.grid()
    ax1.legend()

    ax2.plot([MIN_SHOOTER_DISTANCE_METERS, MAX_SHOOTER_DISTANCE_METERS], [MIN_ELEVATION_ANGLE_DEGREES, MIN_ELEVATION_ANGLE_DEGREES], "k--", label="Min Elevation Angle")
    ax2.plot([MIN_SHOOTER_DISTANCE_METERS, MAX_SHOOTER_DISTANCE_METERS], [MAX_ELEVATION_ANGLE_DEGREES, MAX_ELEVATION_ANGLE_DEGREES], "k--", label="Max Elevation Angle")
    ax2.set_xlabel("Distance (m)")
    ax2.set_ylabel("Angle (deg)")
    ax2.grid()

    # Build angle-limit planes across visible velocity range (not z=0)
    z_min = float(np.min(all_velocities))
    z_max = float(np.max(all_velocities))

    x_plane = np.array([
        [MIN_SHOOTER_DISTANCE_METERS, MAX_SHOOTER_DISTANCE_METERS],
        [MIN_SHOOTER_DISTANCE_METERS, MAX_SHOOTER_DISTANCE_METERS]
    ], dtype=float)

    y_plane_min = np.full_like(x_plane, MIN_ELEVATION_ANGLE_DEGREES, dtype=float)
    y_plane_max = np.full_like(x_plane, MAX_ELEVATION_ANGLE_DEGREES, dtype=float)

    z_plane = np.array([
        [z_min, z_min],
        [z_max, z_max]
    ], dtype=float)

    ax_3d.plot_surface(x_plane, y_plane_min, z_plane, color="gray", alpha=0.2)
    ax_3d.plot_surface(x_plane, y_plane_max, z_plane, color="gray", alpha=0.2)

    ax_3d.set_xlabel("Distance (m)")
    ax_3d.set_ylabel("Angle (deg)")
    ax_3d.set_zlabel("Velocity (RPM)")
    ax_3d.grid(True, linestyle=':', alpha=0.6)
    ax_3d.legend(loc="lower right")

    enable_hover_annotations(fig, ax1, ax2, scatter_meta)

    plt.show()