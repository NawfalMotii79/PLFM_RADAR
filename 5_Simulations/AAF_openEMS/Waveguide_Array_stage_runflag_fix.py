# -*- coding: utf-8 -*-
"""
PHASED ARRAY OF DIELECTRIC-FILLED SLOTTED WAVEGUIDES @ 10.5 GHz
N parallel waveguide sticks (each = the validated 32-slot resonant array from
Waveguide.py), stacked at lambda0/2 pitch, each stick fed by its own
50-Ohm probe with a progressive phase shift for ELEVATION beam steering.

RADAR ORIENTATION: the sticks are stacked VERTICALLY (sim X-axis = radar
vertical). Phase steering moves the beam in ELEVATION; AZIMUTH is scanned
mechanically by rotating the whole antenna 360 deg with a motor, so the
narrow along-stick pattern (set by the 32 slots) is the azimuth beam.

Phase is implemented as a per-port TIME DELAY: dt = DELTA_PHASE/(360*f0).
Exact at f0; across the band it acts as true-time-delay (no beam squint).
Steering law at lambda0/2 pitch:  sin(elev_steer) = DELTA_PHASE_DEG / 180.

USER SELECTIONS (section 1):
  NUM_WAVEGUIDES   - number of sticks (2..16). RUNTIME grows linearly!
  DELTA_PHASE_DEG  - constant phase step between adjacent sticks [degrees]
  STICK_SLL        - taper across sticks -> ELEVATION sidelobes
                     (None = uniform, -13dB)
  SLL_TARGET       - per-stick slot taper -> AZIMUTH sidelobes (along stick)

Outputs: active S11 per port, Zin, far-field directivity / gain / 3D pattern,
measured vs predicted elevation steering angle.

NOTE: this is a reconstruction of Waveguide_Array.py as it stood right after
the run-flag fix (section 11 `if 0:` -> `if 1:`) - i.e. the mesh recheck
(port/pin edges, ground-plane fix) had already landed, but the fill_lines
sliver fix, the Prad/Dmax sign fix, and the coaxial-cable feed all came
later in the session. Kept as a snapshot/comparison copy on request.
"""

import os
import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401

from CSXCAD import ContinuousStructure
from openEMS import openEMS
from openEMS.physical_constants import *
from wakepy import keep

# This context manager prevents the machine from sleeping while running
with keep.running():
    # Insert your long-running script logic here
    print("This will continue running even if you lock the screen.")

# =============================================================================
# 1. USER SELECTIONS + DESIGN PARAMETERS
# =============================================================================

# ----- ARRAY SELECTIONS -----
NUM_WAVEGUIDES =16       # number of sticks. 16 = full radar. START SMALL:
                         # 2-4 sticks validate coupling/steering in hours;
                         # 16 sticks is a multi-day run on a desktop.
DELTA_PHASE_DEG = 0.0   # phase step between adjacent sticks [deg]
                         # elevation: 0=broadside, 30=>9.6deg, 60=>19.5deg,
                         # 90=>30deg above/below horizon
STICK_SLL = None #-25          # amplitude taper across sticks [dB SLL target]
                         # -> ELEVATION sidelobes. None => uniform (-13dB)
GROUND_PLANE_BETWEEN = True  # metal plates between stick tops (one continuous
                             # ground plane -> less edge-diffraction ripple)
GND_PLANE_THICKNESS = 0.1   # [mm] thickness of that shared ground plane sheet
SAVE_FIELD_DUMP = False  # E-field dump of the whole array eats disk; off by
                         # default for multi-stick runs
# ----------------------------

# Operating frequency
f0 = 10.5e9
c = C0
lambda0 = c / f0

# Stick pitch: lambda0/2 (required for grating-lobe-free steering)
WG_PITCH = lambda0 / 2 * 1000   # 14.286 mm

# Dielectric properties (Alumina)
er = 2.1
loss_tan = 0.0003
sigma = loss_tan * 2 * np.pi * f0 * EPS0 * er

# Waveguide dimensions (in mm)
a = 11.322
b = 5.661
wall_thickness = 0.5

# Slot parameters (from the validated single-stick design)
num_slots = 32

lambda_d = lambda0 / np.sqrt(er)
fc10 = c / (2 * a * 1e-3 * np.sqrt(er))
lambda_g = lambda_d / np.sqrt(1 - (fc10 / f0)**2)
lambda_g_mm = lambda_g * 1000
quarter_wavelength = lambda_g_mm / 4
slot_spacing = lambda_g_mm / 2                      # lambda_g_mm / 4 same-side, in-phase

# ----- PER-STICK TUNING KNOBS (carry over your tuned values!) -----
SLOT_LENGTH = 11.008     # set to your tuned value from the single-stick run
PIN_LEN_FACTOR = 0.65  # idem
OFFSET_SCALE = 1.0     # idem
# ------------------------------------------------------------------

slot_width = 1.428
OFFSET_QUANT = 0.1     # 0.1 for the final run (finer taper, ~2x runtime)
OFFSET_MAX = a/2.0 
SLL_TARGET = -30       # along-stick slot taper -> AZIMUTH sidelobes;
                       # -30 recommended for final (use with OFFSET_QUANT=0.1)

# Coaxial pin feed
pin_r = 0.571
port_h = 0.5
feed_R = 50.0
pin_length = 3.21 #3.3

pin_y_tip = wall_thickness + port_h + pin_length  # absolute Y of the pin tip
if pin_y_tip > b:
    print(f"WARNING: pin tip at y={pin_y_tip:.3f} mm is past the waveguide "
          f"outer wall (b={b:.3f} mm) -> probe pokes through the top wall. "
          f"Check port_h/pin_length.")

if NUM_WAVEGUIDES > 1 and WG_PITCH < a:
    raise ValueError("Stick pitch smaller than stick width!")

# =============================================================================
# 2. WAVEGUIDE ANALYSIS (same physics as single stick)
# =============================================================================


feeder_z = wall_thickness + quarter_wavelength
first_slot_position = feeder_z + lambda_g_mm / 2
slot_positions_z = first_slot_position + np.arange(num_slots) * slot_spacing
last_slot_position = slot_positions_z[-1]
back_inner_face = last_slot_position + quarter_wavelength
column_length = back_inner_face + wall_thickness

# Predicted ELEVATION steering angle (from broadside, in the X-Y plane =
# the vertical plane of the radar)
sin_steer = (DELTA_PHASE_DEG / 360.0) * (lambda0 * 1000) / WG_PITCH
if abs(sin_steer) <= 1:
    elev_steer = np.degrees(np.arcsin(sin_steer))
else:
    elev_steer = None  # beyond visible space

array_width = (NUM_WAVEGUIDES - 1) * WG_PITCH + a

print("=" * 70)
print(f"PHASED ARRAY: {NUM_WAVEGUIDES} x 32-SLOT WAVEGUIDE STICKS @ "
      f"{f0/1e9:.2f} GHz")
print("=" * 70)
print(f"Stick pitch      : {WG_PITCH:.2f} mm (lambda0/2, vertical stack)")
print(f"Stack height     : {array_width:.1f} mm, stick length "
      f"{column_length:.1f} mm")
print(f"Phase step       : {DELTA_PHASE_DEG:.1f} deg  =>  time delay "
      f"{(DELTA_PHASE_DEG/360.0)/f0*1e12:.2f} ps/stick")
if elev_steer is not None:
    print(f"Predicted beam   : {elev_steer:+.1f} deg from broadside "
          f"(ELEVATION; azimuth is scanned by motor rotation)")
else:
    print("WARNING: |DELTA_PHASE| too large -> beam outside visible space!")
print(f"Stick taper      : {STICK_SLL if STICK_SLL else 'uniform'} "
      f"| slot taper: {SLL_TARGET} dB")

# =============================================================================
# 3. SLOT SYNTHESIS (identical for every stick)
# =============================================================================

def taylor_window(n, sll=-25):
    A = abs(sll) / 20
    R = 10 ** A
    B = (1 / np.pi) * np.arccosh(R)
    w = np.kaiser(n, np.pi * B)
    return w / np.max(w)

weights = taylor_window(num_slots, sll=SLL_TARGET)
g_n = weights**2 / np.sum(weights**2)

K_stevenson = (2.09 * (lambda_g_mm / (lambda0 * 1000)) * (a / b)
               * np.cos(np.pi * (lambda0 * 1000) / (2 * lambda_g_mm))**2)

slot_offsets = (a / np.pi) * np.arcsin(np.sqrt(np.clip(g_n / K_stevenson, 0, 1)))
slot_offsets *= OFFSET_SCALE
slot_offsets = np.round(slot_offsets / OFFSET_QUANT) * OFFSET_QUANT
slot_offsets = 1.789* (np.clip(slot_offsets, OFFSET_QUANT, OFFSET_MAX))**0

for j in range(num_slots):
    slot_offsets[j]= ((-1)**j)*slot_offsets[j]
slot_lengths = SLOT_LENGTH * np.ones(num_slots)

print(f"\nSlot offsets (same for all sticks): "
      f"{slot_offsets.min():.2f} - {slot_offsets.max():.2f} mm, "
      f"sum(g)={np.sum(g_n):.3f}")

# Amplitude weights across sticks (azimuth sidelobe taper)
if STICK_SLL is not None and NUM_WAVEGUIDES > 2:
    stick_weights = taylor_window(NUM_WAVEGUIDES, sll=STICK_SLL)
else:
    stick_weights = np.ones(NUM_WAVEGUIDES)

# Per-stick excitation delays (>= 0)
delays = np.arange(NUM_WAVEGUIDES) * (DELTA_PHASE_DEG / 360.0) / f0
delays = delays - delays.min()

print("\nStick feed table:")
print(f"{'stick':>6} {'x0 [mm]':>9} {'amplitude':>10} {'delay [ps]':>11}")
stick_x0 = np.arange(NUM_WAVEGUIDES) * WG_PITCH
for k in range(NUM_WAVEGUIDES):
    print(f"{k+1:>6} {stick_x0[k]:>9.2f} {stick_weights[k]:>10.3f} "
          f"{delays[k]*1e12:>11.2f}")

# =============================================================================
# 4. SETUP SIMULATION
# =============================================================================

Sim_Path = os.path.join(os.getcwd(),
                        f'WG_Array_{NUM_WAVEGUIDES}sticks_'
                        f'dphi{DELTA_PHASE_DEG:.0f}')
if not os.path.exists(Sim_Path):
    os.makedirs(Sim_Path)
print(f"\nSimulation folder: {Sim_Path}")

# Layout figure
fig, ax = plt.subplots(figsize=(14, 6))
for k in range(NUM_WAVEGUIDES):
    x0 = stick_x0[k]
    ax.add_patch(plt.Rectangle((0, x0), column_length, a, fill=False, lw=1.0))
    for n in range(num_slots):
        ax.add_patch(plt.Rectangle(
            (slot_positions_z[n] - slot_lengths[n]/2,
             (x0 + a/2 + slot_offsets[n]) - slot_width/2),
            slot_lengths[n], slot_width, color='C0'))
    ax.plot(feeder_z, x0 + a/2, 'r*', ms=8)
ax.set_xlim(-10, column_length + 10)
ax.set_ylim(-5, stick_x0[-1] + a + 5)
ax.set_xlabel('z (mm)')
ax.set_ylabel('x (mm)')
ax.set_title(f'{NUM_WAVEGUIDES}-stick array layout, seen from broadside '
             f'(x = radar vertical; stars = probes)')
plt.tight_layout()
plt.savefig(os.path.join(Sim_Path, 'Array_Layout.png'), dpi=200)
plt.close(fig)
print("Array layout saved: Array_Layout.png")

unit = 1e-3
f_start = 9e9
f_stop = 12e9
mesh_res_air = lambda0 / 25 / unit
mesh_res_diel = lambda_d / 20 * 1000

# =============================================================================
# 5. SETUP FDTD
# =============================================================================

FDTD = openEMS(EndCriteria=1e-3)
FDTD.SetGaussExcite(0.5 * (f_start + f_stop), 0.5 * (f_stop - f_start))
FDTD.SetBoundaryCond(['PML_8'] * 6)

# =============================================================================
# 6. BUILD MESH
# =============================================================================

CSX = ContinuousStructure()
FDTD.SetCSX(CSX)
mesh = CSX.GetGrid()
mesh.SetDeltaUnit(unit)

air_pad = 20  # mm

def fill_lines(hard_points, max_step):
    pts = np.unique(np.round(np.asarray(hard_points, dtype=float), 3))
    out = [pts[0]]
    for p1, p2 in zip(pts[:-1], pts[1:]):
        n_seg = max(1, int(np.ceil((p2 - p1) / max_step)))
        out.extend(np.linspace(p1, p2, n_seg + 1)[1:])
    return np.array(out)

# --- X: fine mesh per stick; gaps between sticks graded by SmoothMeshLines ---
strip_half = OFFSET_MAX + slot_width / 2 + 2 * OFFSET_QUANT
x_lines = []
for k in range(NUM_WAVEGUIDES):
    x0 = stick_x0[k]
    fx = x0 + a / 2
    strip = fx + np.arange(-strip_half, strip_half + 1e-6, OFFSET_QUANT)
    hard = np.concatenate(([x0, x0 + wall_thickness,
                            x0 + a - wall_thickness, x0 + a,
                            fx - pin_r, fx + pin_r],   # port/pin edges
                           strip))
    x_lines.append(fill_lines(hard, mesh_res_diel))
x_lines = np.unique(np.round(np.concatenate(x_lines), 3))
mesh.AddLine('x', np.concatenate(([-air_pad], x_lines,
                                  [stick_x0[-1] + a + air_pad])))

# --- Y ---
hard_y = [0, wall_thickness, wall_thickness + port_h, pin_y_tip,
          b - wall_thickness, b]
if GROUND_PLANE_BETWEEN:
    hard_y.append(-GND_PLANE_THICKNESS)   # bottom face of the shared gnd sheet
y_lines = fill_lines(hard_y, mesh_res_diel)
mesh.AddLine('y', np.concatenate(([-air_pad], y_lines, [b + air_pad])))

# --- Z ---
hard_z = [0, wall_thickness, feeder_z - pin_r, feeder_z + pin_r,
          back_inner_face, column_length]
for n in range(num_slots):
    hard_z.append(slot_positions_z[n] - slot_lengths[n] / 2)
    hard_z.append(slot_positions_z[n] + slot_lengths[n] / 2)
z_lines = fill_lines(hard_z, mesh_res_diel)
mesh.AddLine('z', np.concatenate(([-air_pad], z_lines,
                                  [column_length + air_pad])))

# =============================================================================
# 7. MATERIALS
# =============================================================================

wg_metal = CSX.AddMetal('wg_metal')
gnd_metal = CSX.AddMetal('gnd_metal')


pin_metal = CSX.AddMetal('pin_metal')
substrate = CSX.AddMaterial('substrate', epsilon=er, kappa=sigma)

# =============================================================================
# 8. BUILD ALL WAVEGUIDE STICKS
# =============================================================================

print("\nBuilding geometry...")

ports = []

for k in range(NUM_WAVEGUIDES):
    x0 = stick_x0[k]

    # Walls
    wg_metal.AddBox(priority=10, start=[x0, 0, 0],
                    stop=[x0 + a, wall_thickness, column_length])   # bottom
    wg_metal.AddBox(priority=10, start=[x0, 0, 0],
                    stop=[x0 + wall_thickness, b, column_length])   # left
    wg_metal.AddBox(priority=10, start=[x0 + a - wall_thickness, 0, 0],
                    stop=[x0 + a, b, column_length])                # right
    wg_metal.AddBox(priority=10, start=[x0, 0, 0],
                    stop=[x0 + a, b, wall_thickness])               # front
    wg_metal.AddBox(priority=10, start=[x0, 0, back_inner_face],
                    stop=[x0 + a, b, column_length])                # back short

    # Alumina fill
    substrate.AddBox(priority=5,
                     start=[x0 + wall_thickness, wall_thickness,
                            wall_thickness],
                     stop=[x0 + a - wall_thickness, b - wall_thickness,
                           back_inner_face])

    # Top wall with slots
    prev_z = 0
    for n in range(num_slots):
        z_start = slot_positions_z[n] - slot_lengths[n] / 2
        z_stop = slot_positions_z[n] + slot_lengths[n] / 2
        xs = x0 + a / 2 + slot_offsets[n] - slot_width / 2
        xe = x0 + a / 2 + slot_offsets[n] + slot_width / 2
        if prev_z < z_start:
            wg_metal.AddBox(priority=10,
                            start=[x0, b - wall_thickness, prev_z],
                            stop=[x0 + a, b, z_start])
        wg_metal.AddBox(priority=10,
                        start=[x0, b - wall_thickness, z_start],
                        stop=[xs, b, z_stop])
        wg_metal.AddBox(priority=10,
                        start=[xe, b - wall_thickness, z_start],
                        stop=[x0 + a, b, z_stop])
        prev_z = z_stop
    if prev_z < column_length:
        wg_metal.AddBox(priority=10,
                        start=[x0, b - wall_thickness, prev_z],
                        stop=[x0 + a, b, column_length])

    # Feed: port gap on top of the floor metal, pin above it
    fx = x0 + a / 2
    port_y_start = -GND_PLANE_THICKNESS
    port_y_stop = wall_thickness + port_h
    port = FDTD.AddLumpedPort(
        port_nr=k + 1,
        R=feed_R,
        start=[fx - pin_r, port_y_start, feeder_z - pin_r],
        stop=[fx + pin_r, port_y_stop, feeder_z + pin_r],
        p_dir='y',
        excite=float(stick_weights[k]),
        delay=float(delays[k]),
        priority=5
    )
    ports.append(port)
    pin_metal.AddBox(priority=10,
                     start=[fx - pin_r, port_y_stop, feeder_z - pin_r],
                     stop=[fx + pin_r, port_y_stop+pin_length, feeder_z + pin_r])

    print(f"  Stick {k+1}/{NUM_WAVEGUIDES} done "
          f"(amp={stick_weights[k]:.3f}, delay={delays[k]*1e12:.1f}ps)")

# Shared ground plane filling the gaps between stick tops

if GROUND_PLANE_BETWEEN:
    for k in range(NUM_WAVEGUIDES - 1):
        gnd_metal.AddBox(priority=10,
                        start=[stick_x0[k], 0, 0],
                        stop=[stick_x0[k + 1] + a, -GND_PLANE_THICKNESS,
                              column_length])


# =============================================================================
# 9. OPTIONAL FIELD DUMP
# =============================================================================

if SAVE_FIELD_DUMP:
    Et = CSX.AddDump('Et', file_type=0, sub_sampling=[4, 4, 4])
    Et.AddBox([0, 0, 0], [stick_x0[-1] + a, b, column_length])

# =============================================================================
# 10. SMOOTH MESH + NF2FF + XML
# =============================================================================

mesh.SmoothMeshLines('all', mesh_res_air, 1.4)

nx = len(mesh.GetLines('x'))
ny = len(mesh.GetLines('y'))
nz = len(mesh.GetLines('z'))
n_cells = nx * ny * nz
print(f"\nMesh: {nx} x {ny} x {nz} = {n_cells/1e6:.1f} Mcells")
if n_cells > 10e6:
    print("  WARNING: >10 Mcells - expect a VERY long run (day(s) on a")
    print("  desktop). Consider fewer sticks for tuning iterations, or")
    print("  EndCriteria=1e-3 in section 5.")

nf2ff = FDTD.CreateNF2FFBox()

CSX_file = os.path.join(Sim_Path, 'waveguide_array.xml')
CSX.Write2XML(CSX_file)
print(f"XML file written: {CSX_file}")

if 1:  # Open in AppCSXCAD for inspection
    try:
        from CSXCAD import AppCSXCAD_BIN
        print("\nOpening AppCSXCAD for geometry verification...")
        os.system(AppCSXCAD_BIN + ' "{}"'.format(CSX_file))
        input("\nPress Enter after closing AppCSXCAD to continue...")
    except:
        pass

# =============================================================================
# 11. RUN SIMULATION
# =============================================================================
# This context manager prevents the machine from sleeping while running
with keep.running():
    # Insert your long-running script logic here
    print("This will continue running even if you lock the screen.")
    if 1:
        print("\n" + "=" * 70)
        print("RUNNING SIMULATION")
        print("=" * 70)

        try:
            FDTD.Run(Sim_Path, cleanup=True)
            print("\nSimulation completed successfully!")
        except Exception as e:
            print(f"\nSimulation failed: {e}")

# =============================================================================
# 12. POST-PROCESSING: ACTIVE S11 PER PORT + Zin
# =============================================================================

print("\nPost-processing ports...")

f_res = None
# This context manager prevents the machine from sleeping while running
with keep.running():
    # Insert your long-running script logic here
    print("This will continue running even if you lock the screen.")
    try:
        freq = np.linspace(f_start, f_stop, 601)
        P_in_total = np.zeros(len(freq))

        plt.figure(figsize=(10, 6))
        for k, port in enumerate(ports):
            port.CalcPort(Sim_Path, freq)
            s11_k = port.uf_ref / port.uf_inc
            s11_k_dB = 20.0 * np.log10(np.abs(s11_k) + 1e-12)
            P_in_total += 0.5 * np.real(port.uf_tot * np.conj(port.if_tot))
            plt.plot(freq/1e9, s11_k_dB, linewidth=1.5,
                     label=f'port {k+1} (active S11)')
        plt.axhline(-10, color='gray', linestyle='--', linewidth=1)
        plt.axvline(f0/1e9, color='g', linestyle=':', linewidth=1.5)
        plt.grid()
        plt.xlabel('Frequency (GHz)')
        plt.ylabel('Active S11 (dB)')
        plt.title(f'Active reflection per stick '
                  f'(dphi={DELTA_PHASE_DEG:.0f} deg)')
        plt.ylim([-40, 5])
        plt.legend(fontsize=8, ncol=2)
        plt.savefig(os.path.join(Sim_Path, 'S11_active.png'), dpi=300)
        plt.show()

        # Zin of the center stick (most representative of the embedded element)
        kc = NUM_WAVEGUIDES // 2
        Zin = ports[kc].uf_tot / ports[kc].if_tot
        plt.figure(figsize=(10, 6))
        plt.plot(freq/1e9, np.real(Zin), 'b-', linewidth=2, label='Real(Zin)')
        plt.plot(freq/1e9, np.imag(Zin), 'r--', linewidth=2, label='Imag(Zin)')
        plt.axhline(50, color='gray', linestyle=':', linewidth=1)
        plt.axvline(f0/1e9, color='g', linestyle=':', linewidth=1.5)
        plt.grid()
        plt.xlabel('Frequency (GHz)')
        plt.ylabel('Impedance (Ohm)')
        plt.title(f'Input impedance, center stick (port {kc+1})')
        plt.legend()
        plt.savefig(os.path.join(Sim_Path, 'Zin_center.png'), dpi=300)
        plt.show()

        # Reference frequency for the far field: active S11 minimum of center port
        s11_c = ports[kc].uf_ref / ports[kc].uf_inc
        s11_c_dB = 20.0 * np.log10(np.abs(s11_c) + 1e-12)
        f_res = freq[np.argmin(s11_c_dB)]
        idx_f0 = np.argmin(np.abs(freq - f0))
        print(f"\nCenter stick: active S11 min {np.min(s11_c_dB):.1f} dB at "
              f"{f_res/1e9:.3f} GHz | S11@10.5 = {s11_c_dB[idx_f0]:.1f} dB")
        print(f"Zin@10.5 (center stick): {np.real(Zin[idx_f0]):.1f} "
              f"{np.imag(Zin[idx_f0]):+.1f}j Ohm")

    except Exception as e:
        print(f"Port post-processing error: {e}")

# =============================================================================
# 13. POST-PROCESSING: FAR FIELD + STEERING VERIFICATION
# =============================================================================
# This context manager prevents the machine from sleeping while running
with keep.running():
    # Insert your long-running script logic here
    print("This will continue running even if you lock the screen.")
    if f_res is not None:
        print("\nComputing far-field pattern (NF2FF)...")
        try:
            theta = np.arange(0.0, 180.0, 1.0)
            phi = np.arange(-180.0, 180.0, 1.0)
            center = [(stick_x0[-1] + a) / 2, b / 2, column_length / 2]

            nf2ff_res = nf2ff.CalcNF2FF(Sim_Path, [f0], theta, phi, center=center)

            Dmax_dB = 10.0 * np.log10(-nf2ff_res.Dmax[0]) 
            P_in_f0 = np.interp(f0, freq, P_in_total)
            eta_rad = -nf2ff_res.Prad[0] / P_in_f0
            Gain_dB = Dmax_dB - 10.0 * (np.log10(eta_rad))

            print(f"\n  @ {f0/1e9:.3f} GHz:")
            print(f"    Directivity          : {Dmax_dB:.2f} dBi")
            print(f"    Radiation efficiency : {eta_rad*100:.1f} %")
            print(f"    Gain                 : {Gain_dB:.2f} dBi")

            E_norm = nf2ff_res.E_norm[0]
            E_dB = 20.0 * np.log10(E_norm / np.max(E_norm)) + Dmax_dB

            # Measured beam direction: peak of the pattern
            it, ip = np.unravel_index(np.argmax(E_norm), E_norm.shape)
            # Elevation steering angle = angle from +y within the x-y plane
            # (the radar's vertical plane)
            meas_steer = phi[ip] - 90.0
            print(f"    Beam peak            : theta={theta[it]:.0f}, "
                  f"phi={phi[ip]:.0f} deg")
            if elev_steer is not None:
                print(f"    Steering (elevation) : measured {meas_steer:+.1f} deg"
                      f" vs predicted {elev_steer:+.1f} deg")

            idx_phi90 = np.argmin(np.abs(phi - 90))
            idx_theta90 = np.argmin(np.abs(theta - 90))

            # --- 2D cuts: azimuth (along sticks) + elevation (steering plane) ---
            fig, axs = plt.subplots(1, 2, figsize=(13, 5.5))
            axs[0].plot(theta, E_dB[:, idx_phi90], 'b-', linewidth=1.5)
            axs[0].set_xlabel('theta (deg)')
            axs[0].set_title('Azimuth cut (phi=90) - along sticks\n'
                             '(plane swept by the motor rotation)')
            axs[1].plot(phi - 90, E_dB[idx_theta90, :], 'r-', linewidth=1.5)
            if elev_steer is not None:
                axs[1].axvline(elev_steer, color='g', ls=':',
                               label=f'predicted {elev_steer:+.1f} deg')
                axs[1].legend()
            axs[1].set_xlabel('elevation angle from broadside (deg)')
            axs[1].set_title('Elevation cut (theta=90) - STEERING PLANE')
            for ax_ in axs:
                ax_.grid()
                ax_.set_ylabel('Directivity (dBi)')
                ax_.set_ylim([Dmax_dB - 50, Dmax_dB + 3])
            plt.suptitle(f'{NUM_WAVEGUIDES} sticks, dphi={DELTA_PHASE_DEG:.0f} '
                         f'deg @ {f0/1e9:.2f} GHz, Gain={Gain_dB:.1f} dBi')
            plt.tight_layout()
            plt.savefig(os.path.join(Sim_Path, 'Pattern_2D.png'), dpi=300)
            plt.show()

            # --- Full 3D pattern ---
            THETA, PHI = np.meshgrid(np.deg2rad(theta), np.deg2rad(phi),
                                     indexing='ij')
            E_lin = E_norm / np.max(E_norm)
            X = E_lin * np.sin(THETA) * np.cos(PHI)
            Y = E_lin * np.sin(THETA) * np.sin(PHI)
            Z = E_lin * np.cos(THETA)

            fig = plt.figure(figsize=(9, 8))
            ax3d = fig.add_subplot(111, projection='3d')
            ax3d.plot_surface(X, Y, Z, facecolors=plt.cm.jet(E_lin),
                              linewidth=0, antialiased=True,
                              rstride=2, cstride=2)
            ax3d.set_xlabel('X (radar vertical - elevation steering)')
            ax3d.set_ylabel('Y (broadside)')
            ax3d.set_zlabel('Z (stick axis - azimuth plane)')
            ax3d.set_title(f'3D pattern @ {f0/1e9:.2f} GHz, '
                           f'dphi={DELTA_PHASE_DEG:.0f} deg\n'
                           f'D={Dmax_dB:.1f} dBi, G={Gain_dB:.1f} dBi')
            plt.savefig(os.path.join(Sim_Path, 'Pattern_3D.png'), dpi=300)
            plt.show()

        except Exception as e:
            print(f"Far-field post-processing error: {e}")
    else:
        print("\nSkipping far-field: no valid port result.")

    print("\n" + "=" * 70)
    print("COMPLETE")
    print("=" * 70)
    print(f"\nResults saved to: {Sim_Path}")
