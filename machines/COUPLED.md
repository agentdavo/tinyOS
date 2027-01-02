<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# Coupled voxel study at 120 mm

[Compare the fits in the assembly viewer](https://agentdavo.github.io/tinyOS/machines/assembly.html#coupled) · [Earlier tile study and component budget](FORK_RESPONSE.md)

The 260 mm face is a uniform 30 mm structural disc. The analysis omits the machined steps, fixture, fasteners and optical hardware. The reference pose is X/Y centred, Z zero, A zero, with the integrated 500 mm fork bed on six elastic feet. A unit load on the spindle nose acts against the table with an equivalent pressure couple for a work point 120 mm above the table. Values scale linearly to 1 kN. The height defines the work reaction, not the length of a cutter.

## Indexed cutting at 120 mm

The [236 mm X spacing and 60 mm cradle arms](SPAN.md) give **17.23 / 19.92 N/µm** with the shaft in the coupled model and **15.13 / 18.24 N/µm** in the independent quadratic calculation. Both show a small X gain. The peak frame response falls by 2.9% in X and 7.2% in Y. Use the quadratic values for planning.

### Previous shaft and ram

The [Ø52 spindle and 216 mm ram](NECK.md) reach **17.12 / 19.97 N/µm** with shaft in the coupled model and **15.00 / 18.25 N/µm** in the quadratic calculation. The latter requires another 16.67 / 4.80 µm/kN reduction. The 39,120 brick cells resolve five inserts. The shaft is a separate bearing and beam model. The first coupled frame mode drops from 70.48 to 68.75 Hz.

### Previous X support

The [X support study](X_DRIVE.md) compares the 46 mm boss and matched pair with the [previous 24 mm boss](RESTRAINT.md). The 2 mm coupled calculation with shaft gives **16.93 / 19.53 N/µm** in X / Y. The independent quadratic estimate gives **14.86 / 17.84 N/µm**. Use the latter for planning and allow additional deflection in the tool and fixture.

## Earlier indexed comparison with the original shaft and nut

The new box uses four 24 mm walls, a 30 mm nose plate and the existing upper ports. The spindle flange grows from 10 to 16 mm into the ram, leaving the gauge face and four Z guides in place. The arm depth increases from 46 to 54 mm and the two laser-cut U profiles from 15 to 24 mm. Joint rates, PSC40 shaft spring, drives and bed remain unchanged. See the [mount section](interfaces.html), [access checks](FITS.md) and [A drive allowance](TRUNNION.md).

| Independent quadratic check, 1 kN | Previous X | Revised X | Previous Y | Revised Y |
|---|---:|---:|---:|---:|
| Ram, µm | 10.30 | 9.67 | 6.96 | 6.20 |
| Cradle, µm | 8.64 | 6.71 | 6.45 | 5.18 |
| Spindle housing, µm | 0.97 | 0.80 | 1.27 | 0.98 |
| Whole structure plus shaft, µm | 73.05 | 69.77 | 63.72 | 60.79 |
| Whole structure plus shaft, N/µm | 13.69 | 14.33 | 15.69 | 16.45 |

Component rows give strain energy as equivalent displacement. Other parts also contribute to the total. The cradle saves the most in X. The 20 N/µm target permits 50 µm at 1 kN, leaving **19.77 µm in X and 10.79 µm in Y** to remove. The linear outer mesh is stiffer than the quadratic check. Use the more compliant estimate for planning. Both omit cutter and fixture flex. The next measurement should separate lateral shaft deflection from guide and C support motion with the same reversing load.

The WebGPU extension residual is 2.69 × 10⁻¹¹, the global static residual 4.45 × 10⁻¹⁰ and the difference from direct solution of the same discretisation 4.57 × 10⁻¹⁰. This checks numerical consistency. Mesh, contact and preload uncertainty remain. The largest residual over 36 modes is 4.09 × 10⁻⁹. Peak response moves down in frequency, while minimum dynamic frame stiffness rises from 1.75 / 2.92 to 1.79 / 3.08 N/µm. Check these estimates by impact testing at the work point before setting speed limits.

The ram plates add 9.08 kg and the cartridge adds 0.66 kg. Together they add about 95.5 N of gravity load or 0.085 N·m of lifting torque at 5 mm lead and 90% efficiency. Verify the Z brake, thrust, tuning and stopping distance with the actual moving mass. The tilt estimate leaves 2.80 N·m continuous margin in the 300 N moving example. The indexed 1 kN stiffness case assumes both A clamps are engaged.

## How forces cross the mesh boundary

The offline solver uses two spatial levels. The new geometry has 445,487 outer tetrahedra. The original baseline uses a 435,228-element linear tetrahedral model of the complete machine including the pre-existing equivalent bearing, joint and guide layers. Five regions of steel are cut out in the analysis geometry before meshing. Each region is filled once by a regular grid of fully integrated, eight-node hexahedra with consistent mass. The comparison rows retain the earlier drive geometry. Only the earlier indexed 4 and 2 mm runs share the same outer mesh. The table gives the current 2 mm insert locations.

| Steel region | X limits (mm) | Y limits (mm) | Z limits (mm) |
|---|---|---|---|
| Left ram side | −82 to −56 | −22 to 34 | 488 to 560 |
| Right ram side | 56 to 82 | −22 to 34 | 488 to 560 |
| Front cradle cheek | 112 to 160 | −80 to −68 | −144 to −96 |
| Rear cradle cheek | 112 to 160 | 68 to 80 | −144 to −96 |
| Carriage | −154 to −114 | 124 to 144 | 594 to 654 |

The solver checks that every interface node still has its saved position and all three displacement indices in the current parent mesh. Rebuild local jobs after remeshing. The tied faces use linear interpolation from the actual boundary triangles. The transpose returns the nodal forces, preserving virtual work. Physical free faces are left free. The 216 mm ram model has 39,120 cells and 400,899 unknowns, including 285,945 outer DOFs. The direct and condensed solutions agreed to 3.8 × 10⁻¹⁰ relative error. The earlier indexed 2 mm level contains 33,072 cells and 97,944 internal displacement components. Its 426 interface components are already included in the 279,135 outer DOFs. The full problem has 377,079 unknowns.

For a patch with interior block A, interior-to-trace coupling B and trace block D, WebGPU solves A H = −B in batches of up to 32 columns. Every column spans the complete patch. The shader uses 27-neighbour rows with full 3 × 3 coupling and residual replacement in double precision on the host. Six rigid traces are reproduced explicitly. The symmetric energy projection of the patch onto [I, H] adds the condensed stiffness to the outer system. No precomputed machine displacement is prescribed at a cut.

At each inverse application the host adds Hᵀ times the interior load to the outer load, solves the assembled system, then reconstructs the interior motion with H times the trace displacement plus the direct response to internal forces. This is block elimination. The CPU handles double-precision sparse factors, the interface energy projection and the global eigensolver. The full uncondensed mass and stiffness operators are retained for the mode iterations and residual checks. Internal inertia is included. The browser displays saved fits and evaluates the response locally. Its existing 3D plot above this comparison uses the earlier whole-machine basis.

## Results for the 260 mm platter

| Case | Frame X / Y (N/µm) | With PSC40 X / Y (N/µm) | First mode (Hz) | Largest frame response X / Y (Hz) |
|---|---:|---:|---:|---:|
| Reinforced ram, flange and cradle, 2 mm | 20.113 / 23.138 | 16.314 / 18.249 | 71.48 | 137.43 / 100.00 |
| Previous ram, same X/Y drives, 2 mm | 19.291 / 22.081 | 15.769 / 17.585 | 72.73 | 139.26 / 103.41 |
| Earlier indexed, 4 mm | 19.336 / 20.475 | 15.799 / 16.551 | 69.47 | 137.65 / 99.48 |
| Earlier indexed, 2 mm | 19.337 / 20.475 | 15.799 / 16.551 | 69.47 | 137.65 / 99.48 |
| Wider Y carrier, 2 mm | 19.559 / 22.042 | 15.947 / 17.560 | 74.02 | 141.51 / 103.55 |
| Released, 2 mm | 16.661 / 12.218 | 13.966 / 10.703 | 69.34 | 135.79 / 75.82 |
| Double modulus only in five regions | 19.460 / 20.540 | 15.881 / 16.593 | — | — |
| Four times C layer stiffness | 21.407 / 22.832 | 17.155 / 18.058 | 69.47 | 73.42 / 637.42 |
| C layer plus drive trial | 22.189 / 24.529 | 17.653 / 19.103 | 75.02 | 143.40 / 638.49 |
| Double four support rates | 24.077 / 25.991 | 18.828 / 19.978 | 77.30 | 153.95 / 629.04 |

The local modulus test is a feedback check. Changing the steel grade would not deliver this doubling. The combined drive trial uses four times the axial and shear stiffness in the C layer, the project's series stiffness model for 40 mm instead of 32 mm X and Y screws, and half the Y nut housing compliance. Effective drive multipliers are 1.234 in X and 1.558 in Y. The Z axis retains four SPS20LR blocks. The other support trial doubles X and Y travel stiffness, C layer stiffness and Z guide rates while preserving Z screw stiffness. These support-rate trials hold geometry, masses and loss factors constant. They do not establish that a replacement component fits or meets the assumed rates.

The 36-mode sweeps retain the static residual and use strain-energy-weighted damping. The upper frequency is 80% of the highest retained frequency, rounded down. The reported peaks exclude the PSC40 spring. The C and drive trial moves the dominant Y peak and reduces minimum dynamic stiffness from 2.51 to 2.50 N/µm. Check excitation near the new peak before selecting a design. The spring is included only in the indicated static columns. Cutter, fixture, control dynamics and nonlinear joint opening are excluded.

### Independent static check and design decision

The earlier quadratic reference gives **13.67 / 14.86 N/µm** with its original shaft. The C and drive trial gives a frame result of 18.32 / 21.03 and **15.11 / 16.91 N/µm** including the shaft. Doubling all four support rates gives **16.03 / 17.68 N/µm** including the shaft. Even this last case needs 12.38 / 6.56 µm/kN less motion to reach the target.

Prioritise the C support and Y housing for measured stiffness, then the X drive and spindle support. The shaft alone contributes 11.58 µm/kN on both axes. In the earlier indexed model the five selected patches together contribute only 0.48 / 0.23 µm/kN in the coupled model. Thickening steel at those coordinates is unlikely to close the gap.

### Previous ram with revised X and Y feed drives

The [feed assembly](FEED.md) with the previous ram gives 13.69 / 15.69 N/µm including the PSC40 in the independent quadratic calculation. The coupled mesh has 435,603 outer elements and 377,865 total active degrees of freedom. The refreshed WebGPU extension residual is below 3 × 10⁻¹¹, the equilibrium residual is 3.81 × 10⁻¹⁰ and the largest modal residual is 4.15 × 10⁻⁹. Minimum frame dynamic stiffness is 1.75 / 2.92 N/µm. The comparison runs below use the previous parent mesh.

### Wider Y nut carrier trial

The [Y drive section](Y_SUPPORT.md) compares two separate changes. Only the **nut carrier** enters this machine calculation. The current X/Y row separately accounts for the change in mount compliance. The independent quadratic model gives 16.45 / 19.14 N/µm for the frame and **13.82 / 15.67 N/µm** with the PSC40 shaft. That leaves 22.37 / 13.83 µm per kN to remove for a 20 N/µm target. The minimum dynamic stiffness of the frame changes from 1.75 to 1.71 N/µm in X and 2.51 to 2.90 in Y. The X resonance needs attention even though the first mode rises.

Two local meshes predict compliance ratios of 0.2660 and 0.2651. Apply the larger ratio to the existing 9.45 µm/kN housing term. Keep the remaining 7.438 µm/kN in series. The equivalent Y rate rises by a factor of 1.697. Both machine solvers use this same assumption, so their agreement on the direction does not validate the joint. They reuse the original mass matrix and omit the 1.06 kg added to the moving pair. Confirm the bolted interface, thermal response and measured drive rate before adoption.

## Checks and limits

The 2 mm indexed displacement vectors agreed with a separate direct factorisation of the uncondensed system within 3 × 10⁻¹⁰ in relative norm. A load injected at an interior node produced an outer response with relative equilibrium residual below 10⁻⁸. Across the fits, maximum static residual was below 10⁻⁸ and maximum modal residual was below 10⁻⁷. The synthetic patch test covers rigid motion, prescribed strain, force and moment balance, interior forcing, mass and a direct dense reference.

Changing pitch in these five regions changed both lateral frame stiffnesses by less than 0.004%. This measures local refinement sensitivity only. The linear outer mesh limits the interface shapes. Its bending stiffness is higher than the independent quadratic estimate. Use the latter for the 20 N/µm goal. Material, joint and damping inputs still require measurements. A push test between spindle and table and an impact response test would address uncertainties that solver residuals cannot measure.

## Reproduction

Run from the repository root with the structural Python environment (NGSolve, Netgen, NumPy, SciPy), Node and WebGPU Chrome. Set CHROME to its executable if needed. Keep the same geometry and parent data throughout. Run the GPU step again after each prepare. Intermediate matrices stay in build/coupled.

```sh
python scripts/test_mill_coupled.py
python scripts/mill_coupled_parent.py mounted free
python scripts/mill_coupled.py prepare mounted 4
node scripts/mill_coupled_gpu.js mounted 4
python scripts/mill_coupled.py solve mounted 4
python scripts/mill_coupled.py prepare mounted 2
node scripts/mill_coupled_gpu.js mounted 2
python scripts/mill_coupled.py solve mounted 2 --check
python scripts/mill_coupled.py solve mounted 2 --trial local
python scripts/mill_coupled.py solve mounted 2 --trial bearing
python scripts/mill_coupled.py solve mounted 2 --trial drives
python scripts/mill_carrier.py
node scripts/sim_carrier_voxel.js deep face36 spread spread36
python scripts/mill_coupled.py solve mounted 2 --trial carrier
python scripts/mill_fork_targets.py carrier
python scripts/mill_coupled.py solve mounted 2 --trial supports
python scripts/mill_coupled.py prepare free 2
node scripts/mill_coupled_gpu.js free 2
python scripts/mill_coupled.py solve free 2
python scripts/mill_fork_targets.py quadratic
python scripts/mill_fork_targets.py drives
python scripts/mill_coupled_parent.py feed
python scripts/mill_coupled.py prepare feed 2
node scripts/mill_coupled_gpu.js feed 2
python scripts/mill_coupled.py solve feed 2
python scripts/mill_fork_targets.py feed
python scripts/mill_coupled_parent.py lateral
python scripts/mill_coupled.py prepare lateral 2
node scripts/mill_coupled_gpu.js lateral 2
python scripts/mill_coupled.py solve lateral 2 --check
python scripts/mill_fork_targets.py lateral
python scripts/mill_fork_targets.py lateral_free
python scripts/mill_coupled_parent.py precision
python scripts/mill_coupled.py prepare precision 2
node scripts/mill_coupled_gpu.js precision 2
python scripts/mill_coupled.py solve precision 2 --check
python scripts/mill_coupled.py solve precision 2 --trial yrtc
python scripts/mill_fork_targets.py precision
python scripts/mill_fork_targets.py precision_free
python scripts/mill_coupled_parent.py deep
python scripts/mill_coupled.py prepare deep 2
node scripts/mill_coupled_gpu.js deep 2
python scripts/mill_coupled.py solve deep 2 --check
python scripts/mill_fork_targets.py deep
python scripts/mill_fork_targets.py deep_free
python scripts/mill_coupled_parent.py pair
python scripts/mill_coupled.py prepare pair 2
node scripts/mill_coupled_gpu.js pair 2
python scripts/mill_coupled.py solve pair 2 --check
python scripts/mill_fork_targets.py pair
python scripts/mill_fork_targets.py pair_free
python scripts/mill_coupled_parent.py neck
python scripts/mill_coupled.py prepare neck 2
node scripts/mill_coupled_gpu.js neck 2
python scripts/mill_coupled.py solve neck 2 --check
python scripts/mill_fork_targets.py neck
python scripts/mill_fork_targets.py neck_free
python scripts/mill_coupled_parent.py span
python scripts/mill_coupled.py prepare span 2
node scripts/mill_coupled_gpu.js span 2
python scripts/mill_coupled.py solve span 2 --check
python scripts/mill_coupled.py solve span 2 --trial yrtc
python scripts/mill_fork_targets.py span
python scripts/mill_fork_targets.py span_free
python scripts/mill_coupled_report.py
python scripts/mill_ram_trial.py
node scripts/sim_voxel_gpu_test.js --ram
node scripts/sim_coupled_test.js
```
