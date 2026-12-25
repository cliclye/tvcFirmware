I need every value of my newest rocket design (the latest TVCRocketV5.x model in Fusion, the one I'm going to fly) so I can enter it into my flight-simulation app, EasyTVC Studio. Please take the values from the CAD model itself, not from memory of older versions. If a value isn't in the CAD (like a measured mass), tell me plainly that it's an estimate and how you got it.

## Conventions (important)
- All positions are in **mm measured from the nose tip**, positive going **down toward the nozzle**. The nose tip is 0.
- Masses in **grams**. Use the real weighed mass where we have one, otherwise the CAD mass with the correct material density.
- Motor: Estes F15-0 (29 mm, 114 mm long, 102 g loaded, 60 g propellant). Give masses **without** the motor; the app adds the motor itself.
- The stated total rocket mass is 964 g with the motor. The CG with the motor is 559 mm from the tip. If your numbers don't come out at that, tell me the difference and which you trust.

## Values I need

**Body**
1. Body tube outer diameter (mm)
2. Nose cone length (mm), measured from the tip to the shoulder, not including the shoulder
3. Nose cone shape: one of `ogive`, `conical`, `parabolic`, `elliptical`
4. Body tube length (mm), from the nose shoulder joint to the aft end of the tube
5. Motor overhang (mm): how far the motor nozzle sticks out past the aft end of the body tube. Positive = out, negative = recessed inside.
6. Gimbal pivot height above the nozzle exit (mm), with the motor seated in the gimbal

**Gimbal / TVC mount**
7. Servo horn radius (mm): servo shaft centre to the pushrod hole
8. Gimbal lever radius (mm): gimbal pivot axis to the pushrod attachment
9. Mechanical stop: the maximum gimbal deflection (degrees) before something hits
10. Do both axes have the same horn and lever? If not, give each axis separately.
11. Servo model (so I can get its speed and torque)

**Parts list**
Every component as one row: `[name, grams, centre position mm from tip, length mm]`.
- The position is the part's own centre of mass.
- Length is its axial extent.
- Include: nose cone, shoulder/bulkheads, eye bolts/quick links, shock cord, parachute plus Nomex, pyro piston/bulkhead/charges, coupler, battery sled plus battery, FC sled, UBEC plus wiring, **EasyTVC board**, every body tube section, epoxy/glue/misc, blast baffle, TVC servos plus pushrods, gimbal set plus sleeve plus hardware, and anything else.
- **Special rule for the EasyTVC board row:** name it exactly `EasyTVC board`, and set its position to the **IMU chip (BMI088)**, not the board's centre. The sim uses that row for the IMU location.
- Then check that the rows add up: the total mass and the CG computed from the rows (plus the motor centred at its position) should match the 964 g and 559 mm above.

**Recovery and aero**
12. Parachute diameter (cm) and type (flat or domed), plus the drag coefficient if known (otherwise say so)
13. Anything protruding from the body (rail buttons, camera, etc.) that adds drag

## Output format
Give a short table of the values above, with notes on any that are estimates. Then give **exactly this JSON** filled in. Keep `"model": "TVCRocketV3"` as it is (the app needs that tag), and keep the motor block as it is:

```json
{
  "model": "TVCRocketV3",
  "motor": {"name": "Estes F15-0 (ThrustCurve.org data)", "avg_thrust_n": 14.465, "burn_s": 3.4,
            "total_mass_g": 102, "prop_mass_g": 60, "diameter_mm": 29, "length_mm": 114},
  "diameter_mm": 0,
  "cd": 0.55,
  "chute_diameter_cm": 0,
  "chute_cd": 0.75,
  "body": {"length_mm": 0, "nose_length_mm": 0, "nose_shape": "elliptical",
           "motor_overhang_mm": 0, "pivot_from_nozzle_mm": 0},
  "gimbal": {"horn_mm": 0, "lever_mm": 0, "stop_deg": 0,
             "servo_deg_per_us": 0.09, "servo_s_per_60": 0.1, "deadband_us": 4,
             "backlash_deg": 0.8, "tau_s": 0.01, "stall_nm": 0.2},
  "parts": [
    ["Nose cone shell (printed)", 0, 0, 0],
    ["EasyTVC board", 0, 0, 0]
  ]
}
```

Only change the servo values (`servo_deg_per_us`, `servo_s_per_60`, `stall_nm`) if you know the exact servo's datasheet; otherwise leave them as they are. Finally, list anything that changed since V5.5 that could affect stability or TVC: CG shift, gimbal geometry, stop angle, mass.
