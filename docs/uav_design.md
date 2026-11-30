# Task A · Quadrotor design

**Muhammad Nabeel | AlfaisalX UAV–UGV Tracking Challenge**

## 1. Mission and component selection

The aircraft carries a 150 g downward-facing camera for a 20-minute sortie, including three minutes of hovering and following the UGV at a 5 m altitude and within 2 m horizontally. The mission model assumes near-sea-level air density, mild wind, a healthy battery and modest accelerations during tracking. PX4 handles flight control. The ROS 2 tracker runs on a ground computer and uses the UGV pose stream. The camera is mounted under the centre plate and its power is included in the budget. The design is a sizing exercise for the simulation challenge.

| Component | Selection and rationale | Mass |
|---|---|---:|
| Frame and landing skids | Tarot Iron Man 650 TL65B02 carbon-fibre Quad X. Its adjustable battery position helps balance the camera and pack. Use fixed skids to maintain clearance below the camera. [1] | 485 g |
| Motors | Four T-Motor MN3508 KV380, rated for 3–6S. Manufacturer thrust data is available for the proposed propeller at the selected battery voltage. [2] | 412 g |
| Propellers | Four T-Motor P16×5.4 carbon-fibre propellers, two CW and two CCW. The large disk area reduces disk loading for hover. Allow 28 g per rotor including mounting allowance. [2, 3] | 112 g |
| ESCs | Four Hobbywing XRotor 40 A PWM ESCs, rated for 2–6S. Each handles the 9 A seen at maximum throttle in the nominal-voltage bench data with room for transients. The ESCs have no BEC. [2, 4] | 104 g |
| Battery | Tattu 4S 8,000 mAh 25C LiPo, 14.8 V nominal. Budget 790 g using the upper end of the manufacturer's 760 ± 30 g specification. [5] | 790 g |
| Flight electronics and installation | Holybro Pixhawk 6C with PX4, analog PM02 V3, M10 GNSS/compass, telemetry, power distribution, camera regulator, wiring and fasteners. PX4 supports the board and allows the actuator mapping and battery measurements to be checked in QGroundControl. Combined mass allowance. [6] | 200 g |
| Camera payload | 150 g including its fixed downward mount. Keep its field of view clear of the skids. | 150 g |
| **Estimated take-off mass** | **Verify with all installed hardware and the flight battery.** | **2,253 g** |

For a square 650 mm diagonal layout, adjacent motor centres are about 460 mm apart. A 406.4 mm propeller leaves approximately 53 mm between adjacent tips before allowance for flex. Check the actual motor spacing, propeller adapter fit and clearance to the frame on the selected kit.

## 2. Thrust and endurance

**Thrust-to-weight.** The manufacturer's static test at 14.8 V reports 1.220 kgf per motor at full throttle with the P16×5.4 propeller. Estimated total thrust is 4 × 1.220 = **4.880 kgf** (47.9 N), against a weight of **2.253 kgf** (22.1 N). The nominal static thrust-to-weight ratio is **2.17:1**. A 15% reduction in available thrust from battery sag and installation effects would give **1.84:1**. This is a sensitivity case, with the actual installed thrust still to be measured. Maximum propulsion current in the nominal bench data is 4 × 9 = **36 A**, plus accessory loads. [2]

**Hover power.** Each motor needs 2,253 ÷ 4 = **563 g of thrust** in level hover. The 14.8 V bench data gives 29.60 W at 440 g and 57.72 W at 700 g. Linear interpolation gives 29.60 + (563.25 − 440) × (57.72 − 29.60) ÷ (700 − 440) = **42.9 W per motor**, or **171.7 W** for propulsion. Add **12 W** at the battery for the camera, avionics, telemetry and regulator losses. Estimated steady-hover draw is **183.7 W**. [2]

| Flight phase | Time | Propulsion multiplier | Total draw | Energy |
|---|---:|---:|---:|---:|
| Take-off, assist descent and landing combined | 2 min | 1.30 | 235 W | 7.8 Wh |
| Search and transit | 15 min | 1.15 | 209 W | 52.4 Wh |
| Hover and track | 3 min | 1.10 | 201 W | 10.0 Wh |
| **Total** | **20 min** | | **≈211 W average** | **70.3 Wh** |

The multipliers are planning allowances relative to level-hover propulsion power. Battery energy is **14.8 V × 8.0 Ah = 118.4 Wh**. A 20% energy reserve leaves **94.7 Wh usable**. At the weighted mission draw, estimated endurance to that reserve is **27.0 min**. The 20-minute sortie leaves **24.5 Wh above reserve**. At 25% higher draw, it would use **87.8 Wh** and still preserve the reserve. A heavier pack extends the margin but increases hover power. Verify installed mass, current and pack sag before relying on the estimate. The challenge requires no live flight.

## 3. Assembly and props-off pre-flight checklist

- **Wiring order:** Leave the battery disconnected and remove all propellers. Connect motor phase leads to the ESCs, then connect the ESC power leads to a suitably rated distribution harness. Install the PM02 V3 in line between battery and distribution. Connect its regulated cable to Pixhawk POWER1. Connect the GPS, telemetry, regulated camera supply and ESC signal/ground leads. Check polarity, continuity, insulation and strain relief before applying battery power. [4, 6]
- **ESC calibration:** Select the PX4 Quad X airframe and map each PWM output in QGroundControl. With the ESCs initially unpowered and Pixhawk powered by USB, use the supported PWM calibration procedure and connect the pack when prompted. Verify the calibration response and consistent minimum startup. [4, 7]
- **Props-off bench test:** Secure the frame. Test each output individually at low speed against the PX4 motor diagram. Confirm motor number, rotation and that all motors stop when disarmed. Check camera feed, sensor orientation, battery telemetry and configured loss-of-link and low-battery responses. Disconnect power before any wiring changes. Keep props off throughout the supervised bench task. [6, 7]
- **Centre of gravity:** Fit the camera and battery and check fore–aft and lateral balance against the centre of the motor layout. Slide the battery to correct any imbalance, secure it, then recheck camera and landing-skid clearance.

**Sources**

1. [Tarot TL65B02 frame specifications](https://shop.uasfactory.com/products/iron-man-650-foldable-quad-copter-frame-tl65b02)
2. [T-Motor/LIGPOWER MN3508 KV380 specifications and static test data](https://www.ligpower.com/product/mn3508-motor-navigator-type.html)
3. [T-Motor P16×5.4 propeller specifications](https://store.tmotor.com/product/polish-carbon-fiber-16x5_4-prop.html)
4. [Hobbywing XRotor ESC manual and ratings](https://www.hobbywingdirect.com/collections/xrotor-user-manual)
5. [Grepow/Tattu battery specifications](https://www.grepow.cn/wrj/63.html)
6. [PX4 Pixhawk 6C guide](https://docs.px4.io/main/en/flight_controller/pixhawk6c) and [Holybro power module specifications](https://docs.holybro.com/power-module-and-pdb/power-module-comparison)
7. [PX4 PWM ESC calibration and actuator checks](https://docs.px4.io/main/en/advanced_config/esc_calibration)
