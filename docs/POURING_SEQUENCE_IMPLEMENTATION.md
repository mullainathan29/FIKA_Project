# UR10e Autonomous Coffee Pouring Sequence Implementation Guide

This document provides the complete engineering specification, mathematical derivations, PolyScope teach pendant instructions, and URScript code for the **UR10e Kettle Pouring Sequence**. 

---

## 1. Plain English Explanation (How It Works)

In this coffee cell, the **UR10e** robot is responsible for handling the thermal coffee kettle and pouring coffee into cups held by the UR10 robot. 

To pour coffee accurately without spilling or splashing:
1. **The Beak Tip Stays Completely Still**: 
   When a human pours from a kettle, they pivot the kettle around the tip of the spout so coffee enters the cup in a steady, unbroken stream at the exact center of the cup. The robot does the exact same thing: the physical beak tip of the kettle acts as a stationary pivot point ($15\text{ mm}$ above the center of the cup rim). As the kettle tilts, the robot body moves backward and downward just enough so the spout tip never moves in space.
2. **Pure Tilt Around the Y-Axis**: 
   The kettle only rotates around its pitch axis (the local Y-axis). There is zero sideways wobble (zero roll about X) and zero yaw about Z.
3. **$35^\circ$ Flow Onset**: 
   When the kettle is upright ($0^\circ$), coffee does not flow. As it tilts up to $35^\circ$, the coffee inside rises toward the spout (the "dry approach"). At exactly $35^\circ$, the liquid meniscus reaches the lip of the beak and coffee begins pouring.
4. **Target Tilt Angle Depends on Kettle Weight**: 
   Before pouring, the kettle sits on an analog scale connected to the UR10e controller. If the kettle is full, tilting to $48.3^\circ$ delivers $180\text{ ml}$. If the kettle is partially empty, the robot tilts slightly further (up to $51^\circ\text{–}54^\circ$) so the liquid level reaches the beak.
5. **Fast Drip-Free Cut-Off**: 
   Once the target volume is reached, the robot snaps the kettle back to $35^\circ$ with high acceleration. This sharp reverse acceleration cleanly breaks surface tension and cuts off the coffee stream without dripping onto the cup rim or table. The robot then smoothly returns to the upright default starting position ($0^\circ$).

---

## 2. Mathematical Formulations & Kinematics

### 2.1 Tool Center Point (TCP) Derivation
The robot controller commands motion relative to its tool flange (`tool0`). To make the robot pivot around the physical beak of the kettle, we define a custom TCP located at the spout tip.

$$\mathbf{v}_{\text{spout\_in\_tool0}} = \mathbf{p}_{\text{kettle\_in\_tool0}} + \mathbf{R}_{\text{kettle\_rel}} \cdot \mathbf{p}_{\text{spout\_in\_kettle}}$$

Where:
- $\mathbf{p}_{\text{kettle\_in\_tool0}} = [0.000, 0.000, 0.23500]^{\top}\text{ m}$ (distance from flange through gripper to kettle center)
- $\mathbf{R}_{\text{kettle\_rel}} = \text{Rot}_Z(+90^\circ) = \begin{bmatrix} 0 & -1 & 0 \\ 1 & 0 & 0 \\ 0 & 0 & 1 \end{bmatrix}$ (kettle grasp orientation inside fingers)
- $\mathbf{p}_{\text{spout\_in\_kettle}} = [0.07044, 0.16104, -0.04482]^{\top}\text{ m}$ (beak location in kettle CAD frame)

Multiplying and adding:
$$\mathbf{v}_{\text{spout\_in\_tool0}} = \begin{bmatrix} 0.0 \\ 0.0 \\ 0.235 \end{bmatrix} + \begin{bmatrix} -0.16104 \\ 0.07044 \\ -0.04482 \end{bmatrix} = \begin{bmatrix} \mathbf{-0.16104} \\ \mathbf{+0.07044} \\ \mathbf{+0.19018} \end{bmatrix}\text{ m}$$

In PolyScope TCP coordinates:
$$\mathbf{TCP}_{\text{spout}} = [X = -161.04\text{ mm}, \; Y = +70.44\text{ mm}, \; Z = +190.18\text{ mm}]$$

---

### 2.2 Stationary Pivot Invariance Constraint
Let $\mathbf{P}_{\text{spout\_stationary}} = [-0.5056, -0.3482, 0.2363]^{\top}\text{ m}$ be the required 3D point in world space directly above the cup rim.

At any tilt angle $\theta(t)$:
$$\mathbf{P}_{\text{spout}}(t) = \mathbf{P}_{\text{tool0}}(t) + \mathbf{R}_{\text{tool0}}(t) \cdot \mathbf{v}_{\text{spout\_in\_tool0}} \equiv \mathbf{P}_{\text{spout\_stationary}}$$

Rearranging gives the required flange trajectory in Cartesian space:
$$\mathbf{P}_{\text{tool0}}(t) = \mathbf{P}_{\text{spout\_stationary}} - \mathbf{R}_{\text{tool0}}(t) \cdot \mathbf{v}_{\text{spout\_in\_tool0}}$$

When the active TCP is set to $\mathbf{TCP}_{\text{spout}}$, the PolyScope controller solves this equation automatically!

---

### 2.3 Pure Y-Axis Pitch Rotation
The rotation is restricted strictly to the tool's local Y-axis:

$$\mathbf{R}_{\text{tilt\_kettle}}(\theta) = \begin{bmatrix} \cos\theta & 0 & \sin\theta \\ 0 & 1 & 0 \\ -\sin\theta & 0 & \cos\theta \end{bmatrix}$$

In URScript vector format, a relative rotation around the tool frame Y-axis by angle $\theta$ (in radians) is expressed as:
$$\mathbf{p}_{\text{relative}} = \mathbf{p}[0, \; 0, \; 0, \; 0, \; \theta, \; 0]$$

Transforming from the current pouring start pose $\mathbf{p}_{\text{start}}$:
$$\mathbf{p}_{\text{tilted}} = \text{pose\_trans}(\mathbf{p}_{\text{start}}, \; \mathbf{p}[0, 0, 0, 0, \theta, 0])$$

---

### 2.4 Flow Onset and Volume-to-Angle Calibration

Liquid flow initiates at the onset angle:
$$\theta_{\text{onset}} = 35.0^\circ \quad (0.6109\text{ rad})$$

The peak tilt angle $\theta_{\text{peak}}$ is:
$$\theta_{\text{peak}} = \theta_{\text{onset}} + \Delta\theta_{\text{calibrated}}(V_{\text{dose}}, M_{\text{kettle}})$$

From our 36-point empirical measurement table (`UR10e_Coffee_Pot_Measurements.pdf`):

| Target Dose | Volume / Mass | Calibrated $\Delta\theta$ (Full Pot) | Total Peak Tilt $\theta_{\text{peak}}$ | Radians |
| :---: | :---: | :---: | :---: | :---: |
| **Small** | $90\text{ ml}$ ($90\text{ g}$) | $+7.87^\circ$ | **$42.87^\circ$** | $0.7483\text{ rad}$ |
| **Medium** | $120\text{ ml}$ ($120\text{ g}$) | $+9.84^\circ$ | **$44.84^\circ$** | $0.7826\text{ rad}$ |
| **Large** | $180\text{ ml}$ ($180\text{ g}$) | $+13.30^\circ$ | **$48.30^\circ$** | $0.8430\text{ rad}$ |

#### Kettle Weight Compensation Table (for 180 ml Pour):
Empty kettle tare weight $W_{\text{tare}} \approx 850\text{ g}$. Scale reads gross weight $W_{\text{gross}}$.

| Kettle Scale Reading | Coffee Inside | Flow Onset Angle | Delta Tilt | Peak Stop Angle | Base RY Vector |
| :---: | :---: | :---: | :---: | :---: | :---: |
| **$\ge 1750\text{ g}$ (Full)** | $\ge 900\text{ g}$ | $35.0^\circ$ | $+13.3^\circ$ | **$48.30^\circ$** | $3.370\text{ rad}$ ($193.1^\circ$) |
| **$1550\text{–}1750\text{ g}$** | $700\text{–}900\text{ g}$ | $35.0^\circ$ | $+10.1^\circ$ | **$45.10^\circ$** | $3.276\text{ rad}$ ($187.7^\circ$) |
| **$1350\text{–}1550\text{ g}$** | $500\text{–}700\text{ g}$ | $35.0^\circ$ | $+11.4^\circ$ | **$46.40^\circ$** | $2.957\text{ rad}$ ($169.4^\circ$) |
| **$1150\text{–}1350\text{ g}$** | $300\text{–}500\text{ g}$ | $35.0^\circ$ | $+12.2^\circ$ | **$47.20^\circ$** | $2.834\text{ rad}$ ($162.4^\circ$) |
| **$< 1150\text{ g}$ (Low)** | $< 300\text{ g}$ | $35.0^\circ$ | $+18.5^\circ$ | **$53.50^\circ$** | $2.480\text{ rad}$ ($142.1^\circ$) |

---

## 3. PolyScope Teach Pendant Setup

### Step 1: TCP Configuration
1. On the PolyScope pendant, navigate to **Installation** $\rightarrow$ **General** $\rightarrow$ **TCP**.
2. Press **Add** and name it `Kettle_Spout_TCP`.
3. Set the position coordinates:
   - **X**: `-161.04 mm`
   - **Y**: `+70.44 mm`
   - **Z**: `+190.18 mm`
4. Set the payload weight (kettle + full coffee $\approx 1.85\text{ kg}$).
5. Save the installation file.

### Step 2: Analog Input Configuration
1. Navigate to **Installation** $\rightarrow$ **General** $\rightarrow$ **I/O Setup**.
2. Select **`analog_in[0]`**:
   - Mode: **[0 - 10V]** (or **[4 - 20mA]** according to transmitter).
   - Signal Name: `scale_sensor`.

---

## 4. PolyScope Visual Program Tree

When the robot arrives at the default pouring position (hovering directly above the cup), the pouring execution is constructed in PolyScope as follows:

```text
# Robot is at wp_pour_start (beak 15mm above cup rim, 0° tilt)
├── Assignment: p_start = get_actual_tcp_pose()
├── Assignment: v_scale = get_standard_analog_in(0)
├── Assignment: kettle_grams = v_scale * 200.0   # Adjust factor (e.g. 10V = 2000g)
│
├── # Calculate Peak Tilt Angle for 180 ml
├── If (kettle_grams >= 1700.0)
│   └── Assignment: peak_deg = 48.3
├── ElseIf (kettle_grams >= 1400.0)
│   └── Assignment: peak_deg = 45.5
├── Else
│   └── Assignment: peak_deg = 51.0
│
├── # Compute Poses Relative to Kettle Spout Tip
├── Assignment: p_35 = pose_trans(p_start, p[0, 0, 0, 0, d2r(35.0), 0])
├── Assignment: p_peak = pose_trans(p_start, p[0, 0, 0, 0, d2r(peak_deg), 0])
│
├── # Execute Pouring
├── MoveL
│   ├── Variable Waypoint: p_35    (Tool Speed: 100 mm/s, Accel: 200 mm/s²)
│   └── Variable Waypoint: p_peak  (Tool Speed: 35 mm/s, Accel: 80 mm/s²)
├── Wait 2.8 s                     (Flow dwell for 180 ml)
│
├── # Fast Cut-off and Return
├── MoveL
│   ├── Variable Waypoint: p_35    (Tool Speed: 300 mm/s, Accel: 1500 mm/s² -> Fast Cut-off)
│   └── Variable Waypoint: p_start (Tool Speed: 120 mm/s, Accel: 250 mm/s²  -> Return Upright)
```

---

## 5. Production URScript Routine

For maximum precision and execution speed, add a **Script** node in PolyScope and paste the following function:

```python
# ==============================================================================
# UR10e Autonomous Coffee Pouring Routine (180 ml with Scale Reading)
# ==============================================================================

def execute_fika_pour_180ml():
  # Ensure the active TCP is at the beak tip
  set_tcp(p[-0.16104, 0.07044, 0.19018, 0, 0, 0])
  
  # 1. Read scale analog input (AI0, 0-10V)
  v_scale = get_standard_analog_in(0)
  # Scale conversion: e.g. 10V = 2000g -> multiplier is 200.0
  kettle_gross_g = v_scale * 200.0
  textmsg("Kettle Gross Weight: ", kettle_gross_g)
  
  # 2. Determine target peak angle based on empirical calibration table
  if (kettle_gross_g >= 1700.0):
    peak_deg = 48.3   # Full kettle
  elif (kettle_gross_g >= 1400.0):
    peak_deg = 45.5   # Medium kettle
  else:
    peak_deg = 51.0   # Low kettle
  end
  textmsg("Selected Peak Pour Angle: ", peak_deg)
  
  # 3. Capture current default pouring start position
  p_start = get_actual_tcp_pose()
  
  # 4. Generate tool-relative rotation poses around Y-axis
  #    Because TCP is at the beak, (X, Y, Z) remains stationary in space!
  onset_rad = d2r(35.0)
  peak_rad  = d2r(peak_deg)
  
  p_onset = pose_trans(p_start, p[0, 0, 0, 0, onset_rad, 0])
  p_peak  = pose_trans(p_start, p[0, 0, 0, 0, peak_rad, 0])
  
  # 5. Move: Segment A (Dry Approach, 0° -> 35°)
  #    Liquid does not flow yet. Smooth linear move.
  textmsg("Tilting to 35° onset...")
  movel(p_onset, a=0.6, v=0.10)
  
  # 6. Move: Segment B (Active Pour, 35° -> Peak Angle)
  #    Stream starts flowing into the cup.
  textmsg("Pouring stream active...")
  movel(p_peak, a=0.3, v=0.035)
  
  # 7. Segment C: Dwell at peak angle for 180 ml discharge
  sleep(2.8)
  
  # 8. Move: Segment D (Fast Cut-off, Peak -> 35°)
  #    High acceleration (1500 mm/s²) snaps kettle back to break liquid stream
  textmsg("Cutting off stream...")
  movel(p_onset, a=1.5, v=0.30)
  
  # 9. Move: Segment E (Return to Upright Starting Position, 35° -> 0°)
  textmsg("Returning to default pouring start position...")
  movel(p_start, a=0.6, v=0.12)
  
  textmsg("180 ml pour completed successfully.")
end

# Execute the routine
execute_fika_pour_180ml()
```

---

## 6. Practical Field Tuning & Troubleshooting

1. **In-Flight Stream Compensation**:
   - At the instant the robot snaps back to $35^\circ$, roughly $4\text{–}6\text{ ml}$ of coffee is in mid-air. If your cup ends up slightly over-filled ($> 180\text{ ml}$), reduce the dwell time from `2.8 s` to `2.4 s` or lower the peak angle by $0.8^\circ$.
2. **Preventing Dripping**:
   - If a coffee droplet hangs on the spout tip after retracting, ensure the cut-off acceleration (`a=1.5 m/s²` or `1500 mm/s²`) is maintained. A brisk snap breaks droplet cohesion cleanly.
3. **Signal Noise on Scale**:
   - If the analog signal fluctuates due to electrical pump or motor noise, insert a simple low-pass filter in URScript:
     ```python
     v_filtered = (0.80 * v_filtered) + (0.20 * get_standard_analog_in(0))
     ```
4. **Collision Margin Verification**:
   - When the kettle tilts to $48.3^\circ$, the rear base lifts upward while the beak pivots in place. Ensure at least $50\text{ mm}$ of vertical clearance above the cup rim so the underside of the kettle body does not make contact with the cup edge.
