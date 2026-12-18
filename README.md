# solent-usv

[![CI](https://github.com/adricampos10/solent-usv/actions/workflows/ci.yml/badge.svg)](https://github.com/adricampos10/solent-usv/actions/workflows/ci.yml)

I'm building a simulated **autonomous surface vessel (USV)** that plans and follows routes across the **Solent** (Portsmouth, Southampton and the Isle of Wight). It runs on **ROS 2 Jazzy** in the **VRX** (Virtual RobotX) simulator on **Gazebo Harmonic**. I write the whole guidance, navigation and control (GNC) stack myself, and every route plan uses real open data: depth, tide height and buoyage.

> Work in progress.

> [!WARNING]
> **Not for navigation.** This is a simulation and portfolio project. The bathymetry, seamarks and tide data it uses are coarse, incomplete and possibly out of date, and I process them in simplified ways. Never use anything in this repository to plan or navigate a real vessel. Use official charts (UKHO/ADMIRALTY), Notices to Mariners and proper passage planning.

## Contents
- [What I'm building](#what-im-building)
- [Roadmap](#roadmap)
- [Milestone 1: VRX in Docker](#milestone-1-vrx-in-docker)
- [The physics behind the navigation](#the-physics-behind-the-navigation): heading and course, the guidance law, a worked example, each term on its own, actuator allocation
- [Milestone 2: guidance and control](#milestone-2-guidance-and-control): the motion controller, scenarios and results
- [Milestone 3: chart and A\* planner](#milestone-3-chart-and-a-planner): the chart, the planner, the ROS 2 node and the results
- [System design (SysML v2, Arcadia levels)](#system-design-sysml-v2-arcadia-levels)
- [Data sources](#data-sources)

## What I'm building
- A WAM-V from VRX in a georeferenced Solent world.
- My own GNC stack, with no Nav2 and no third-party autopilot, because I want to understand every layer from the inside: an A\* route planner on the chart, line-of-sight (LOS) guidance, heading and speed PID loops, and actuator allocation for the two thrusters. I already used Nav2 in my [warehouse-nav2](https://github.com/adricampos10/warehouse-nav2) project; a boat is a different problem, with large inertia, no brakes, and drift from wind and tidal current.
- Chart-aware planning from real bathymetry and predicted tide: anywhere shallower than the boat's draft plus a safety margin is a no-go area, so a route that is open at high water is blocked at low water.
- Tidal current compensation: the guidance combines a feedforward course to steer, worked out from the predicted tidal stream, with integral LOS for whatever the prediction gets wrong.
- Avoidance of predicted traffic: ferry and ship trajectories from my other project, Solent live traffic, plus the COLREGs and the Moving Prohibited Zone around large ships.
- YAML scenarios with metrics and GitHub Actions CI, growing with every milestone.

I write everything in Python first. Once the whole demo works, I may port the guidance and control loop to C++ and check that both versions give the same results.

## Roadmap
1. **VRX in Docker** *(done, see [Milestone 1](#milestone-1-vrx-in-docker))*. The VRX `jazzy` branch (ROS 2 Jazzy + Gazebo Harmonic) runs headless in Docker on my Mac, with a WAM-V that I can drive and watch in Lichtblick through `foxglove_bridge`.
2. **Guidance and control** *(done, see [Milestone 2](#milestone-2-guidance-and-control))*. LOS guidance between waypoints, with all angles in NED internally and a unit-tested conversion to and from ROS's ENU, and heading and speed PID loops that ask for a surge force and a yaw moment, in Python and unit-tested with pytest. A separate actuator allocation layer turns that force and moment into left and right thrust, within each thruster's limits (in VRX, about 2350 N ahead but only 1000 N astern); it is the only part that knows which boat it drives. The boat follows a straight track and a dog-leg in calm water, and I record the runs to show it joins the track the way the LOS geometry below predicts. The first scenarios and the CI start here.
3. **Chart and A\* planner** *(done, see [Milestone 3](#milestone-3-chart-and-a-planner))*. I cut the Solent out of the EMODnet bathymetry and turn it into a grid where water shallower than the draft plus a margin is forbidden. My own A\* plans a route across it that keeps clear of the shallows, for example from Spithead into Southampton Water past the Bramble Bank, and the boat follows it in the simulation.
4. **Tides.** I add the predicted tide height to the charted depth (both referenced to chart datum, roughly LAT), so the grid changes with time. A scenario checks that the same route passes at high water and fails at low water.
5. **Tidal currents.** VRX simulates wind and waves but not current, and in the Solent the tidal stream often matters more than the wind. I generate my own current field, with strength and direction following the tide (flood, ebb, springs and neaps), and a Python node applies it to the boat through Gazebo's wrench topic. Gazebo's water doesn't move, so the node applies the drag the hull would feel from its speed relative to the moving water, not a fixed push. The compensation goes in the guidance, not in the forces: a uniform current doesn't push the boat, it carries it, so what has to change is the heading. Then I compare three ways of crossing the same current:
   - **Homing**, with the bow always pointed at the destination: the boat drifts down-tide and follows a curve.
   - **Plain LOS**: the boat stays parallel to the track, but offset from it.
   - **Feedforward course to steer + integral LOS**: the boat goes straight down the track and converges sooner. I learned to work out the course to steer as a Day Skipper, with the tidal vector triangle; here the guidance does the same with the predicted current: integral LOS sets the course over ground, and the heading is that course minus asin(current across the course / speed through the water), into the current. The details are in [The physics behind the navigation](#the-physics-behind-the-navigation).
6. **Traffic and COLREGs.** First, simulated targets and the steering rules (Rules 13–15) with CPA/TCPA checks. Then predicted traffic from Solent live traffic:
   - My other project, [Solent live traffic](https://maritime.notjustrobotics.com), a live map of the area, learns the usual routes of ferries and large ships from AIS and predicts where each one will be over the next 10 minutes. The plan is to learn routes on shore and predict on board.
   - The boat downloads a versioned route package whenever it has a connection and keeps the last copy. On board, it runs the same prediction code on AIS from its own receiver, so it needs no internet and has low latency.
   - A ROS 2 bridge node turns the data into layers of the cost grid. Ferry and ship corridors become high-cost areas, and the Moving Prohibited Zone around large ships in the Precautionary Area becomes forbidden.
   - Predicted paths become dynamic obstacles with future trajectories. The planner uses them to time crossings of ferry and shipping corridors without impeding vessels that can only navigate inside the channel, following COLREG Rule 9 (narrow channels) and the local rules of the Southampton Precautionary Area (Moving Prohibited Zones). Crossing quickly and at right angles is good practice. Rule 10 does not apply: it covers IMO traffic separation schemes, and there are none in the Solent.
   - AIS never replaces the boat's own sensors, because many small boats don't carry it.
7. **IALA A buoyage** *(optional)*. Lateral and cardinal marks from OpenSeaMap become constraints, so the boat keeps the correct side of each channel.
8. **C++ port** *(optional)*. I port LOS/ILOS guidance, the PID loops and the actuator allocation to C++ (rclcpp), and run the same test cases on both versions to check they give the same results.
9. **Monohull** *(optional)*. Most working USVs are monohulls, and a single-engine monohull can't turn on the spot. I first write a 3-degree-of-freedom manoeuvring model in Python (Fossen, with a Nomoto model for the steering response) to test allocation and LOS with pytest in seconds. Then I model the hull in Gazebo with a steerable outboard and compare both models on the same zigzag manoeuvre, identifying the hydrodynamic coefficients from turning-circle and zigzag tests. Only the allocation layer changes, from differential thrust to throttle and steering angle; with a limited steering angle and little thrust, the boat can't make a yaw moment, which is what underactuated means in practice. Then I run the same scenarios.

## Milestone 1: VRX in Docker
I build VRX v3.1.2 from source on ROS 2 Jazzy ([`docker/vrx/Dockerfile`](docker/vrx/Dockerfile)), so the same image runs natively on my arm64 Mac and on amd64 in CI. Gazebo Harmonic comes from the ROS vendor packages.

Two changes from VRX's defaults made it run in real time without a GPU:
- **My own WAM-V** ([`models/wamv_solent.urdf.xacro`](models/wamv_solent.urdf.xacro)): VRX's hull, hydrodynamics and two aft thrusters, but only the sensors in my physical architecture, GNSS and IMU. VRX's competition boat also carries three cameras and a 3D lidar; rendered on the CPU, they slowed the simulation to under 2 % of real time.
- **My own world** ([`worlds/solent_open_water.sdf`](worlds/solent_open_water.sdf)): open water off Spithead with VRX's wind and waves, georeferenced so the GNSS reads Solent coordinates. VRX's Sydney world downloads its shore and buoy models from Gazebo Fuel every time it starts.

[`launch/sim.launch.py`](launch/sim.launch.py) starts both through VRX's own launch helpers, with the boat at a chosen position and heading.

```bash
docker build -t solent-usv-vrx docker/vrx
scripts/run_smoke_test.sh     # unit tests + smoke test; exits 1 if a check fails
```

The smoke test ([`scripts/smoke_test.py`](scripts/smoke_test.py)) applies 400 N to both thrusters for 20 s, then ±300 N to turn on the spot. It checks the motion from the ground-truth pose. The checks themselves are pure Python ([`scripts/smoke_metrics.py`](scripts/smoke_metrics.py)), unit-tested with pytest. Results on my Mac (Apple Silicon, no NVIDIA GPU):

| Requirement | Check | Result |
|---|---|---|
| R1.1 Headless | `gz sim -s` in Docker, no GPU | Pass |
| R1.2 Real time | Real-time factor ≥ 0.5 | Pass: 1.00 |
| R1.3 Forward | ≥ 5 m forward within 20 s, equal thrust | Pass: 39.0 m |
| R1.4 Turn | Yaw rate towards the weaker thruster | Pass: +28.2 °/s, drifting only 0.7 m |
| R1.5 Visualisation | Pose visible in Lichtblick | Pass, checked by eye |

To watch the boat, I run the simulation with `foxglove_bridge` and the Lichtblick web viewer with my layout, then open the URL that `run_viewer.sh` prints. The layout has a 3D view following the boat, thrust and yaw rate plots, and a map panel that puts the GNSS position on an OpenStreetMap map of the Solent: the simulated world is georeferenced, so the boat appears off Portsmouth.
```bash
scripts/run_sim_viz.sh        # terminal 1
scripts/run_viewer.sh         # terminal 2
```
The 3D view draws the WAM-V from its URDF on `/wamv/robot_description`; `foxglove_bridge` serves the hull meshes to the browser from their `package://` paths.

![The WAM-V in Lichtblick: 3D view, its GNSS position on a map of Spithead, thrust and yaw rate](docs/img/milestone1_lichtblick.jpg)

## The physics behind the navigation
How the boat will hold a track across a tidal stream, which is what milestones 2 and 5 implement. It is the same reasoning as working out a course to steer on a chart, written as a guidance law.

> **Try it:** [interactive version of these diagrams](https://adricampos10.github.io/solent-usv/guidance/), with sliders for the boat speed, the current, the distance off the track and the look-ahead.

### Heading is not course
- **Heading (ψ)** is where the bow points. It is what the heading controller steers.
- **Course over ground (χ)** is where the boat actually goes over the seabed.

With no current they are the same. With a cross current the boat crabs: it points one way and travels another. The guidance law works out the **desired heading** ψ<sub>d</sub> that makes the course over ground follow the track.

### The guidance law
Two steps. Line-of-sight guidance decides the **course over ground** the boat should make good to get back onto the track, and the feedforward turns that course into a **heading**, allowing for the current:
```math
\chi_d \;=\; \chi_p \;-\; \arctan\!\left(\frac{e + \kappa\, y_{int}}{\Delta}\right),
\qquad
\dot y_{int} \;=\; \frac{U\,\Delta\, e}{\Delta^2 + (e + \kappa\, y_{int})^2}
```
```math
\psi_d \;=\; \chi_d \;-\; \arcsin\!\left(\frac{v_\perp}{U}\right)
```

| Symbol | Meaning |
|---|---|
| χ<sub>p</sub> | Track angle: the direction of the leg from one waypoint to the next |
| χ<sub>d</sub> | Desired course over ground |
| ψ<sub>d</sub> | Desired heading, what the heading controller steers to |
| e | Cross-track error: distance from the track, positive to starboard |
| Δ | Look-ahead distance along the track |
| y<sub>int</sub>, κ | Integral state (m) and its gain (dimensionless) |
| v<sub>⊥</sub> | Component of the predicted current across the desired course χ<sub>d</sub>, positive when it pushes the boat to starboard |
| U | Boat speed through the water |

**Conventions.** Angles are nautical: measured from north, clockwise, positive to starboard, so the minus signs mean "back towards the track" and "into the current". Inside the guidance code I work in NED (north-east-down, as in Fossen's textbook), so these formulas apply exactly as written. ROS uses ENU instead, with yaw measured anticlockwise from east (REP 103), and there the signs flip. So I convert only at the boundary with ROS, and unit-test that conversion and the angle wrapping (from 359° to 1° is 2°, not 358°).

![The guidance law at the boat: θ turns the track into the desired course, β turns the course into the heading](docs/img/guidance_law.svg)

**1. Track angle.** With no current and the boat on the line, steering along the leg is enough. In nautical terms χ<sub>p</sub> = atan2(Δeast, Δnorth), east first. The diagram below uses the maths convention instead, atan2(Δy, Δx) with 0° = east and angles anticlockwise; the nautical bearing is 90° minus that angle. Either way it has to be atan2, not arctan of the ratio: the division loses the signs, so plain arctan can't tell a leg heading north-east from one heading south-west.

![atan2 compared with arctan as the direction turns all the way round](docs/img/guidance_atan2.svg)

**2. Line-of-sight (LOS) guidance.** It brings the boat back onto the track. The boat aims at a point a distance Δ ahead on the track. The angle θ between straight ahead along the track and the line to that point is the correction: the two legs of the triangle are Δ and e, so θ = atan(e/Δ) towards the line, and the desired course is χ<sub>d</sub> = χ<sub>p</sub> − θ. At e = 10 m and Δ = 40 m that is 14°, and it fades smoothly to zero as the boat reaches the line. Why arctan and not a simple linear rule, turning in proportion to the distance off the track? Near the track they agree: for small angles atan(e/Δ) ≈ e/Δ, which with Δ = 40 m is about 1.4° per metre. But a linear rule keeps growing: at 1.4° per metre it passes 90° at 64 m off the track and turns the boat back the way it came. arctan can't: the aim point is always ahead, so θ stays below 90° however far off the boat is. Δ is the main tuning knob: short converges fast but can oscillate, long is smooth but slow. A usual starting point is 2 to 5 boat lengths, 10 to 25 m for the WAM-V; the example and the diagrams use Δ = 40 m only so the triangles are easy to read.

How Δ shapes the approach, for a boat 30 m off the track:

| Δ | Cut-in angle atan(30/Δ) | Behaviour |
|---|---|---|
| 10 m | 72° | Almost square to the track: very aggressive |
| 15 m | 63° | Aggressive: arrives fast, but in the simulation it overshot by 1.3 m |
| 20 m | 56° | What I use for the WAM-V: overshoot about 0.5 m |
| 40 m | 37° | Gentle, but slow to arrive |

If the boat could turn instantly, the error would fall to about a third every Δ metres run along the track (see [Milestone 2](#milestone-2-guidance-and-control) below).

![arctan: the boat aims at a point on the track 40 m ahead; the further off the track, the bigger the turn θ, but never 90°, while a linear rule ends up turning the boat back](docs/img/guidance_arctan.svg)

**3. Integral LOS (ILOS).** Suppose the current forecast is 4° short. Plain LOS then settles off the track, at the distance where its correction makes up those 4°, and stays there. The integral state y<sub>int</sub> keeps growing while that offset lasts, until it covers the missing angle and the error goes back to zero. It mops up any steady error: a wrong tidal forecast, leeway from the wind, model errors. I use the integral LOS of Børhaug, Pavlov and Pettersen (2008), the one in Fossen's *Handbook of Marine Craft Hydrodynamics and Motion Control*, in the form of Caharija et al. (2016) that scales the rate by the speed U, so y<sub>int</sub> is in metres and a gain κ tuned at one speed works at another. Its integral grows at the rate UΔe / (Δ² + (e + κ y<sub>int</sub>)²), which gets small when the boat is far from the track. So it winds up much less after a large error, such as a turn at a waypoint or a collision-avoidance manoeuvre, than a plain ∫e dt would. I still reset it on each new leg.

**4. Feedforward: the course to steer.** It corrects for the current *before* any error appears, using the predicted tidal stream. To make good the desired course χ<sub>d</sub>, the sideways part of the boat's velocity through the water has to cancel the current across that course. Pointing an angle β into the current gives a sideways velocity of U·sin β, so:
```math
U \sin\beta = v_\perp \quad\Rightarrow\quad \beta = \arcsin\!\left(\frac{v_\perp}{U}\right)
```
This is the tidal vector triangle from passage planning. On the line, χ<sub>d</sub> = χ<sub>p</sub> and v<sub>⊥</sub> is simply the current across the track: at U = 3 m/s (about 6 knots) in a 1 m/s (about 2 knots) cross current, β = asin(1/3) ≈ 19.5° into the current. Speed over the ground along the course becomes U·cos β plus the along-course part of the current, and the speed controller deals with that. If the cross current is as fast as the boat (v<sub>⊥</sub> ≥ U), no heading can hold the course: the code has to detect it and flag it, and the planner should avoid that leg at that state of the tide.

Two practical limits. The term is only as good as the prediction: if the real stream is 1.2 m/s instead of 1.0, the boat needs 23.6° and gets 19.5°, and the integral has to make up the rest. And U is speed *through the water*, which the WAM-V can't measure: it has no log, and GNSS gives speed over the ground. So I estimate U = |v<sub>ground</sub> − v<sub>current</sub>| with the predicted current (milestone 5); using the speed over the ground instead would get β wrong in a strong stream.

![arcsin: the angle into the current grows with the cross current, until the current is faster than the boat](docs/img/guidance_arcsin.svg)

### A worked example
Track 090° (due east), 1 m/s current setting south (pushing the boat to starboard), U = 3 m/s, boat 10 m to starboard of the line, Δ = 40 m:

| Step | Calculation | Result |
|---|---|---|
| Track angle | χ<sub>p</sub> | 090° |
| LOS | θ = atan(10 / 40) = 14.0° towards the line | course χ<sub>d</sub> = 076.0° |
| Current across that course | 1 m/s × cos 14.0° = 0.97 m/s | |
| Feedforward | β = asin(0.97 / 3) = 18.9° into the current | heading ψ<sub>d</sub> = **057.1°** |

The boat heads 057.1° and its course over ground is exactly 076.0°, back towards the line. Once on it, θ drops to zero, the course becomes 090°, the whole 1 m/s is across it, β = 19.5° and the heading settles at **070.5°**: the boat crabs, but its course over ground is exactly 090°. If the forecast is off, the integral adds the missing degrees.

You can change every value in this example in the [interactive version](https://adricampos10.github.io/solent-usv/guidance/).

### Each term on its own
This is what milestone 5 compares in simulation, with recordings of each run to show the boat behaves as the trigonometry predicts:

| Method | In a cross current |
|---|---|
| Homing (bow always at the destination) | Swept down-tide; the path is a curve |
| LOS alone | Parallel to the track but offset from it, for good |
| LOS + integral | Back on the track, but slowly: it has to learn the whole current |
| Feedforward + LOS + integral | Straight from the start; the integral only trims |

In the Solent the stream changes with the tide during a passage, so the feedforward is recomputed all the time from the predicted current at the boat's position and the current time, and the integral only has a small residual to follow.

### From force and moment to thrust: actuator allocation
The heading and speed controllers ask for a surge force X (N) and a yaw moment N (N·m). The allocation layer ([`gnc/allocation.py`](gnc/allocation.py)) turns them into one thrust per thruster. It is the only part that knows which boat it drives: the monohull of milestone 9 would only replace this layer.

On the WAM-V the two thrusters sit b = 1.027 m either side of the centreline. With body axes x forward and y to starboard:
```math
X = T_{left} + T_{right} \qquad N = b\,(T_{left} - T_{right})
```
so each thruster gets a common part to go ahead and a differential part to turn:
```math
T_{left} = \frac{X}{2} + \frac{N}{2b} \qquad T_{right} = \frac{X}{2} - \frac{N}{2b}
```
A positive N turns the boat to starboard, so the left thruster pushes harder. For example, X = 2000 N and N = 1000 N·m give a common part of 1000 N and a differential part of 1000 / 2.054 ≈ 487 N: 1487 N on the left, 513 N on the right.

Each thruster gives at most 2354 N ahead but only 1000 N astern (a propeller works worse in reverse). When the request is beyond that, the surge part gives way first and the turn is kept, because holding the heading matters more for safety than holding the speed. Usually that means less speed; but because astern is weaker, a hard turn from rest also gets some thrust ahead (X = 0 and N = 3000 N·m give +1921 N and −1000 N). Only a yaw moment beyond about 3445 N·m (one thruster at +2354 N, the other at −1000 N) is cut too.

> **Try it:** [interactive version](https://adricampos10.github.io/solent-usv/allocation/), with sliders for X and N.

## Milestone 2: guidance and control
The motion controller ([`nodes/motion_controller.py`](nodes/motion_controller.py)) is a ROS 2 node that only converts messages and calls into my pure-Python [`gnc`](gnc/) package. Every 0.1 s of simulated time it:
1. reads the pose that VRX publishes on `/wamv/pose` (ENU) and turns it into NED position and nautical heading, with speed and course over the ground from the change in position over the last second ([`gnc/state.py`](gnc/state.py)). In this milestone the pose is the simulator's ground truth, so I test guidance and control on their own; estimating it from GNSS and IMU comes later;
2. takes the yaw rate from the IMU;
3. runs the guidance (LOS along the route), the heading and speed PIDs, and the actuator allocation;
4. sends thrust in newtons to the two thrusters, and publishes the cross-track error, heading, desired heading and speed on `/gnc/*` for plotting.

Each scenario is a YAML file in [`scenarios/`](scenarios/) with the spawn pose, the route and the requirements it checks. [`scripts/run_scenario.sh`](scripts/run_scenario.sh) starts the simulation headless with the boat at the spawn pose, runs the controller until the boat has stopped at the last waypoint, logs every control step to `results/<name>.csv`, and checks each requirement with pure-Python metrics ([`scripts/route_metrics.py`](scripts/route_metrics.py), unit-tested with pytest). It exits with status 1 if a check fails.
```bash
scripts/run_scenario.sh scenarios/offset_start.yaml
VIZ=true scripts/run_scenario.sh scenarios/dog_leg.yaml    # and scripts/run_viewer.sh to watch it
scripts/run_scenario.sh scenarios/straight_leg.yaml -p delta:=15.0   # override a controller parameter
```

Results at 2 m/s in calm water, with a look-ahead Δ = 20 m and the PID gains in the node. Repeated runs differ by up to a couple of tenths of a metre, because the controller's timing against the simulation is not deterministic:

| Scenario | Requirement | Result |
|---|---|---|
| Straight leg, 350 m | R2.2 track: RMS < 2 m, max < 4 m | Pass: RMS 0.05 m, max 0.09 m |
| | R2.5 heading within ±3° | Pass: max 0.58° |
| | R2.6 speed within ±0.2 m/s | Pass: max 0.04 m/s, mean 2.00 m/s |
| Start 30 m off the track | R2.3 within 2 m by 150 m, overshoot ≤ 2 m | Pass: within 2 m after 37 m, overshoot 0.49 m |
| Dog-leg, 250 m + 250 m | R2.2 on the second leg, after the turn | Pass: RMS 0.66 m, max 1.61 m |
| All three | R2.4 legs in order, zero thrust at the end | Pass |
| | R2.7 thrust within −1000 to 2354 N | Pass: −29 to 986 N |

The 30 m offset start shows the LOS geometry at work. If the boat could turn instantly, its course would always be χ<sub>p</sub> − atan(e/Δ). Moving at speed U, its distance off the track would change at −U·sin(atan(e/Δ)) while it ran along the track at U·cos(atan(e/Δ)), so de/ds = −e/Δ: the error falls exponentially with the distance run, e(s) = e<sub>0</sub>·exp(−s/Δ), falling to about a third every Δ metres. The real boat first has to turn, so it starts slower; then its heading lags behind the desired heading as that swings back towards the track, so it holds a steeper intercept for a little longer, closes faster than the ideal curve and overshoots by about half a metre. With Δ = 15 m it closed faster still and overshot by 1.3 m, too close to the 2 m limit, which is why I chose 20 m.

![Distance off the track against distance run along it, from 30 m off: the WAM-V in VRX next to the ideal LOS curve](docs/img/milestone2_offset_start.svg)

![The dog-leg route and the WAM-V's path over the ground, switching legs inside the 10 m acceptance circle](docs/img/milestone2_dog_leg.svg)

GitHub Actions ([`.github/workflows/ci.yml`](.github/workflows/ci.yml)) runs all of this on every push: the unit tests, the milestone 1 smoke test, and every file in `scenarios/` in its own headless simulation, one parallel job each, with a summary table of the requirement checks. The simulation image is built once and kept in the Actions cache. On GitHub's runners the results match my Mac's to within a few centimetres.

The recording below is the same 30 m offset start in Lichtblick: the planned route in orange and the track made good in blue, seen from above with north up, next to the cross-track error and the heading error. [`scripts/record_scenario.sh`](scripts/record_scenario.sh) makes it without touching my screen: the simulation, the Lichtblick web viewer and a headless Chromium run on one Docker network, and Chromium takes a screenshot every half second while the boat drives the route. Chromium renders in software and shares the CPU with Gazebo, so the simulation runs at a quarter of real time while recording; the controller runs on simulation time, so the boat behaves exactly the same.
```bash
CAPTION="..." scripts/record_scenario.sh scenarios/offset_start.yaml 75   # 75 simulated seconds -> results/offset_start.gif and .mp4
```

![The WAM-V in Lichtblick joining the track from 30 m off: route, track, cross-track error and heading error](docs/img/milestone2_offset_start.gif)

## Milestone 3: chart and A\* planner
The boat now plans its own route on a chart of the Solent, keeping clear of the shallows, and follows it with the controller of milestone 2. The requirements (R3.1–R3.7, traced to the system requirement SR1, under-keel clearance) are in [`verification.sysml`](docs/sysml/verification.sysml).

**The chart** ([`gnc/chart.py`](gnc/chart.py)). I cut the Solent, from Spithead to west of Cowes, out of the EMODnet Digital Terrain Model 2024 ([`data/`](data/)). Its cells are 1/16 arc-minute: about 116 m north–south but only 73 m east–west at this latitude. For each cell EMODnet gives the mean of the soundings and also the shallowest one; I plan on the shallowest, because the mean hides a shoal smaller than the cell (in 514 cells of this tile the mean is deep enough and the shallowest sounding is not). Cells that EMODnet filled in from their neighbours, with no soundings of their own, count as no data. The heights are referenced to Lowest Astronomical Tide, and until milestone 4 adds the tide I plan on them as they are: the water is almost never lower than that, and the 1 m margin covers the few tenths of a metre a negative surge can take off.

Latitude and longitude become metres north and east of the world origin the way Gazebo does it, through Earth-centred coordinates on the WGS84 ellipsoid, so a point on the chart and the same point in the simulation agree. Then I resample the chart onto square 25 m cells. That adds no detail, since each 25 m cell copies the depth of the chart cell it falls in, but it keeps the geometry simple and exact. A cell is forbidden if it is land, has no data, or has less water than the draft (0.5 m, set by the WAM-V's propellers) plus a 1 m margin, so 1.5 m.

![The planning grid: land and no data in grey, forbidden water in sand, the 120 m clearance in orange, and navigable water in blue, darker with depth](docs/img/milestone3_chart.png)

**The planner** ([`gnc/planner.py`](gnc/planner.py)). Every point of the route has to stay at least 120 m from the edge of any forbidden cell (R3.2). That covers the uncertainty of where a 115 m chart cell really ends and the boat's cross-track error; a shoal smaller than a cell is still a known limit of this chart.
1. *Where the search may go.* A point on the step between two neighbouring cell centres, even a diagonal one, is never more than 25/√2 ≈ 17.7 m from one of them. So I let A\* use only cells whose centre is 120 + 17.7 m from forbidden water, and then the whole grid path meets R3.2.
2. *A\*.* Eight neighbours, each step costing its length, and the octile distance, the shortest path with no obstacles, as the heuristic. It never overestimates and never drops by more than the step just taken, so A\* finds a path exactly as short as Dijkstra's (R3.3, checked in the tests on random grids and on the Solent) while expanding far fewer cells.
3. *Waypoints.* The grid path zigzags in 45° steps, so I reduce it to the few waypoints the guidance needs: from each waypoint I go as far along the path as a straight leg stays clear, checked every 12.5 m, and then drop any waypoint that turns by less than 5° if the merged leg is still clear (R3.4).

If the start or the destination is in forbidden water, too close to it, or no route keeps the clearance, the planner says so instead of returning one, and the boat does not start (R3.6). The grid takes under a second to build at start-up; on the whole tile a plan takes well under 0.1 s, against 5 s allowed (R3.5). From Spithead into Southampton Water the route passes north of the Ryde Middle and the Bramble Bank, 16.6 km in four waypoints:

![Planned route from Spithead into Southampton Water, past the Ryde Middle and the Bramble Bank](docs/img/milestone3_route.png)

A shortest path keeps as close to the shallows as it is allowed: here its nearest point is 121 m from forbidden water. That meets R3.2, but a skipper would keep to the middle of the channel. A cost that grows near the shallows would do the same, at the price of a route that is no longer the shortest; I leave it for later.

**In the simulation.** The route planner node ([`nodes/route_planner.py`](nodes/route_planner.py)) builds the grid at start-up and publishes it for Lichtblick. When it gets a destination, on `/mission/destination` or as a parameter, it plans from the boat's position and publishes the route. The motion controller, with `route_topic` set, follows each new route from its first leg, and keeps the thrusters at zero while it has none. A scenario file names a destination instead of waypoints:
```bash
scripts/run_scenario.sh scenarios/round_spitbank_fort.yaml
scripts/run_scenario.sh scenarios/no_route.yaml
```

Spitbank Fort, just north-east of the world origin, shows on the chart as a cell with no usable depth, so a straight line past it comes too close and the route has to go round:

| Scenario | Requirement | Result |
|---|---|---|
| Round Spitbank Fort, 1.28 km, 2 legs | R3.7 R2.2 on every leg of 300 m or more | Pass: RMS 0.03 and 0.15 m, max 0.08 and 0.60 m |
| | R3.7 track made good ≥ 100 m from forbidden water | Pass: 124.8 m |
| | R3.7 stop within 10 m of the destination | Pass: 9.9 m |
| Destination on the fort | R3.6 no route, the boat does not start | Pass: no route, 0 N for 30 s, drifted 0.06 m |

The stop is always close to 10 m because the controller ends the route on entering the 10 m acceptance circle of the last waypoint (R2.4). The check on the track made good is the only test of the boat's real clearance from the shallows: VRX has no seabed, so in the simulation the boat can never run aground.

![Spitbank Fort: the planned route in magenta and the track the WAM-V made good in VRX in cyan, round the 120 m clearance in orange](docs/img/milestone3_spitbank_fort.png)

## System design (SysML v2, Arcadia levels)
Before I implement each milestone, I model it in **SysML v2 textual notation**, in [`docs/sysml/`](docs/sysml). I organise the model following the four levels of the Arcadia method, one file per level, linked by allocations, so every part of the design traces back to a need in the Solent:

| Level | File | Question it answers |
|---|---|---|
| 1. Operational analysis | [`1_operational.sysml`](docs/sysml/1_operational.sysml) | What happens on the Solent today: ferries, large ships, small craft, VTS, and the rules (COLREGs, IALA A, the Moving Prohibited Zone). The boat doesn't appear yet. |
| 2. System analysis | [`2_system.sysml`](docs/sysml/2_system.sysml) | What the USV must do, as a black box: its functions, interfaces and system requirements, each derived from a level-1 rule. |
| 3. Logical architecture | [`3_logical.sysml`](docs/sysml/3_logical.sysml) | Which technology-independent components do it (localisation, chart model, planner, collision avoidance...), with each system function allocated to one. |
| 4. Physical architecture | [`4_physical.sysml`](docs/sysml/4_physical.sysml) | What implements them: hardware (the VRX WAM-V) and ROS 2 nodes. It grows milestone by milestone. |
| Verification | [`verification.sysml`](docs/sysml/verification.sysml) | The simulation, the requirements of each milestone, and the tests that verify them. |

Because the model is plain text, it is versioned and reviewed in git like the code. I validate it and render its diagrams with the official OMG pilot implementation, running in Docker so I don't need Java on my Mac:
```bash
docker build -t solent-usv-sysml docker/sysml
docker run --rm -v "$PWD":/ws solent-usv-sysml python scripts/check_sysml.py
```
The script exits with an error if the model doesn't resolve, so it can run in CI.

| Logical architecture | Operating modes |
|---|---|
| ![Logical components and their connections](docs/sysml/diagrams/3_logical_architecture.svg) | ![Operating mode state machine](docs/sysml/diagrams/3_operating_mode.svg) |

More views: [operational context](docs/sysml/diagrams/1_operational_context.svg), [system context](docs/sysml/diagrams/2_system_context.svg), [system requirements](docs/sysml/diagrams/2_system_requirements.svg), [physical architecture](docs/sysml/diagrams/4_physical_architecture.svg), and for milestone 2 the [motion controller](docs/sysml/diagrams/3_motion_controller.svg) (guidance, then heading and speed control, then actuator allocation), its [route following](docs/sysml/diagrams/3_route_following.svg) states and its [requirements](docs/sysml/diagrams/verification_milestone2.svg); for milestone 3 the [route planning](docs/sysml/diagrams/3_route_planning.svg) states and the [requirements](docs/sysml/diagrams/verification_milestone3.svg).

## Data sources
| Data | Source | Licence | How I use it |
|---|---|---|---|
| Bathymetry | [EMODnet Bathymetry](https://emodnet.ec.europa.eu/en/bathymetry) DTM 2024, cells of 1/16 arc-minute (about 116 × 73 m here), heights referenced to LAT | Free use and redistribution with attribution | Downloaded once from the EMODnet ERDDAP server with [`scripts/fetch_emodnet.py`](scripts/fetch_emodnet.py) and stored, with its citation, in [`data/`](data/) |
| Seamarks | [OpenSeaMap](https://www.openseamap.org/) `seamark:*` tags from OpenStreetMap, through the Overpass API | ODbL, © OpenStreetMap contributors | Query once and store a GeoJSON snapshot |
| Tides | [ADMIRALTY UK Tidal API](https://admiraltyapi.portal.azure-api.net/), Discovery tier (free) | UKHO terms | High and low water times and heights; needs a free API key |

I don't use Navionics or any other proprietary chart data.
