// Verification: the simulation that stands in for the real boat, the
// requirements of each milestone, and the tests that verify them.
package Verification {
    private import ISQ::*;
    private import SI::*;
    private import ScalarValues::*;
    private import PhysicalArchitecture::*;

    // VRX in Docker: Gazebo plays the hull, thrusters and sensors.
    part def SimulationStack {
        attribute realTimeFactor : Real;   // simulated seconds per wall-clock second
        attribute headless : Boolean;
        part usv : PhysicalUSV;
        part tidalCurrent : TidalCurrentGenerator;   // from milestone 5
    }

    // VRX has no current: my own Python node pushes the hull through Gazebo's
    // wrench topic, with strength and direction following the tide.
    part def TidalCurrentGenerator {
        attribute maxSpeed : SpeedValue;
    }

    // ---------- Milestone 1: VRX in Docker ----------
    requirement def <'R1.1'> HeadlessSimulation {
        doc /* The simulation shall run headless in Docker on an arm64 Mac without an NVIDIA GPU. */
        subject sim : SimulationStack;
        require constraint { sim.headless }
    }
    requirement def <'R1.2'> RealTimePerformance {
        doc /* The simulation shall run at a real-time factor of at least 0.5. */
        subject sim : SimulationStack;
        attribute minRealTimeFactor : Real = 0.5;
        require constraint { sim.realTimeFactor >= minRealTimeFactor }
    }
    requirement def <'R1.3'> ForwardThrust {
        doc /* With equal positive thrust on both thrusters, the USV shall move forward
             * at least 5 m within 20 s. */
        subject sim : SimulationStack;
        attribute minDistance : LengthValue = 5 [m];
        attribute timeLimit : TimeValue = 20 [s];
    }
    requirement def <'R1.4'> DifferentialTurn {
        doc /* With opposite thrust on the two thrusters, the USV shall turn on the spot,
             * with yaw rate in the direction of the stronger forward thruster. */
        subject sim : SimulationStack;
    }
    requirement def <'R1.5'> Visualisation {
        doc /* The pose of the USV shall be visible in Lichtblick through foxglove_bridge. */
        subject sim : SimulationStack;
    }

    requirement milestone1Requirements {
        subject sim : SimulationStack;
        requirement headless : HeadlessSimulation;
        requirement performance : RealTimePerformance;
        requirement forward : ForwardThrust;
        requirement turn : DifferentialTurn;
        requirement visualisation : Visualisation;
    }

    part milestone1 : SimulationStack;
    satisfy milestone1Requirements by milestone1;

    // Smoke test (scripts/run_smoke_test.sh): starts the headless simulation,
    // applies thrust and checks the motion from the ground-truth pose.
    verification def SmokeTest {
        subject sim : SimulationStack;
        objective {
            verify milestone1Requirements.headless;
            verify milestone1Requirements.performance;
            verify milestone1Requirements.forward;
            verify milestone1Requirements.turn;
        }
    }

    // R1.5 is checked by eye: scripts/run_sim_viz.sh + scripts/run_viewer.sh.
    verification def VisualInspection {
        subject sim : SimulationStack;
        objective {
            verify milestone1Requirements.visualisation;
        }
    }

    // ---------- Milestone 2: guidance and control ----------
    // Calm water, ground-truth pose from Gazebo (state estimation comes later).
    // The numbers are first targets; I tune them during the milestone and keep
    // the model and the tests in step.
    requirement def <'R2.1'> AngleConventions {
        doc /* All guidance and control calculations shall use NED axes and nautical
             * angles (from north, clockwise). Poses and commands shall be converted
             * to and from ROS's ENU only at the ROS boundary, and every angle
             * difference shall be wrapped to [-180°, 180°). */
        subject sim : SimulationStack;
    }
    requirement def <'R2.2'> TrackFollowing {
        doc /* In calm water at 2 m/s on a straight leg of at least 300 m, once the boat
             * has run 60 m along the leg, the cross-track error shall stay below 2 m
             * RMS and 4 m at most. */
        subject sim : SimulationStack;
        attribute speed : SpeedValue = 2 [m/s];
        attribute maxRms : LengthValue = 2 [m];
        attribute maxError : LengthValue = 4 [m];
    }
    requirement def <'R2.3'> TrackConvergence {
        doc /* Starting 30 m off a straight leg and parallel to it, the boat shall bring
             * the cross-track error below 2 m within 150 m along the leg, without
             * overshooting to the other side by more than 2 m. */
        subject sim : SimulationStack;
        attribute initialOffset : LengthValue = 30 [m];
        attribute withinDistance : LengthValue = 150 [m];
        attribute maxOvershoot : LengthValue = 2 [m];
    }
    requirement def <'R2.4'> WaypointSequencing {
        doc /* The boat shall follow the waypoints in order. It shall switch to the next
             * leg when it enters a 10 m acceptance circle around the waypoint or
             * crosses the line through the waypoint perpendicular to the leg, and
             * shall set thrust to zero at the last waypoint. */
        subject sim : SimulationStack;
        attribute acceptanceRadius : LengthValue = 10 [m];
    }
    requirement def <'R2.5'> HeadingStability {
        doc /* On a straight leg in calm water, once settled, the heading shall stay
             * within 3° of the desired heading. */
        subject sim : SimulationStack;
    }
    requirement def <'R2.6'> SpeedHolding {
        doc /* Once settled, speed over the ground shall stay within 0.2 m/s of the
             * speed setpoint. */
        subject sim : SimulationStack;
        attribute tolerance : SpeedValue = 0.2 [m/s];
    }
    requirement def <'R2.7'> ThrustLimits {
        doc /* Each thruster command shall stay between -1000 N and 2354 N. When the
             * demand saturates, the allocation shall keep the yaw moment and reduce
             * the surge force. */
        subject sim : SimulationStack;
        attribute minThrust : ForceValue = -1000 [N];
        attribute maxThrust : ForceValue = 2354 [N];
    }

    requirement milestone2Requirements {
        subject sim : SimulationStack;
        requirement angles : AngleConventions;
        requirement trackFollowing : TrackFollowing;
        requirement convergence : TrackConvergence;
        requirement sequencing : WaypointSequencing;
        requirement heading : HeadingStability;
        requirement speed : SpeedHolding;
        requirement thrustLimits : ThrustLimits;
    }

    part milestone2 : SimulationStack;
    satisfy milestone2Requirements by milestone2;

    // Pure-Python unit tests with pytest, no ROS: frame conversion and angle
    // wrapping, leg switching, and allocation at and beyond the thrust limits.
    verification def GuidanceUnitTests {
        subject sim : SimulationStack;
        objective {
            verify milestone2Requirements.angles;
            verify milestone2Requirements.sequencing;
            verify milestone2Requirements.thrustLimits;
        }
    }

    // YAML scenarios run in the headless simulation, with metrics computed in
    // pure Python from the logged pose and commands (scripts/route_metrics.py):
    // a straight leg, a start 30 m off the track, and a dog-leg route
    // (scenarios/straight_leg.yaml, offset_start.yaml, dog_leg.yaml).
    verification def GuidanceScenarios {
        subject sim : SimulationStack;
        objective {
            verify milestone2Requirements.trackFollowing;
            verify milestone2Requirements.convergence;
            verify milestone2Requirements.sequencing;
            verify milestone2Requirements.heading;
            verify milestone2Requirements.speed;
            verify milestone2Requirements.thrustLimits;
        }
    }

    // ---------- Milestone 3: chart and A* planner ----------
    // Charted depth only: the tide is added in milestone 4. Chart datum in the
    // Solent is approximately LAT. The height of tide falls below it only with
    // negative surges (high pressure, offshore winds), by a few tenths of a
    // metre, which the 1.0 m margin covers; so planning on charted depth meets
    // SR1 conservatively. EMODnet mixes vertical references by survey, so I
    // check the reference of the surveys behind this tile before relying on it.
    requirement def <'R3.1'> ChartGrid {
        doc /* The chart model shall resample the EMODnet bathymetry (mean depth per
             * cell below chart datum; cells of 1/16 arc-minute, about 116 m north-
             * south and 73 m east-west at 50.8 N) to a planning grid of square
             * 25 m cells in metres north and east of the world origin, each taking
             * the depth of the chart cell it falls in. A cell shall be forbidden
             * when it is land, has no data, or its depth is less than the draft
             * plus the safety margin. A land point on the Isle of Wight and the
             * Bramble Bank shall fall in the right cells, within half a chart
             * cell. */
        subject sim : SimulationStack;
        attribute draft : LengthValue = 0.5 [m];
        attribute safetyMargin : LengthValue = 1.0 [m];
        attribute cellSize : LengthValue = 25 [m];
    }
    requirement def <'R3.2'> ShallowClearance {
        doc /* Every point of the planned route, including the straight legs between
             * waypoints, shall be at least 120 m from the nearest edge of any
             * forbidden cell. The 120 m covers the uncertainty of where a chart
             * cell boundary really is and the boat's cross-track error. A shoal
             * smaller than a chart cell is averaged into a deeper mean and is not
             * seen at all: a known limit of a 115 m mean grid. */
        subject sim : SimulationStack;
        attribute minClearance : LengthValue = 120 [m];
    }
    // R3.3-R3.5 are design and performance requirements of the planner, with
    // no system requirement above them.
    requirement def <'R3.3'> ShortestPath {
        doc /* On the 8-connected planning grid, with the cost of a step equal to its
             * length and the octile distance as heuristic (admissible and
             * consistent), the A* path shall have the same cost as the path
             * Dijkstra finds on the same grid, within a relative tolerance of
             * 1e-9 for floating-point rounding. */
        subject sim : SimulationStack;
    }
    requirement def <'R3.4'> RouteSimplification {
        doc /* The planner shall reduce the grid path to waypoints for the guidance:
             * every leg straight and meeting R3.2, checked at points no more than
             * 12.5 m (half a planning cell) apart along it; every intermediate
             * waypoint a turn of at least 5°; and the route no longer than the
             * grid path. */
        subject sim : SimulationStack;
        attribute minTurn : AngularMeasureValue = 5 ['°'];
        attribute checkSpacing : LengthValue = 12.5 [m];
    }
    requirement def <'R3.5'> PlanningTime {
        doc /* With the planning grid already built at start-up, A* plus
             * simplification shall plan from Spithead to a point off Cowes,
             * outside the harbour (whose entrance is narrower than twice the
             * R3.2 clearance), in under 5 s in the Docker container on the
             * development Mac. The route passes the Ryde Middle and the Bramble
             * Bank and shall keep the R3.2 clearance from both. */
        subject sim : SimulationStack;
        attribute maxTime : TimeValue = 5 [s];
    }
    requirement def <'R3.6'> NoRoute {
        doc /* If the start or the destination is in forbidden water or within the
             * R3.2 clearance of it, or no route meets R3.2, the planner shall
             * report that there is no route instead of returning one, and the
             * boat shall not start: thrust stays zero and the mode stays Idle. */
        subject sim : SimulationStack;
    }
    requirement def <'R3.7'> FollowPlannedRoute {
        doc /* In VRX, the boat shall follow a route the planner made from the chart:
             * on every leg of at least 300 m, the cross-track limits of R2.2 once
             * settled; the track made good at least 100 m from any forbidden cell
             * (VRX has no seabed, so this is the only check of the boat's real
             * clearance); and stop within 10 m of the destination. */
        subject sim : SimulationStack;
        attribute minTrackClearance : LengthValue = 100 [m];
        attribute arrivalRadius : LengthValue = 10 [m];
    }

    requirement milestone3Requirements {
        subject sim : SimulationStack;
        requirement chartGrid : ChartGrid;
        requirement clearance : ShallowClearance;
        requirement shortest : ShortestPath;
        requirement simplification : RouteSimplification;
        requirement planningTime : PlanningTime;
        requirement noRoute : NoRoute;
        requirement followRoute : FollowPlannedRoute;
    }

    part milestone3 : SimulationStack;
    satisfy milestone3Requirements by milestone3;

    // Traceability: these refine SR1. R3.6 is how the system meets the
    // "or follow" half of SR1: with no compliant route it does not move.
    dependency ChartGrid to SystemAnalysis::UnderKeelClearance;
    dependency ShallowClearance to SystemAnalysis::UnderKeelClearance;
    dependency NoRoute to SystemAnalysis::UnderKeelClearance;
    dependency FollowPlannedRoute to SystemAnalysis::UnderKeelClearance;

    // Known limitation for later milestones: a start at a pontoon or in a
    // marina is always within 120 m of a forbidden cell, so it gives no route.
    // That needs a relaxed clearance on the first and last legs.

    // Pure-Python unit tests with pytest, no ROS: the grid from a small
    // synthetic chart and from the real EMODnet tile (known cells), A* against
    // Dijkstra, clearance along every leg, simplification, timing from
    // Spithead to off Cowes, and the no-route answer.
    verification def PlannerUnitTests {
        subject sim : SimulationStack;
        objective {
            verify milestone3Requirements.chartGrid;
            verify milestone3Requirements.clearance;
            verify milestone3Requirements.shortest;
            verify milestone3Requirements.simplification;
            verify milestone3Requirements.planningTime;
            verify milestone3Requirements.noRoute;
        }
    }

    // YAML scenarios in the headless simulation: the planner makes the route
    // from the chart and the motion controller of milestone 2 follows it round
    // Spitbank Fort; and a destination on the fort, where the boat must stay
    // put (scenarios/round_spitbank_fort.yaml, no_route.yaml).
    verification def PlannerScenarios {
        subject sim : SimulationStack;
        objective {
            verify milestone3Requirements.clearance;
            verify milestone3Requirements.noRoute;
            verify milestone3Requirements.followRoute;
        }
    }
}
