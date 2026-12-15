// Level 3 of 4 (Arcadia): logical architecture.
// How the USV works, in technology-independent components. Each system
// function from level 2 is allocated to the component that performs it.
package LogicalArchitecture {
    private import SystemAnalysis::*;

    // ---------- Data exchanged between components ----------
    item def PoseEstimate;   // position, heading and velocity
    item def NavigableArea;  // where the boat may go now: depth + tide + buoyage
    item def TidalStream;    // predicted current (set and drift) at the boat's position
    item def TrafficTracks;  // other vessels and their predicted paths
    item def PlannedRoute;   // planned path to the destination
    item def Destination;    // where the mission goes, from the mission manager
    item def MotionCommand;  // desired speed and turn rate
    item def ModeCommand;    // manual, autonomous, stop
    item def MotionSetpoint; // desired heading and speed, from guidance to control
    item def GeneralisedForce; // surge force X and yaw moment N, from control to allocation

    port def Pose { out item pose : PoseEstimate; }
    port def Area { out item area : NavigableArea; }
    port def Stream { out item stream : TidalStream; }
    port def Tracks { out item tracks : TrafficTracks; }
    port def Route { out item route : PlannedRoute; }
    port def Goal { out item destination : Destination; }
    port def Motion { out item command : MotionCommand; }
    port def Mode { out item mode : ModeCommand; }
    port def Setpoint { out item setpoint : MotionSetpoint; }
    port def Force { out item force : GeneralisedForce; }

    // ---------- Logical components ----------
    part def Localisation {
        doc /* Estimates the boat's pose from satellite positioning and inertial data. */
        port pose : Pose;
    }
    part def ChartModel {
        doc /* Combines bathymetry, predicted tide and seamarks into the area that
             * is navigable right now, and predicts the tidal stream. Milestone 3:
             * charted depth only, as a grid of cells that are forbidden where they
             * are land, have no data, or are shallower than the draft plus the
             * safety margin. */
        port area : Area;
        port stream : Stream;
    }
    part def TrafficPicture {
        doc /* Tracks other vessels from AIS and predicts their paths. */
        port tracks : Tracks;
    }
    part def RoutePlanner {
        doc /* Plans a route through the navigable area to the destination: A* on the
             * chart grid, keeping clear of forbidden cells, then the grid path
             * reduced to the few waypoints the guidance follows (milestone 3). */
        port pose : ~Pose;
        port area : ~Area;
        port destination : ~Goal;
        port route : Route;
    }
    part def CollisionAvoidance {
        doc /* Adjusts the route around other vessels following the COLREGs. */
        port pose : ~Pose;
        port tracks : ~Tracks;
        port planned : ~Route;
        port safe : Route;
    }
    // The motion controller is three steps, so that only the last one knows
    // which boat it drives (milestone 2).
    part def Guidance {
        doc /* Integral line-of-sight guidance: from the pose and the route, the desired
             * course over ground; then the course to steer, allowing for the predicted
             * tidal stream, gives the desired heading. Also sets the speed and
             * switches legs at each waypoint. Works in NED and nautical angles. */
        port pose : ~Pose;
        port route : ~Route;
        port stream : ~Stream;
        port setpoint : Setpoint;
    }
    part def HeadingSpeedControl {
        doc /* PID loops on heading and speed. They ask for a surge force and a yaw
             * moment, with anti-windup, and zero both when the mode is not
             * autonomous. */
        port pose : ~Pose;
        port setpoint : ~Setpoint;
        port mode : ~Mode;
        port force : Force;
    }
    part def ActuatorAllocation {
        doc /* Turns the surge force and yaw moment into one command per actuator,
             * within its limits. On saturation it keeps the yaw moment and reduces
             * the surge force. The only step that changes with the hull. */
        port force : ~Force;
        port command : Motion;
    }

    part def MotionController {
        doc /* Follows the route: guidance, then heading and speed control, then
             * actuator allocation. The tidal stream corrects the desired heading,
             * not the forces. */
        port pose : ~Pose;
        port route : ~Route;
        port stream : ~Stream;
        port mode : ~Mode;
        port command : Motion;

        part guidance : Guidance;
        part control : HeadingSpeedControl;
        part allocator : ActuatorAllocation;

        bind pose = guidance.pose;
        bind pose = control.pose;
        bind route = guidance.route;
        bind stream = guidance.stream;
        bind mode = control.mode;
        bind command = allocator.command;
        connect guidance.setpoint to control.setpoint;
        connect control.force to allocator.force;
    }
    part def MissionManager {
        doc /* Receives missions and commands from shore and decides the operating
             * mode. */
        port mode : Mode;
        port destination : Goal;
    }

    part def LogicalUSV {
        part localisation : Localisation;
        part chart : ChartModel;
        part traffic : TrafficPicture;
        part planner : RoutePlanner;
        part avoidance : CollisionAvoidance;
        part controller : MotionController;
        part mission : MissionManager;

        connect localisation.pose to planner.pose;
        connect localisation.pose to avoidance.pose;
        connect localisation.pose to controller.pose;
        connect chart.area to planner.area;
        connect chart.stream to controller.stream;
        connect traffic.tracks to avoidance.tracks;
        connect planner.route to avoidance.planned;
        connect avoidance.safe to controller.route;
        connect mission.mode to controller.mode;
        connect mission.destination to planner.destination;
    }

    part logicalUsv : LogicalUSV;

    // ---------- Allocation of system functions (level 2 -> level 3) ----------
    allocate SystemAnalysis::usvFunctions.planRoute to logicalUsv.planner;
    allocate SystemAnalysis::usvFunctions.avoidShallowWater to logicalUsv.chart;
    allocate SystemAnalysis::usvFunctions.keepToChannel to logicalUsv.chart;
    allocate SystemAnalysis::usvFunctions.buildTrafficPicture to logicalUsv.traffic;
    allocate SystemAnalysis::usvFunctions.avoidCollision to logicalUsv.avoidance;
    allocate SystemAnalysis::usvFunctions.followRoute to logicalUsv.controller;
    allocate SystemAnalysis::usvFunctions.reportTelemetry to logicalUsv.mission;
    allocate SystemAnalysis::usvFunctions.stopOnCommand to logicalUsv.mission;

    // ---------- Behaviour of the mission manager ----------
    // Milestone 1 uses Idle, Manual and Stopped; autonomous modes arrive
    // with my own guidance in milestone 2 and collision avoidance in milestone 6.
    // A mission starts only with a route ready from the planner (R3.6).
    state def OperatingMode {
        attribute routeReady : ScalarValues::Boolean;   // RoutePlanning is in RouteReady
        entry; then Idle;

        state Idle;
        state Manual;
        state Autonomous {
            entry; then FollowingRoute;
            state FollowingRoute;
            state AvoidingCollision;
            transition give_way first FollowingRoute then AvoidingCollision;
            transition clear first AvoidingCollision then FollowingRoute;
        }
        state Stopped;   // thrust forced to zero

        transition take_control first Idle then Manual;
        transition start_mission first Idle if routeReady then Autonomous;
        transition stop_manual first Manual then Stopped;
        transition stop_autonomous first Autonomous then Stopped;
        transition reset first Stopped then Idle;
    }

    // ---------- Behaviour of the guidance along a route (milestone 2) ----------
    // A leg ends when the boat enters the acceptance circle around its end
    // waypoint, or crosses the line through that waypoint perpendicular to the
    // leg, so it never turns back for a waypoint it has already passed.
    state def RouteFollowing {
        entry; then OnLeg;

        state OnLeg;       // integral LOS on the current leg; integral reset at each new leg
        state Arrived;     // last waypoint reached: controller disabled, thrust zero

        transition next_leg first OnLeg then OnLeg;
        transition last_waypoint first OnLeg then Arrived;
    }

    // ---------- Behaviour of the route planner (milestone 3) ----------
    // A mission is only started with a route that meets the clearance
    // requirement; otherwise the planner reports that there is no route and
    // the boat stays where it is (R3.6).
    state def RoutePlanning {
        entry; then Waiting;

        state Waiting;     // no destination yet, or cancelled
        state Planning;    // A* on the chart grid, then simplification to waypoints
        state RouteReady;  // route published for the guidance
        state NoRoute;     // start or destination in forbidden water, or no clear path

        transition new_destination first Waiting then Planning;
        transition found first Planning then RouteReady;
        transition not_found first Planning then NoRoute;
        // replan and retry: the operator sends a new destination
        transition replan first RouteReady then Planning;
        transition retry first NoRoute then Planning;
        transition cancel first NoRoute then Waiting;
    }
}
