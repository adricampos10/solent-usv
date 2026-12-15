// Level 4 of 4 (Arcadia): physical architecture.
// What implements the logical components: hardware (in simulation, the VRX
// WAM-V in Gazebo) and ROS 2 software. Only decided components appear here;
// the rest are added milestone by milestone.
package PhysicalArchitecture {
    private import ISQ::*;
    private import SI::*;
    private import ScalarValues::*;
    private import LogicalArchitecture::*;

    // ---------- Physical interfaces ----------
    // Thrust command to one thruster, in newtons: up to about 2354 N ahead and
    // 1000 N astern (VRX sets the forward limit; astern is Gazebo's default).
    // In VRX: ROS 2 topic /wamv/thrusters/<side>/thrust (std_msgs/Float64).
    port def Thrust {
        out attribute thrust : ForceValue;
    }
    // Position fix (sensor_msgs/NavSatFix).
    port def Fix {
        out attribute latitude : Real;
        out attribute longitude : Real;
    }
    // Attitude and angular rate (sensor_msgs/Imu).
    port def Inertial {
        out attribute yawRate : AngularVelocityValue;
    }
    // Telemetry to shore; in simulation, foxglove_bridge on a WebSocket.
    port def Downlink {
        out attribute pose : Real[3];
    }

    // ---------- Hardware ----------
    part def Hull {
        attribute length : LengthValue;
        attribute mass : MassValue;
        attribute draft : LengthValue;
    }
    part def Thruster {
        port cmd : ~Thrust;
    }
    part def GnssReceiver {
        port fix : Fix;
    }
    part def Imu {
        port imu : Inertial;
    }
    part def RadioLink {
        port telemetry : ~Downlink;
    }

    // ---------- ROS 2 software ----------
    // No Nav2 and no third-party autopilot: I write the planner, guidance and
    // control nodes myself, in Python first (an optional later milestone ports
    // guidance and control to C++ and checks both give the same results).
    part def Ros2Node {
        attribute packageName : String;
        attribute executable : String;
        attribute implementation : String;
    }

    part def Computer {
        port leftThrust : Thrust;
        port rightThrust : Thrust;
        port fix : ~Fix;
        port imu : ~Inertial;
        port telemetry : Downlink;

        // Milestone 2: guidance, heading and speed control, and allocation, in
        // one node. It reads the pose in ENU from ROS and converts it to NED on
        // the way in, and sends thrust in newtons on the way out.
        part motionController : Ros2Node {
            attribute :>> implementation = "Python";
        }
        // Milestone 3: the chart model and the planner in one node. It reads the
        // EMODnet bathymetry tile, builds the planning grid, runs A* and
        // publishes the route for the motion controller, and the grid for
        // Lichtblick.
        part routePlanner : Ros2Node {
            attribute :>> implementation = "Python";
        }
        part rosGzBridge : Ros2Node;         // Gazebo <-> ROS 2 topics
        part foxgloveBridge : Ros2Node;      // telemetry to Lichtblick
    }

    // WAM-V: twin-hull USV with one fixed thruster per hull (differential thrust).
    part def PhysicalUSV {
        part hull : Hull {
            attribute :>> length = 4.9 [m];
            attribute :>> mass = 180.0 [kg];   // base link mass in the VRX model
            // The deepest point is the propellers, not the floats (0.213 m
            // radius): in VRX the propeller sits 0.509 m below the engine mount,
            // about 0.19 m below the base link (wamv_aft_thrusters.xacro and
            // engine.xacro). 0.5 m is a conservative figure for planning; a
            // monohull would change it.
            attribute :>> draft = 0.5 [m];
        }
        part leftThruster : Thruster;
        part rightThruster : Thruster;
        part gnss : GnssReceiver;
        part imu : Imu;
        part computer : Computer;
        part radio : RadioLink;

        connect computer.leftThrust to leftThruster.cmd;
        connect computer.rightThrust to rightThruster.cmd;
        connect gnss.fix to computer.fix;
        connect imu.imu to computer.imu;
        connect computer.telemetry to radio.telemetry;
    }

    part physicalUsv : PhysicalUSV;

    // ---------- Allocation of logical components (level 3 -> level 4) ----------
    // Localisation: in milestone 2 the ground-truth pose from Gazebo, through the
    // ROS-Gazebo bridge, so guidance and control are tested on their own; state
    // estimation from GNSS and IMU comes later. The chart model goes in the
    // route planner node while it is charted depth only (milestone 3); tide and
    // tidal stream may move it to a node of its own (milestones 4-5). Still to
    // decide: traffic picture and collision avoidance (milestone 6), mission
    // manager.
    allocate LogicalArchitecture::logicalUsv.localisation to physicalUsv.computer.rosGzBridge;
    allocate LogicalArchitecture::logicalUsv.controller to physicalUsv.computer.motionController;
    allocate LogicalArchitecture::logicalUsv.planner to physicalUsv.computer.routePlanner;
    allocate LogicalArchitecture::logicalUsv.chart to physicalUsv.computer.routePlanner;
}
