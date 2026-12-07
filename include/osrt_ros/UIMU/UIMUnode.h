#pragma once
#include "XmlRpcException.h"
#include "XmlRpcValue.h"
#include "geometry_msgs/TransformStamped.h"
#include "opensimrt_msgs/PosVelAccTimed.h"
#include "osrt_ros/UIMU/IMUCalibrator.h"
//#include "INIReader.h"
#include "InverseKinematics.h"
#include "SignalProcessing.h"
#include "osrt_ros/UIMU/UIMUInputDriver.h"
#include "OpenSimUtils.h"
#include "Settings.h"
#include "Visualization.h"
#include <Actuators/Schutte1993Muscle_Deprecated.h>
#include <Common/TimeSeriesTable.h>
#include <OpenSim/Common/CSVFileAdapter.h>
//#include <OpenSim/Common/STOFileAdapter.h>

#include "osrt_ros/parameters.h"
#include "ros/init.h"
#include "ros/message_traits.h"
#include "ros/node_handle.h"
#include "ros/publisher.h"
#include "ros/rate.h"
#include "ros/ros.h"
#include "ros/service_server.h"
#include "std_msgs/String.h"
#include "std_msgs/Float64.h"
#include "std_msgs/Int64.h"
#include "visualization_msgs/MarkerArray.h"
#include <interactive_markers/interactive_marker_server.h>
#include <interactive_markers/menu_handler.h>
#include "geometry_msgs/PoseStamped.h"
#include "opensimrt_msgs/Labels.h"
#include "opensimrt_msgs/SetModelPoseSrv.h"

#include <SimTKcommon/SmallMatrix.h>
#include <SimTKcommon/internal/Array.h>
#include <SimTKcommon/internal/BigMatrix.h>
#include <SimTKcommon/internal/Quaternion.h>
#include <SimTKcommon/internal/ReinitOnCopy.h>
#include <chrono>
#include <exception>
#include <string>
#include <unordered_map>
#include <vector>
#include "osrt_ros/UIMU/TfServer.h"
#include "Ros/include/common_node.h"
#include "std_srvs/Empty.h"
#include "tf/transform_datatypes.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#define BOOST_STACKTRACE_USE_ADDR2LINE
#include <boost/stacktrace.hpp>

#include <dynamic_reconfigure/server.h>
#include <osrt_ros/UIMUConfig.h>
#include <osrt_ros/headingConfig.h>
#include "osrt_ros/events.h"
#include "opensimrt_bridge/conversions/message_convs.h"
#include <memory>
#include "stupid_colors.h"
#include "osrt_ros/UIMU/pointGetters.h"
#include "osrt_ros/UIMU/pointCalibrator.h"
#include <mutex>
using namespace std;
using namespace OpenSim;
using namespace OpenSimRT;
;

class UIMUnode: Ros::CommonNode
{
	public:
		UIMUnode(): Ros::CommonNode(false), pointGetter(nullptr), ikfilter(nullptr) //if true debugs
											    //UIMUnode(): Ros::CommonNode()
	{}
		std::string imuDirectionAxis;
		std::string imuBaseBody;
		double xGroundRotDeg1 =0.0, yGroundRotDeg1 = 0.0, zGroundRotDeg1 = 0.0;
		std::vector<std::string> imuObservationOrder;
		double rate = 100.0;
		ros::Rate* r = nullptr;
		std::string modelFile;
		std::string loggerFileNameIK,loggerFileNameIMUs;
		std::string tf_frame_prefix;
		double sumDelayMS = 0, numFrames = 0;
		double previousTime = 0;
		double previousDt = 0;
		OpenSim::TimeSeriesTable imuLogger, imuCalibrationLogger, qRawLogger, qLogger, qDotLogger, qDDotLogger;
		// marker positions are Vec3, so this one is a different table type to all the
		// others. one label per MARKER here, not per component.
		OpenSim::TimeSeriesTable_<SimTK::Vec3> posLogger;

		ros::Publisher time_pub, time_ik_pub;
		// Draws what the SOLVER sees, which is not what vicon_rviz_markers draws.
		// Three namespaces on one topic so each can be toggled in rviz:
		//   model_markers    cyan, where the MODEL thinks its markers are, after calibration
		//   observed_markers orange, what actually reached the solver, post transform and occlusion
		//   residuals        red sticks between the two, plus a name label on the bad ones
		ros::Publisher model_marker_pub;
		double model_marker_radius = 0.012;
		double model_marker_label_threshold = 0.01; // metres, label anything worse than this
		ros::ServiceServer calibrationService, setPoseService, ikEnableService, ikDisableService;
		UIMUInputDriver *driver = nullptr;
		InverseKinematics * ik = nullptr;
		IMUCalibrator * clb = nullptr;
		PointCalibrator * pclb = nullptr;
		std::mutex ik_mtx;
		bool clb_is_ready =false;
		bool usePositionMarkers = false;
		bool useOrientationMarkers = true;
		bool visualiseIt= false;
		//ros::Publisher re_pub;
		//filter parameters
		double cutoffFreq = 0.0;
		int splineOrder = 3, memory = 0, delay = 0 ;
		int num_calib_samples;
		std::vector<ros::Publisher> plottable_outputs;
		//dynamic_reconfigure::Server<osrt_ros::UIMUConfig> server;
		//dynamic_reconfigure::Server<osrt_ros::UIMUConfig>::CallbackType f;
		std::unique_ptr<OpenSim::Model> model = nullptr;
		GetPoint* pointGetter = nullptr;
		OpenSimRT::LowPassSmoothFilter * ikfilter = nullptr;

		void get_params();
		void registerType(Object* muscleModel); //do I even need this?
		void reconfigure_callback(osrt_ros::UIMUConfig &config, uint32_t level);
		void reconfigure_heading_callback(osrt_ros::headingConfig &config, uint32_t level);
		vector<InverseKinematics::MarkerTask> markerTasks;
		vector<InverseKinematics::IMUTask> imuTasks;
		void define_tasks();
		void calibrate_ik();

		SimTK::RowVector fromVectorOfSimTKQuaternionsToARowVector(std::vector<SimTK::Quaternion> vv);
		void clearLogger(TimeSeriesTable &t); //TODO: move it somewhere nice. maybe make loggers a wrapper class
		void recordCalibrationPose();
		bool ikEnableSrv(std_srvs::Empty::Request &req, std_srvs::Empty::Response &res);
		bool ikDisableSrv(std_srvs::Empty::Request &req, std_srvs::Empty::Response &res);
		bool calibrationSrv(std_srvs::Empty::Request &req, std_srvs::Empty::Response &res);
		// Puts the model into a pose we were told about, instead of one we solved
		// for. Needed whenever the subject's pose at calibration time is known from
		// the outside -- a robot's encoders, say -- rather than assumed to be the
		// model's default.
		bool setModelPoseSrv(opensimrt_msgs::SetModelPoseSrv::Request &req,
				opensimrt_msgs::SetModelPoseSrv::Response &res);
		// coordinate name -> index into the State's q. Built once, after the model
		// is loaded, because getCoordinateNamesInMultibodyTreeOrder is not free.
		std::unordered_map<std::string, int> coordinateIndex;
		void buildCoordinateIndex();
		void onInit();

		double last_time = -1.1;
		void run();

		void publishModelMarkers(const ros::Time& stamp, const TransObs& observations);

		// Manual base-pose handle: a 6-dof rviz handle on one joint (the table, by
		// default) so the recorded pose can be corrected BY HAND while IK is off.
		// calibrate() zeroes the marker residual by construction, so the residual can
		// never tell you the pose was wrong -- your eyes and this handle can. The
		// solve is convention-free (finite differences on the model's own
		// getTransformInGround) and it reports the part of your drag the joint could
		// not represent, which for a joint with hard-zero rotation axes is the tilt.
		std::unique_ptr<interactive_markers::InteractiveMarkerServer> pose_handle_server;
		std::unique_ptr<interactive_markers::MenuHandler> pose_handle_menu;
		visualization_msgs::InteractiveMarker pose_handle_marker;
		interactive_markers::MenuHandler::EntryHandle pose_handle_menu_snap = 0;
		interactive_markers::MenuHandler::EntryHandle pose_handle_menu_dump = 0;
		std::string pose_handle_joint = "ground_table";
		std::string pose_handle_frame;
		double pose_handle_scale = 0.35;
		bool pose_handle_on = true;
		void setupPoseHandle();
		void refreshPoseHandle();
		void dumpPoseHandleYaml();
		void poseHandleFeedback(const visualization_msgs::InteractiveMarkerFeedbackConstPtr& fb);
		bool movePoseHandleJoint(const SimTK::Transform& X_G_C_req,
				SimTK::Transform& X_G_C_achieved, std::string& report);
		void resetIK();
		SimTK::State actualModelState; // we have the state belonging to the UIMU node now

		bool ik_enabled= false;
};



