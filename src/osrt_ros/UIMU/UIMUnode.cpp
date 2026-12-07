#include "osrt_ros/UIMU/UIMUnode.h"
#include <cmath>
#include <algorithm>
#include <sstream>



void UIMUnode::get_params()
{
	ros::NodeHandle nh("~");
	nh.param<std::string>("tf_frame_prefix",tf_frame_prefix,"not_set");
	// imu calibration settings

	nh.param<std::string>("imu_direction_axis", imuDirectionAxis, "");

	nh.param<std::string>("imu_base_body", imuBaseBody, "");

	nh.param<double>("imu_ground_rotation_x", xGroundRotDeg1, 0.0);
	nh.param<double>("imu_ground_rotation_y", yGroundRotDeg1, 0.0);
	nh.param<double>("imu_ground_rotation_z", zGroundRotDeg1, 0.0);

	nh.param<bool>("use_position_markers", usePositionMarkers, false);
	nh.param<bool>("use_orientation_markers", useOrientationMarkers, true);


	nh.getParam("imu_observation_order", imuObservationOrder);
	if (imuObservationOrder.size() == 0 && useOrientationMarkers) 
	{
		ROS_FATAL("IMU observation order not defined!");
		throw(std::invalid_argument("imuObservationOrder not defined."));
	}
	else
	{
		for(const auto& a:imuObservationOrder) ROS_INFO_STREAM(a);
	}

	ROS_INFO_STREAM("Adding tf_frame_prefix [" << tf_frame_prefix<< "] to tfs to be read.");


	// driver send rate
	nh.param<double>("rate", rate, 0.0);
	r = new ros::Rate(rate);
	nh.param<bool>("visualise", visualiseIt, true);
	// subject data
	nh.param<std::string>("model_file", modelFile, "");
	ROS_INFO_STREAM("Using modelFile:" << modelFile);
	nh.param<std::string>("logger_filename_ik", loggerFileNameIK, "test_ik");
	nh.param<std::string>("logger_filename_imus", loggerFileNameIMUs, "test_imus");

	nh.param<int>("calib_samples", num_calib_samples, 10);

	if (!usePositionMarkers && !useOrientationMarkers)
		ROS_FATAL("You need at least one form of input marker to compute IK!!!");


	nh.param<bool>("filter_output",publish_filtered, true);
	nh.param<double>("cutoff_freq", cutoffFreq, 0.0);
	nh.param<int>("memory", memory, 0);
	nh.param<int>("spline_order", splineOrder, 0);
	nh.param<int>("delay", delay, 0);

	if( usePositionMarkers)
	{
		std::string getter_type;
		nh.param<std::string>("point_getter_type",getter_type,"");

		ROS_INFO_STREAM("Using position Markers![" << getter_type <<"]");
		//needs a param to get if it is the TF input or a marker input

		if (getter_type == "tf")
			pointGetter = new GetPointFromSomeTF;
		if (getter_type == "marker")
			pointGetter = new GetPointFromMarkers;
		if (getter_type != "marker" && getter_type != "tf")
			throw(std::invalid_argument("invalid positional getter type."));

	}

	ROS_DEBUG_STREAM("Finished getting params.");


}
void UIMUnode::registerType(Object* muscleModel) //do I even need this?
{

	Object::registerType(*muscleModel);

}
void UIMUnode::reconfigure_callback(osrt_ros::UIMUConfig &config, uint32_t level){

	std::unique_lock<std::mutex> lock(ik_mtx, std::try_to_lock);
	if (!lock.owns_lock()) { ROS_WARN("busy calibrating, or doing something else that takes a long time, ignored"); return; }


	ROS_INFO("IMU Ground Orientation reconfigure request %s, (%f, %f, %f)", config.imu_direction_axis_param.c_str(), config.imu_ground_rotation_x, config.imu_ground_rotation_y,config.imu_ground_rotation_z);

	if (clb_is_ready)
	{
		imuDirectionAxis = config.imu_direction_axis_param;
		xGroundRotDeg1 = config.imu_ground_rotation_x;
		yGroundRotDeg1 = config.imu_ground_rotation_y;
		zGroundRotDeg1 = config.imu_ground_rotation_z;
		ROS_WARN_STREAM("imu_ground_rotation_x/y/z are NO LONGER USED: the nominal R_GoGi1 "
				"comes exclusively from the imu_ref_ori TF, change that TF instead. "
				"imu_direction_axis DOES still matter: it supplies the heading DOF, which "
				"is not recoverable from the static pose and is folded into R_GoGi1.");
		calibrate_ik();
	}
	else
		ROS_WARN("IMU Ground Orientation reconfigure request warning: calibrator not yet defined.");

}
void UIMUnode::reconfigure_heading_callback(osrt_ros::headingConfig &config, uint32_t level){

	std::unique_lock<std::mutex> lock(ik_mtx, std::try_to_lock);
	if (!lock.owns_lock()) { ROS_WARN("busy calibrating, or doing something else that takes a long time, ignored"); return; }


	ROS_INFO("Heading Reconfigure request base IMU heading angle: %f", config.base_imu_heading);

	if (clb_is_ready)
	{
		clb->baseHeadingAngle = config.base_imu_heading;
		//I need to change the things that are related to the heading here!
		calibrate_ik();

	}
	else
		ROS_WARN("Heading Reconfigure request warning: calibrator not yet defined.");

}
void UIMUnode::define_tasks()
{

	ROS_YE("DEFINING TASKS!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!1");
	// marker tasks
	if (usePositionMarkers) //not sure what this does, some interface for VICON .trc files. we are not using it here.
	{
		ROS_DEBUG_STREAM("Setting up markerTasks");
		vector<string> markerObservationOrder;
		for (auto some_marker_name:pointGetter->markerNames)
			ROS_YE("AR positional marker name: "<<some_marker_name);

		InverseKinematics::createMarkerTasksFromMarkerNames(* model, pointGetter->markerNames, markerTasks,
				markerObservationOrder);
	}

	// imu tasks
	if (useOrientationMarkers)
	{
		ROS_DEBUG_STREAM("Setting up imuTasks");
		InverseKinematics::createIMUTasksFromObservationOrder(
				*model, imuObservationOrder, imuTasks);
	}

	ROS_DEBUG_STREAM("Starting driver");
	{
		string imuObservationOrderStr;
		for(auto a:imuObservationOrder)
		{
			imuObservationOrderStr +=a+", ";
		}
		ROS_INFO_STREAM("Using imu observation order: " << imuObservationOrderStr);
	}
}
void UIMUnode::calibrate_ik()
{
	chrono::high_resolution_clock::time_point t1=chrono::high_resolution_clock::now() ;

	if (useOrientationMarkers)
	{
		// Ground-to-ground rotation: maps the IMU/VIO global reference frame Gi
		// into OpenSim's ground Go. tf2's lookupTransform(target, source) returns
		// R_target_source, so looking up (imu_ref_ori <- opensim_frame) gives
		// R_GiGo; we want R_GoGi, hence the inversion.
		//
		// This is the single place the heading correction belongs: it is just a yaw
		// premultiplied here, see below.
		clb->R_GoGi1 = ~clb->setGroundOrientationFromTF("imu_ref_ori");

		clb->sameHeader.stamp = ros::Time::now();
		clb->publishTransform("R_GoGi1_nominal", SimTK::Transform(clb->R_GoGi1, SimTK::Vec3{1.1,1,-1}), clb->sameHeader);
		ROS_INFO_STREAM("R_GoGi1 nominal (device convention only, from the imu_ref_ori TF):\n" << clb->R_GoGi1);

		// The heading is NOT recoverable from the static pose. Counting it: each
		// sensor contributes 3 equations (R_GoB_i * R_BS_i == R_GoGi * q0_i) and 3
		// unknowns (its own R_BS_i), so N sensors give 3N equations for 3N+1
		// unknowns -- the extra one being the yaw of R_GoGi. Under-determined by
		// exactly one, always, no matter how many sensors you add. The missing DOF
		// therefore HAS to come from outside, and `imu_direction_axis` is that
		// external input: it asserts which principal axis of the base sensor points
		// along the subject's anterior direction.
		clb->computeHeadingRotation(imuBaseBody, imuDirectionAxis, actualModelState);

		// Fold the per-session yaw into the ground rotation, ONCE, before calibrating.
		//
		// This ordering is load-bearing. R_GoGi1 is what calibrateIMUTasks() solves
		// R_BS against AND what transform() applies to every runtime sample, so
		// folding here is what keeps the two sides consistent by construction. Do
		// NOT be tempted to move the heading into the imu_ref_ori TF instead: that
		// TF encodes the orientation provider's fixed frame convention (z-forward,
		// y-down for a camera) and is authored once, whereas the heading depends on
		// where the operator physically strapped the base sensor THIS session.
		// Different lifetimes; they cannot share a home.
		clb->R_GoGi1 = clb->R_heading * clb->R_GoGi1;

		clb->publishTransform("R_GoGi1", SimTK::Transform(clb->R_GoGi1, SimTK::Vec3{1.1,1,-1.2}), clb->sameHeader);
		ROS_INFO_STREAM("R_GoGi1 effective (device convention * heading):\n" << clb->R_GoGi1);

		clb->calibrateIMUTasks(imuTasks);
	}

	if (usePositionMarkers)
	{
		// here we need to consume mt, calculate the position it should be, vs what it is, and then update the model 
		ROS_YE("positional markers calibration is a wip,,, is it even running?");

		// we want to calibrate IK in the position in which it is in right now, but for the 
		// positional markers, this maybe messes up the model. Anyway, doing it like this
		SimTK::Vector savedQ = actualModelState.getQ();
		// (magnitude in mm, marker name), summarised after the loop
		std::vector<std::pair<double, std::string>> moves;

		//model.set() = pclb->model;
		// i used a make_unique, i think, so it should work by default

		// If it could not average, mt is empty or stale and reading it is how the
		// node died before. Keep the model markers where they are and carry on; a
		// wrong calibration is worse than none.
		if (!pclb->computeAvgStaticPose())
		{
			ROS_ERROR("skipping positional marker calibration, model markers left at their authored positions");
		}
		else
			for (size_t i = 0; i < pclb->mt.size(); ++i) 
			{
				SimTK::Vec3 p_G = pclb->mt[i];
				std::string markername = pointGetter->markerNames[i];
				// NaN means that marker had zero valid observations in the whole
				// calibration window. Keep whatever the .osim authored for it: a
				// measured location is better than one invented from no data.
				if (std::isnan(p_G[0]) || std::isnan(p_G[1]) || std::isnan(p_G[2]))
				{
					ROS_ERROR_STREAM("marker " << markername << " was never seen during "
							"calibration, KEEPING its authored location instead of "
							"overwriting it. Check that vicon is labelling it.");
					continue;
				}
				ROS_INFO_STREAM("marker"<< markername <<" pos we measured: " << p_G);
				OpenSim::Marker& opensimMarker = model->updMarkerSet().get(markername); 
				ROS_INFO_STREAM("marker"<< markername <<" pos it had before: " << opensimMarker.get_location());
				//magically sets the marker is this enough?
				auto p_F = model->getGround().findStationLocationInAnotherFrame(actualModelState, p_G, opensimMarker.getParentFrame());

				ROS_INFO_STREAM("marker"<< markername <<" pos it will have now: " << p_F);

				// HOW FAR calibrate is about to move this marker IS the pose error at
				// that link, converted into marker space. If the model were already in
				// the right pose, this would be vicon noise, a few tenths of a mm.
				// Anything bigger is pose error being silently laundered into the
				// marker set, and NO residual can see it afterwards, because calibrate
				// makes the residual zero by construction. This number is the only
				// non-circular check there is at calibration time.
				const double moved_mm = (p_F - opensimMarker.get_location()).norm() * 1000.0;
				moves.emplace_back(moved_mm, markername);
				if (moved_mm > 2.0)
					ROS_WARN_STREAM("CALIBRATE is moving marker " << markername << " by "
							<< moved_mm << " mm. That is pose error, not marker error.");

				opensimMarker.set_location(p_F);
			}
		if (!moves.empty())
		{
			std::sort(moves.begin(), moves.end(),
					[](const std::pair<double,std::string>& a,
					   const std::pair<double,std::string>& b){ return a.first > b.first; });
			double sum = 0.0;
			for (const auto& m : moves) sum += m.first;
			std::string worst;
			for (size_t i = 0; i < moves.size() && i < 5; ++i)
				worst += " " + moves[i].second + "=" + std::to_string((int)(moves[i].first+0.5)) + "mm";
			ROS_WARN_STREAM("CALIBRATE POSE ERROR REPORT: " << moves.size() << " markers moved, mean "
					<< (sum/moves.size()) << " mm, worst" << worst
					<< ". Sub-mm means the pose was right. Centimetres means you just "
					"baked a wrong pose into the marker set.");
		}
		ROS_YE("positional markers calibration is wip,,, we sorta finished bro!");

		//laut claude we only need to reset the model here (this was checked and seems to be fine), so:
		actualModelState = model->initSystem();           // fresh default state
		actualModelState.updQ() = savedQ;                 // put it back
		model->realizePosition(actualModelState);
	}

	resetIK(); 

	//TODO: publish correct ROS topics
	ROS_INFO_STREAM("Done with calibrate_ik");
	chrono::high_resolution_clock::time_point t2=chrono::high_resolution_clock::now() ;

	ROS_YE(bar << "calibrate_ik call duration in ms:"<<magenta<<chrono::duration_cast<chrono::milliseconds>(t2-t1).count()<<bar <<reset);
}

void UIMUnode::publishModelMarkers(const ros::Time& stamp, const TransObs& observations)
{
	if (!usePositionMarkers || pointGetter == nullptr || model == nullptr) return;
	// Nothing is looking, so do not pay for it. rviz subscribing is the on switch.
	if (model_marker_pub.getNumSubscribers() == 0) return;

	const auto& names = pointGetter->markerNames;
	// The point getter transforms every observation INTO world_tf_reference and the
	// solver compares them against model ground positions without transforming again,
	// so ground and world_tf_reference are the same frame by construction. Drawing in
	// anything else here would be inventing a transform the IK never applies.
	const std::string frame = pointGetter->world_tf_reference;

	std::vector<SimTK::Vec3> modelPos;
	modelPos.reserve(names.size());
	{
		// calibrate_ik() rewrites marker locations and reinitialises the state under
		// this same lock, so read the model under it too.
		std::lock_guard<std::mutex> lock(ik_mtx);
		model->realizePosition(actualModelState);
		for (const auto& name : names)
		{
			const int ix = model->getMarkerSet().getIndex(name);
			if (ix < 0)
			{
				ROS_WARN_THROTTLE(10, "marker [%s] is in the marker list but not in the "
						"model, not drawing it", name.c_str());
				modelPos.push_back(SimTK::Vec3(SimTK::NaN));
				continue;
			}
			modelPos.push_back(model->getMarkerSet().get(ix).getLocationInGround(actualModelState));
		}
	}

	visualization_msgs::MarkerArray array;

	// Clear first, so a marker that stops being drawn (renamed, or its label dropping
	// back under the threshold) actually disappears instead of being left behind.
	visualization_msgs::Marker clear_all;
	clear_all.header.stamp = stamp;
	clear_all.header.frame_id = frame;
	clear_all.action = visualization_msgs::Marker::DELETEALL;
	array.markers.push_back(clear_all);

	visualization_msgs::Marker spheres;
	spheres.header.stamp = stamp;
	spheres.header.frame_id = frame;
	spheres.ns = "model_markers";
	spheres.id = 0;
	spheres.type = visualization_msgs::Marker::SPHERE_LIST;
	spheres.action = visualization_msgs::Marker::ADD;
	spheres.pose.orientation.w = 1.0;
	spheres.scale.x = spheres.scale.y = spheres.scale.z = 2.0 * model_marker_radius;
	spheres.color.r = 0.0; spheres.color.g = 0.95; spheres.color.b = 1.0; spheres.color.a = 0.9;

	visualization_msgs::Marker seen = spheres;
	seen.ns = "observed_markers";
	seen.id = 1;
	seen.scale.x = seen.scale.y = seen.scale.z = 1.3 * model_marker_radius;
	seen.color.r = 1.0; seen.color.g = 0.55; seen.color.b = 0.0; seen.color.a = 0.9;

	visualization_msgs::Marker lines;
	lines.header = spheres.header;
	lines.ns = "residuals";
	lines.id = 2;
	lines.type = visualization_msgs::Marker::LINE_LIST;
	lines.action = visualization_msgs::Marker::ADD;
	lines.pose.orientation.w = 1.0;
	lines.scale.x = 0.002;
	lines.color.r = 1.0; lines.color.g = 0.1; lines.color.b = 0.1; lines.color.a = 1.0;

	const bool have_obs = (observations.first.size() == names.size() &&
			observations.second.size() == names.size());
	if (!have_obs && !observations.first.empty())
		ROS_WARN_THROTTLE(10, "observation array is %u long but there are %u marker names, "
				"drawing the model markers only",
				(unsigned)observations.first.size(), (unsigned)names.size());

	int label_id = 100;
	for (size_t i = 0; i < names.size(); ++i)
	{
		const SimTK::Vec3& m = modelPos[i];
		if (std::isnan(m[0])) continue;

		geometry_msgs::Point pm;
		pm.x = m[0]; pm.y = m[1]; pm.z = m[2];
		spheres.points.push_back(pm);

		if (!have_obs) continue;
		// NaN accuracy is the point getter's way of saying occluded or never labelled.
		if (std::isnan(observations.second[i])) continue;
		const SimTK::Vec3& o = observations.first[i];
		if (std::isnan(o[0]) || std::isnan(o[1]) || std::isnan(o[2])) continue;

		geometry_msgs::Point po;
		po.x = o[0]; po.y = o[1]; po.z = o[2];
		seen.points.push_back(po);
		lines.points.push_back(pm);
		lines.points.push_back(po);

		const double residual = (m - o).norm();
		if (residual > model_marker_label_threshold)
		{
			visualization_msgs::Marker label;
			label.header = spheres.header;
			label.ns = "residuals";
			label.id = label_id++;
			label.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
			label.action = visualization_msgs::Marker::ADD;
			label.pose.orientation.w = 1.0;
			// halfway along the stick, so the text sits on the error it describes
			label.pose.position.x = 0.5 * (m[0] + o[0]);
			label.pose.position.y = 0.5 * (m[1] + o[1]);
			label.pose.position.z = 0.5 * (m[2] + o[2]);
			label.scale.z = 0.02;
			label.color.r = 1.0; label.color.g = 0.9; label.color.b = 0.3; label.color.a = 1.0;
			char buf[128];
			snprintf(buf, sizeof(buf), "%s %.0fmm", names[i].c_str(), residual * 1000.0);
			label.text = buf;
			array.markers.push_back(label);
		}
	}

	array.markers.push_back(spheres);
	if (!seen.points.empty())  array.markers.push_back(seen);
	if (!lines.points.empty()) array.markers.push_back(lines);
	model_marker_pub.publish(array);
}

// ---------------------------------------------------------------------------
// Manual base-pose handle
// ---------------------------------------------------------------------------
//
// WHY THIS EXISTS. After `pose it` the model holds the pose we RECORDED, so the
// arm ought to be sitting inside its own mesh. It is not. The base geometry is
// slightly wrong -- the table rolls on casters, the standoffs are 15 mm of
// unknown surface, nobody has measured where the floor is -- and `calibrate`
// cannot tell you any of that, because it moves the model markers ONTO the
// observations and drives the residual to zero whatever the pose was. So the
// only way to judge the pose is to look at it, and the only way to look at it
// usefully is to be able to move it by hand.
//
// IT NEVER GUESSES THE JOINT'S CONVENTION. To find the coordinates that put the
// child frame where you dragged it, it asks the model what the child frame does
// when each coordinate moves (finite differences on getTransformInGround) and
// takes a damped least-squares step. That is true for ANY joint and it picks up
// new coordinates for free: add table_pitch to the .osim and the handle starts
// using it with no code change here.
//
// IT ALSO TELLS YOU WHAT IT COULD NOT DO. The leftover between what you asked
// for and what the joint can represent is reported on every drag. For
// ground_table as authored today that leftover is ALL OF THE TILT, because
// rotation2 and rotation3 of its SpatialTransform are hard zeros with no
// coordinate attached: the model's table physically cannot lean. Dragging the
// handle is how you find that out in one second instead of in a week.
void UIMUnode::setupPoseHandle()
{
	ros::NodeHandle pnh("~");
	pnh.param<bool>("pose_handle", pose_handle_on, true);
	pnh.param<std::string>("pose_handle_joint", pose_handle_joint, "ground_table");
	pnh.param<double>("pose_handle_scale", pose_handle_scale, 0.35);
	pnh.param<std::string>("pose_handle_frame", pose_handle_frame, "");

	if (!pose_handle_on)
	{
		ROS_INFO_STREAM("pose handle disabled by ~pose_handle");
		return;
	}
	if (model == nullptr)
	{
		ROS_ERROR_STREAM("no model, no pose handle");
		return;
	}
	// Same frame the model markers are drawn in, for the same reason: the point
	// getter transforms observations INTO world_tf_reference and the solver
	// compares them to model ground positions without transforming again, so
	// ground and world_tf_reference are one frame by construction.
	if (pose_handle_frame.empty())
	{
		if (pointGetter != nullptr)
			pose_handle_frame = pointGetter->world_tf_reference;
		else
		{
			ROS_WARN_STREAM("no point getter and no ~pose_handle_frame set, so there is no "
					"frame to draw the pose handle in. Set ~pose_handle_frame if you "
					"want one on this node.");
			return;
		}
	}
	if (model->getJointSet().getIndex(pose_handle_joint) < 0)
	{
		ROS_ERROR_STREAM("~pose_handle_joint is [" << pose_handle_joint << "] but the model has "
				"no such joint, not creating a pose handle");
		return;
	}

	pose_handle_server.reset(new interactive_markers::InteractiveMarkerServer(
				pnh.resolveName("pose_handle"), "", false));
	pose_handle_menu.reset(new interactive_markers::MenuHandler());
	pose_handle_menu_snap = pose_handle_menu->insert("snap handle back onto the model",
			boost::bind(&UIMUnode::poseHandleFeedback, this, _1));
	pose_handle_menu_dump = pose_handle_menu->insert("print coordinates (yaml) to the log",
			boost::bind(&UIMUnode::poseHandleFeedback, this, _1));

	visualization_msgs::InteractiveMarker im;
	im.header.frame_id = pose_handle_frame;
	im.name = "base_pose";
	im.description = pose_handle_joint + " -- drag me with IK OFF";
	im.scale = pose_handle_scale;

	// A translucent ball so there is always something to grab and right-click.
	visualization_msgs::Marker ball;
	ball.type = visualization_msgs::Marker::SPHERE;
	ball.scale.x = ball.scale.y = ball.scale.z = pose_handle_scale * 0.25;
	ball.color.r = 1.0; ball.color.g = 0.85; ball.color.b = 0.15; ball.color.a = 0.55;

	visualization_msgs::InteractiveMarkerControl ballc;
	ballc.always_visible = true;
	ballc.interaction_mode = visualization_msgs::InteractiveMarkerControl::MENU;
	ballc.name = "menu";
	ballc.markers.push_back(ball);
	im.controls.push_back(ballc);

	// All SIX handles, even though ground_table only owns four coordinates. You
	// have to be able to ASK for the tilt in order to be told it does not exist.
	//
	// rviz reads a control's axis as its LOCAL X after applying this quaternion,
	// so (w,x)=(1,1) is the x axis, (w,y)=(1,1) rotates x onto -z and gives the z
	// axis, (w,z)=(1,1) gives the y axis. That is why the table below looks
	// shuffled; it is not.
	const double s = 0.7071067811865476;
	struct { double qx, qy, qz; const char* n; } axes[3] = {
		{ s, 0.0, 0.0, "x" },
		{ 0.0, 0.0, s, "y" },
		{ 0.0, s, 0.0, "z" } };
	for (int i = 0; i < 3; i++)
	{
		visualization_msgs::InteractiveMarkerControl c;
		c.orientation.w = s;
		c.orientation.x = axes[i].qx;
		c.orientation.y = axes[i].qy;
		c.orientation.z = axes[i].qz;
		c.name = std::string("rotate_") + axes[i].n;
		c.interaction_mode = visualization_msgs::InteractiveMarkerControl::ROTATE_AXIS;
		im.controls.push_back(c);
		c.name = std::string("move_") + axes[i].n;
		c.interaction_mode = visualization_msgs::InteractiveMarkerControl::MOVE_AXIS;
		im.controls.push_back(c);
	}

	pose_handle_marker = im;
	pose_handle_server->insert(im, boost::bind(&UIMUnode::poseHandleFeedback, this, _1));
	pose_handle_menu->apply(*pose_handle_server, im.name);
	refreshPoseHandle();
	ROS_INFO_STREAM(cyan << "pose handle up on " << pnh.resolveName("pose_handle")
			<< " for joint [" << pose_handle_joint << "] in frame ["
			<< pose_handle_frame << "]" << reset);
}

// Put the handle exactly where the model is. Called at startup and after every
// drag, so the handle can never drift away from the thing it is supposed to be
// pointing at -- if the joint could only follow half your drag, the handle
// springs back to the half it managed, and the gap you can see IS the missing
// degree of freedom.
void UIMUnode::refreshPoseHandle()
{
	if (!pose_handle_server || model == nullptr) return;

	geometry_msgs::Pose p;
	{
		std::lock_guard<std::mutex> lock(ik_mtx);
		const int jx = model->getJointSet().getIndex(pose_handle_joint);
		if (jx < 0) return;
		model->realizePosition(actualModelState);
		const SimTK::Transform X =
			model->getJointSet().get(jx).getChildFrame().getTransformInGround(actualModelState);
		const SimTK::Quaternion q = X.R().convertRotationToQuaternion();
		p.position.x = X.p()[0];
		p.position.y = X.p()[1];
		p.position.z = X.p()[2];
		p.orientation.w = q[0];
		p.orientation.x = q[1];
		p.orientation.y = q[2];
		p.orientation.z = q[3];
	}
	pose_handle_server->setPose(pose_handle_marker.name, p);
	pose_handle_server->applyChanges();
}

void UIMUnode::dumpPoseHandleYaml()
{
	if (model == nullptr) return;
	std::ostringstream os;
	os << "\n# pose handle, joint [" << pose_handle_joint << "], paste where you keep poses:\n";
	std::lock_guard<std::mutex> lock(ik_mtx);
	const SimTK::Vector q = actualModelState.getQ();
	// Every coordinate, not just the joint's: once you have moved the base by hand
	// the whole q vector is the thing worth keeping, and a partial dump is how you
	// end up reproducing three quarters of a pose.
	for (const auto& kv : coordinateIndex)
		os << "  " << kv.first << ": " << q[kv.second] << "\n";
	ROS_WARN_STREAM(os.str());
}

void UIMUnode::poseHandleFeedback(const visualization_msgs::InteractiveMarkerFeedbackConstPtr& fb)
{
	typedef visualization_msgs::InteractiveMarkerFeedback FB;

	if (fb->event_type == FB::MENU_SELECT)
	{
		if (fb->menu_entry_id == pose_handle_menu_snap)
		{
			refreshPoseHandle();
			ROS_INFO_STREAM("pose handle snapped back onto the model");
		}
		else if (fb->menu_entry_id == pose_handle_menu_dump)
			dumpPoseHandleYaml();
		return;
	}

	// Solve on mouse-up only. Solving on every POSE_UPDATE fights the drag and
	// makes the handle feel like it is made of jelly.
	if (fb->event_type != FB::MOUSE_UP) return;

	if (ik_enabled)
		ROS_WARN_STREAM("IK IS ENABLED, so the solver overwrites whatever you set here on "
				"the very next frame. Call ~/ik_disable first, then pose, then drag.");

	// rviz normally echoes the frame the marker was inserted in. If it did not, the
	// pose means something else and applying it would move the robot for no reason.
	if (fb->header.frame_id != pose_handle_frame)
	{
		ROS_ERROR_STREAM("pose handle feedback arrived in frame [" << fb->header.frame_id
				<< "] but the handle lives in [" << pose_handle_frame
				<< "]. Refusing to guess a transform; nothing moved.");
		refreshPoseHandle();
		return;
	}

	const SimTK::Transform X_req(
			SimTK::Rotation(SimTK::Quaternion(fb->pose.orientation.w, fb->pose.orientation.x,
					fb->pose.orientation.y, fb->pose.orientation.z)),
			SimTK::Vec3(fb->pose.position.x, fb->pose.position.y, fb->pose.position.z));

	SimTK::Transform X_got;
	std::string report;
	if (!movePoseHandleJoint(X_req, X_got, report))
	{
		ROS_ERROR_STREAM("pose handle: " << report);
		refreshPoseHandle();
		return;
	}
	ROS_WARN_STREAM("POSE HANDLE: " << report);
	refreshPoseHandle();
}

// Solve for the coordinates of pose_handle_joint that place its child frame at
// X_G_C_req. Takes ik_mtx; do not call it holding the lock.
bool UIMUnode::movePoseHandleJoint(const SimTK::Transform& X_G_C_req,
		SimTK::Transform& X_G_C_achieved, std::string& report)
{
	std::lock_guard<std::mutex> lock(ik_mtx);

	const int jx = model->getJointSet().getIndex(pose_handle_joint);
	if (jx < 0) { report = "no joint named [" + pose_handle_joint + "]"; return false; }
	const OpenSim::Joint& joint = model->getJointSet().get(jx);
	const OpenSim::PhysicalFrame& childF = joint.getChildFrame();

	std::vector<int> qix;
	std::vector<const OpenSim::Coordinate*> coords;
	for (int i = 0; i < joint.numCoordinates(); i++)
	{
		const OpenSim::Coordinate& c = joint.get_coordinates(i);
		if (c.get_locked()) continue;   // locked on purpose, leave it where it is
		auto it = coordinateIndex.find(c.getName());
		if (it == coordinateIndex.end())
		{
			report = "coordinate [" + c.getName() + "] is not in the q index (quaternion joint?)";
			return false;
		}
		coords.push_back(&c);
		qix.push_back(it->second);
	}
	const int n = (int)qix.size();
	if (n == 0) { report = "joint [" + pose_handle_joint + "] has no free coordinates"; return false; }
	if (n > 6)  { report = "joint [" + pose_handle_joint + "] has more than 6 coordinates"; return false; }

	SimTK::Vector q = actualModelState.getQ();

	auto placeAndRealize = [&](const SimTK::Vector& qq) -> SimTK::Transform {
		actualModelState.updQ() = qq;
		model->realizePosition(actualModelState);
		return childF.getTransformInGround(actualModelState);
	};
	// The 6-vector we are driving to zero: translation error, then the rotation
	// vector of the orientation error. Both in ground, both small near the answer,
	// which is what makes the linearisation legitimate.
	auto errorOf = [&](const SimTK::Transform& X) -> SimTK::Vec6 {
		SimTK::Vec6 e;
		const SimTK::Vec3 dp = X_G_C_req.p() - X.p();
		const SimTK::Rotation R_err = X_G_C_req.R() * ~X.R();
		const SimTK::Vec4 aa = R_err.convertRotationToAngleAxis();
		const SimTK::Vec3 dr = SimTK::Vec3(aa[1], aa[2], aa[3]) * aa[0];
		for (int i = 0; i < 3; i++) { e[i] = dp[i]; e[3 + i] = dr[i]; }
		return e;
	};

	SimTK::Transform X = placeAndRealize(q);
	SimTK::Vec6 e = errorOf(X);
	const double h = 1e-5;

	for (int iter = 0; iter < 16; iter++)
	{
		// Jacobian of the POSE with respect to each coordinate. error(q+h) =
		// target - pose(q+h) = e - dpose/dq * h, hence the (e - e_h)/h below.
		SimTK::Vec6 J[6];
		for (int j = 0; j < n; j++)
		{
			SimTK::Vector qh = q;
			qh[qix[j]] += h;
			const SimTK::Vec6 eh = errorOf(placeAndRealize(qh));
			for (int i = 0; i < 6; i++) J[j][i] = (e[i] - eh[i]) / h;
		}
		placeAndRealize(q);

		double A[6][7];
		for (int r = 0; r < n; r++)
		{
			for (int c = 0; c < n; c++)
			{
				double acc = 0.0;
				for (int i = 0; i < 6; i++) acc += J[r][i] * J[c][i];
				A[r][c] = acc;
			}
			double acc = 0.0;
			for (int i = 0; i < 6; i++) acc += J[r][i] * e[i];
			A[r][n] = acc;
		}
		// Levenberg damping. A task direction the joint cannot move in (the tilt of
		// a four-dof table) then simply does not move, instead of the solve blowing
		// up trying to reach it. Not moving is the honest answer.
		for (int r = 0; r < n; r++) A[r][r] += 1e-12 + 1e-6 * A[r][r];

		// Gauss-Jordan with partial pivoting. n is at most 6; a hand-rolled solve
		// is less risk here than pulling in another linear algebra dependency.
		bool ok = true;
		for (int c = 0; c < n; c++)
		{
			int piv = c;
			for (int r = c + 1; r < n; r++)
				if (std::fabs(A[r][c]) > std::fabs(A[piv][c])) piv = r;
			if (std::fabs(A[piv][c]) < 1e-18) { ok = false; break; }
			if (piv != c) for (int k = c; k <= n; k++) std::swap(A[c][k], A[piv][k]);
			const double d = A[c][c];
			for (int k = c; k <= n; k++) A[c][k] /= d;
			for (int r = 0; r < n; r++)
			{
				if (r == c) continue;
				const double f = A[r][c];
				if (f == 0.0) continue;
				for (int k = c; k <= n; k++) A[r][k] -= f * A[c][k];
			}
		}
		if (!ok) break;

		// Trust region: a drag can ask for something far away and the linearisation
		// is only local. Cap the step rather than overshoot and oscillate.
		double worst = 0.0;
		for (int r = 0; r < n; r++) worst = std::max(worst, std::fabs(A[r][n]));
		const double cap = 0.3;  // radians or metres, whichever the coordinate is
		const double k = (worst > cap) ? cap / worst : 1.0;

		SimTK::Vector qn = q;
		for (int r = 0; r < n; r++)
		{
			double v = qn[qix[r]] + k * A[r][n];
			if (coords[r]->get_clamped())
				v = std::min(std::max(v, coords[r]->getRangeMin()), coords[r]->getRangeMax());
			qn[qix[r]] = v;
		}
		const SimTK::Transform Xn = placeAndRealize(qn);
		const SimTK::Vec6 en = errorOf(Xn);
		// Only accept an improvement. Refusing to step is how we discover we have
		// hit the limit of what this joint can express, which is the whole point.
		if (en.norm() >= e.norm() * (1.0 - 1e-9))
		{
			placeAndRealize(q);
			break;
		}
		q = qn; e = en; X = Xn;
		if (e.norm() < 1e-10) break;
	}

	actualModelState.updQ() = q;
	model->realizePosition(actualModelState);
	X_G_C_achieved = childF.getTransformInGround(actualModelState);

	const SimTK::Vec6 left = errorOf(X_G_C_achieved);
	const double pos_mm  = SimTK::Vec3(left[0], left[1], left[2]).norm() * 1000.0;
	const double rot_deg = SimTK::Vec3(left[3], left[4], left[5]).norm() * 180.0 / SimTK::Pi;

	std::ostringstream os;
	os << pose_handle_joint << " ->";
	for (int r = 0; r < n; r++)
		os << " " << coords[r]->getName() << "=" << q[qix[r]];
	os << " | unreachable leftover " << pos_mm << " mm, " << rot_deg << " deg";
	if (rot_deg > 0.05)
		os << ". THAT IS A ROTATION THIS JOINT DOES NOT HAVE. Check the SpatialTransform "
			"of " << pose_handle_joint << " for rotation axes with no coordinate attached "
			"-- a tilt you cannot represent gets absorbed by the arm joints instead, and "
			"then the markers fit while the mesh does not";
	report = os.str();
	return true;
}

// Attention, the caller needs to hold the mutex
void UIMUnode::resetIK()
{
	ROS_DEBUG_STREAM("Setting up IK");
	auto* fresh = new InverseKinematics(model.get(), actualModelState, markerTasks, imuTasks, SimTK::Infinity, 1e-5);
	std::swap(ik, fresh);
	delete(fresh);

	qRawLogger = ik->initializeLogger(); // not sure this is correct
	output.labels = qRawLogger.getColumnLabels();
}

SimTK::RowVector UIMUnode::fromVectorOfSimTKQuaternionsToARowVector(std::vector<SimTK::Quaternion> vv)
{
	std::vector<double> serialized;

	for (auto q:vv)
	{
		ROS_INFO_STREAM("Weird serializer (quaternion): " << q[0] <<","<<q[1]<<","<<q[2]<<","<<q[3]);
		serialized.push_back(q[0]);
		serialized.push_back(q[1]);
		serialized.push_back(q[2]);
		serialized.push_back(q[3]);
	}

	SimTK::RowVector serializedv(serialized.size());
	for (int ii = 0; ii <serializedv.size(); ii++)
	{
		serializedv[ii] = serialized[ii];
	}
	return serializedv;
}
void UIMUnode::clearLogger(TimeSeriesTable &t) //TODO: move it somewhere nice. maybe make loggers a wrapper class
{
	for (size_t iii= 0; iii<t.getNumRows();iii++)
		t.removeRow(0);
	if (t.getNumRows() == 0)
		ROS_INFO_STREAM("logger cleared");
	else
		ROS_WARN_STREAM("couldnt clear logger table!");
}
void UIMUnode::recordCalibrationPose()
{
	ROS_INFO_STREAM("Recording calibration pose. NOT USING A DEFAULT POSITION BTW; WE ARE USING THE POSITION IN WHICH THE STATE IS IN (or at least this is what i want)!");

	if (useOrientationMarkers)
	{
		ROS_DEBUG_STREAM("clb samples");
		clb->setup(actualModelState);
		clearLogger(imuCalibrationLogger);
		ROS_INFO_STREAM("After clearing table: Number of rows in table is: " << imuCalibrationLogger.getNumRows());
		clb->recordNumOfSamples(num_calib_samples); 
		clb_is_ready = true;
		imuCalibrationLogger.appendRow(0, fromVectorOfSimTKQuaternionsToARowVector(clb->staticPoseQuaternions)); //if this is the time, maybe we want to add the calibration time here as well. Also, maybe we don't want to clear the calibration, or clear only after saving? TODO: think about this
		ROS_INFO_STREAM("After appending clb samples to table: Number of rows in table is: " << imuCalibrationLogger.getNumRows());
	}
	if (usePositionMarkers)
	{
		pclb->calibSamples.clear();
		if (!pclb->recordNumOfSamples(num_calib_samples))
			ROS_ERROR("positional marker calibration did not get the samples it asked for");
		// erm some logging
		ROS_WARN("Calibration for Position Markers is not yet logging!");

	}
}	
void UIMUnode::buildCoordinateIndex()
{
	coordinateIndex.clear();
	auto names = OpenSimRT::OpenSimUtils::getCoordinateNamesInMultibodyTreeOrder(*model);

	// Multibody-tree order is the q order -- but only while every coordinate is
	// worth exactly one q. A ball/free joint parameterised by a quaternion costs
	// four q for three coordinates, and then the two lists stop lining up and
	// every index below is quietly wrong. Refuse instead of guessing.
	if ((int)names.size() != actualModelState.getNQ())
	{
		ROS_ERROR_STREAM("model has " << names.size() << " coordinates but "
				<< actualModelState.getNQ() << " generalized coordinates (q). "
				"Quaternion-parameterised joints? ~set_pose is disabled for this model.");
		return;
	}

	for (size_t i = 0; i < names.size(); i++)
		coordinateIndex[names[i]] = (int)i;

	ROS_DEBUG_STREAM("coordinate index built for " << coordinateIndex.size() << " coordinates");
}

bool UIMUnode::setModelPoseSrv(opensimrt_msgs::SetModelPoseSrv::Request &req,
		opensimrt_msgs::SetModelPoseSrv::Response &res)
{
	const auto &names = req.pose.name;
	const auto &positions = req.pose.position;

	if (coordinateIndex.empty())
	{
		res.ok = false;
		res.message = "no coordinate index -- see the error logged at startup";
		ROS_ERROR_STREAM(res.message);
		return true;
	}
	if (names.size() != positions.size())
	{
		res.ok = false;
		res.message = "name has " + std::to_string(names.size()) + " entries but position has "
			+ std::to_string(positions.size());
		ROS_ERROR_STREAM(res.message);
		return true;
	}
	if (names.empty())
	{
		res.ok = false;
		res.message = "empty pose, nothing to set";
		ROS_WARN_STREAM(res.message);
		return true;
	}

	// Validate everything BEFORE touching the state, so a typo in the last name
	// cannot leave the model half-posed.
	std::string unknown;
	for (const auto &n : names)
		if (coordinateIndex.find(n) == coordinateIndex.end())
			unknown += (unknown.empty() ? "" : ", ") + n;
	if (!unknown.empty())
	{
		res.ok = false;
		res.message = "unknown coordinate(s): " + unknown;
		ROS_ERROR_STREAM(res.message);
		return true;
	}

	{
		// Same lock calibrate_ik() and the run loop take: actualModelState is
		// shared, and SimTK::State owns heap storage, so a concurrent write tears
		// the object, not just a double.
		std::lock_guard<std::mutex> lock(ik_mtx);

		// Only the named coordinates move. Everything else keeps the value it has,
		// which is what makes a partial pose useful -- set one joint, leave the arm.
		SimTK::Vector q = actualModelState.getQ();
		for (size_t i = 0; i < names.size(); i++)
			q[coordinateIndex.at(names[i])] = positions[i];

		actualModelState.updQ() = q;
		// Realize here rather than in the run loop: the next thing to read this is
		// probably calibration, which needs derived positions
		// (findStationLocationInAnotherFrame), and it is cheap at service rate.
		model->realizePosition(actualModelState);
	}

	res.ok = true;
	ROS_INFO_STREAM("model posed: " << names.size() << " coordinate(s) set");
	return true;
}

bool UIMUnode::calibrationSrv(std_srvs::Empty::Request &req, std_srvs::Empty::Response &res)
{
	ROS_INFO_STREAM("Calibration service called!");
	std::unique_lock<std::mutex> lock(ik_mtx);
	
	model->realizePosition(actualModelState); // adding realizePositions Until bugs disappear. removing them if something is slow because why do i need this? 

	recordCalibrationPose();
	//I need to restart ik again as well
	calibrate_ik();
	return true;
}
bool UIMUnode::ikDisableSrv(std_srvs::Empty::Request &req, std_srvs::Empty::Response &res)
{
	ROS_INFO_STREAM("Ik Disabling service called!");
	std::unique_lock<std::mutex> lock(ik_mtx); // do i need a lock? probably idk. 
	
	ik_enabled= false;	

	return true;
}
bool UIMUnode::ikEnableSrv(std_srvs::Empty::Request &req, std_srvs::Empty::Response &res)
{
	ROS_INFO_STREAM("Ik Enabling service called!");
	std::unique_lock<std::mutex> lock(ik_mtx); // do i need a lock? probably idk. 
	
	ik_enabled= true;	

	return true;
}
void UIMUnode::onInit()
{
	get_params();
	//f = boost::bind(&UIMUnode::reconfigure_callback, this, _1,_2);
	//server.setCallback(f);
	time_pub = nh.advertise<std_msgs::Int64>("time",1);
	time_ik_pub = nh.advertise<std_msgs::Int64>("time_ik",1);

	Ros::CommonNode::onInit(0); //we are not reading from anything, we are a source
	string all_labels;
	ros::NodeHandle nh("~");
	ROS_INFO_STREAM("Setting plottable_outputs topic advertisers...");
	for (auto l:output.labels)
	{

		plottable_outputs.push_back(nh.advertise<std_msgs::Float64>("joints/"+l,1));
		all_labels+=l+", ";
	}
	ROS_INFO_STREAM("Publisher labels: "<<all_labels);
	//I want to start the service after we set the labels, otherwise it might reply with an empty message.
	// setup model
	ROS_DEBUG_STREAM("Setting up model.");
	model = std::make_unique<OpenSim::Model>(modelFile);
	OpenSimUtils::removeActuators(*model);
	actualModelState = model->initSystem();
	model->realizePosition(actualModelState);
	buildCoordinateIndex();
	if(publish_filtered)
	{
		//filter
		ROS_DEBUG_STREAM("Setting up filter");
		LowPassSmoothFilter::Parameters ikFilterParam;
		ikFilterParam.numSignals = model->getNumCoordinates();
		ikFilterParam.memory = memory;
		ikFilterParam.delay = delay;
		ikFilterParam.cutoffFrequency = cutoffFreq;
		ikFilterParam.splineOrder = splineOrder;
		ikFilterParam.calculateDerivatives = true;
		ROS_DEBUG_STREAM("filter parameters set.");
		ikfilter = new LowPassSmoothFilter(ikFilterParam);
		// initialize filtered loggers
		ROS_DEBUG_STREAM("getting columnNames from model");
		auto columnNames = OpenSimRT::OpenSimUtils::getCoordinateNamesInMultibodyTreeOrder(*model);
		string columnNamesStr = "";
		for(auto cn:columnNames)
		{
			columnNamesStr+=cn+", ";
		}
		ROS_DEBUG_STREAM("got columnNamesStr: " << columnNamesStr);
		qLogger.setColumnLabels(columnNames);
		qDotLogger.setColumnLabels(columnNames);
		qDDotLogger.setColumnLabels(columnNames);
		ROS_DEBUG_STREAM("columnNames for loggers set.");
		initializeLoggers("qLogger",&qLogger);
		initializeLoggers("qDotLogger",&qDotLogger);
		initializeLoggers("qDDotLogger",&qDDotLogger);

	}

	calibrationService = nh.advertiseService("calibrate", &UIMUnode::calibrationSrv, this);
	setPoseService = nh.advertiseService("set_pose", &UIMUnode::setModelPoseSrv, this);
	ikEnableService = nh.advertiseService("ik_enable", &UIMUnode::ikEnableSrv, this);
	ikDisableService = nh.advertiseService("ik_disable", &UIMUnode::ikDisableSrv, this);

	// What the solver actually sees, for rviz. Deliberately separate from
	// vicon_rviz_markers: that one draws every marker vicon publishes, this one draws
	// the MODEL's markers at the current state and the observations that survived the
	// transform and the occlusion filter. When those two disagree, the picture tells
	// you which marker and in which direction, which a single rms number cannot.
	nh.param<double>("model_marker_radius", model_marker_radius, 0.012);
	nh.param<double>("model_marker_label_threshold", model_marker_label_threshold, 0.01);
	model_marker_pub = nh.advertise<visualization_msgs::MarkerArray>("model_markers", 1);

	if (useOrientationMarkers){
		ROS_DEBUG_STREAM("Staring UIMUInputDriver with tf_frame_prefix: [" << tf_frame_prefix << "] and rate: [" << rate <<"]" );
		driver = new UIMUInputDriver(imuObservationOrder,tf_frame_prefix,rate*2); //uses tf server
											  //so now we are updating this at double the rate of the main loop because we are no longer waiting for the conditional, 
		driver->startListening();
		imuLogger = driver->initializeLogger();
		initializeLoggers(loggerFileNameIMUs,&imuLogger);
		imuCalibrationLogger = driver->initializeCalibrationValuesLogger();
		initializeLoggers("calib", &imuCalibrationLogger);

		// calibrator
		ROS_DEBUG_STREAM("Setting up IMUCalibrator");
		clb = new IMUCalibrator(model.get(), driver, imuObservationOrder);
	}

	if (usePositionMarkers && pointGetter)
	{
		ROS_INFO_STREAM("Setting up PointCalibrator");
		pclb = new PointCalibrator(model.get(),pointGetter);
		pointGetter->rate = new ros::Rate(rate*2); // no longer waiting for the conditional so same problem as above
							   //okay, this TRC logger is stupid. it measures frames and assumes no jitter
							   //also the rate is not the rate that pointgetters will get the frames, but the rate at which they will be logged. and that is defined by the append thing in the run loop. so it is the normal rate
							   //and it is a string, because this is bs and they know it
		posLogger.addTableMetaData("DataRate",std::to_string(rate));
		posLogger.addTableMetaData("Units",std::string{"m"});

		posLogger.setColumnLabels(pointGetter->markerNames);
		initializeLoggers("posLog",&posLogger);
		pointGetter->startListening();


	}

	ROS_INFO_STREAM("onInit define_tasks >>>>>>>");

	define_tasks();

	{
		std::lock_guard<std::mutex> lock(ik_mtx);
		resetIK();
	}
	initializeLoggers(loggerFileNameIK,&qRawLogger); 

	// Last, because it needs the model, the coordinate index and (for its frame) the
	// point getter, all of which are set up above.
	setupPoseHandle();

	// Future frederico and Claude: we are not calibrating IK without any data. it makes no sense.
	//calibrate_ik();

	set_ready(); // ready to calibrate i guess...

	ROS_INFO_STREAM(cyan << "onInit finished just fine.");
}

void UIMUnode::run() {

	ROS_DEBUG_STREAM("started to run");
	bool keep_running=true;
	int ij = 0;
	int runs_to_log= 2;
	try { // main loop
		opensimrt_msgs::CommonTimed msg;
		std_msgs::Header h;
		h.frame_id = "subject";
		std::pair<TransObs,bool> markerObservations;
		OriData imuData;
		double this_time=-1.0, last_time = -1.1; //it should never happen that the time remains as -1.0, the initialization should make sure that either userOri or usePos is always true.
		SimTK::Array_<SimTK::Rotation> transformedOris;
		double ori_time, pos_time; // we should keep track of them
		while (keep_running) {
			//ROS_YE("=======================================================================================================");
			if (ij>=runs_to_log ) {
				ij = 0; 
				msg.events = opensimrt_msgs::Events();
				keep_running = ros::ok();
				addEvent("afterrosok"+std::to_string(ij),msg);
			}
			ij++;
			bool have_ik;
			{
				std::lock_guard<std::mutex> it_wont_race_i_think_but_locking_is_safer(ik_mtx);
				have_ik = ( ik!= nullptr);
			}
			if (!have_ik) { 
				ROS_WARN_THROTTLE(5, "not calibrated yet, call ~/calibrate");
				ros::spinOnce();
				r->sleep(); 
				continue; 
			}


			addEvent("run_start"+std::to_string(ij),msg);


			h.stamp = ros::Time::now();
			msg.header = h;

			if (useOrientationMarkers)
			{
				// get input from imus
				ROS_DEBUG_STREAM("Getting frame:");
				imuData = driver->getFrame();
				ori_time = imuData.time;
				this_time = ori_time;
				transformedOris = clb->transform(imuData.data);
				addEvent("got_ori_frame"+std::to_string(ij),msg);
			}
			if (usePositionMarkers) //not sure what this does, some interface for VICON .trc files. we are not using it here.
			{
				ROS_DEBUG_STREAM("Getting marker frame:");
				markerObservations = pointGetter->get_new_data();
				// so maybe we want to have also another list with the marker qualities
				pos_time = pointGetter->frame_time; // the time of the frame we just got, not of whatever arrived since
				this_time = pos_time;

				for(int32_t i = 0; i< pointGetter->markerNames.size(); i++)
				{
					//	auto someIx = ik->markerAssemblyConditions->getMarkerIx(pointGetter->markerNames[i]);
					//ik->markerAssemblyConditions->changeMarkerWeight(someIx,markerObservations.second[i]);

				}
			}

			if (useOrientationMarkers && usePositionMarkers)
			{
				// we have 2 different sources of time now, so we probably should log this somehow
				this_time = (ori_time + pos_time)/2.0;

			}

			//numFrames++;

			// solve ik

			//for(int iii = 0 ; iii< markerObservations.first.size();iii++)
			//	ROS_INFO_STREAM(markerObservations.first[iii]);
			addEvent("got_data"+std::to_string(ij),msg);

			//we need to lock this because ik may be calibrating, and if it is deleted when it tries to run it will crash.

			InverseKinematics::Output pose;
			bool ori_new = useOrientationMarkers && !imuData.stale;
			bool pos_new = usePositionMarkers && markerObservations.second;
			bool data_is_new = (ori_new || pos_new ) && ik_enabled;

			addEvent("beforspinonce"+std::to_string(ij),msg);
			ros::spinOnce(); // we spin every loop, if you want to get paranoid and % it again, be my guest, but i think this is fast. anyway, you should be able to measure it.
			addEvent("afterspinonce"+std::to_string(ij),msg);

			if (!data_is_new)
			{
				msg.data = std::vector<double>(); //TODO: we should change this in Osb::update_pose, i think 
				Osb::update_pose(msg, this_time, actualModelState.getQ()); //this is from opensimbridge, another package that shouldnt exist TODO: this is not working properly, it is appending to the end and this creates a huge msg.data... not sure if this was intended, but now that we dont restart msg every frame, this is a problem. 
				addEvent((ik_enabled? "no_new_data":"ik_disabled")+std::to_string(ij),msg);
				ROS_WARN_THROTTLE(5,"IK DISABLED (or no new data) publishing model state only, not solving!");
				pub.publish(msg); 
				// Draw here too, and this is the important one: with IK disabled and the
				// model sitting in the posed configuration, this is the picture of how
				// well the recorded pose matches reality BEFORE the solver gets a chance
				// to hide the difference by moving the joints.
				publishModelMarkers(h.stamp, markerObservations.first);
				r->sleep();
				continue;
			}
			// if the time is the same, this thing will crash, so we need to prevent it from happening
			if (last_time >= this_time) 
			{
				ROS_WARN_THROTTLE(1,"The clock is stale or running back in time. Since we already check for staleness, this means we are getting new data with an equal or older timestamp. This shouldn't happen. If it is happening all the time, you should recheck this code.");
				addEvent("staleclock"+std::to_string(ij),msg);
				ros::spinOnce();
				r->sleep();
				continue; //the greater part shouldnt happen, but somehow it did! o.O
			}
			last_time = this_time;


			{
				std::lock_guard<std::mutex> lock(ik_mtx);
				pose = ik->solve(
						{this_time, markerObservations.first.first, transformedOris });
				actualModelState.updQ() = pose.q;
				ROS_INFO_STREAM_THROTTLE(1,"rms error for the pose:::::: " << pose.rms);
			}
			addEvent("ik"+std::to_string(ij),msg);
			publishModelMarkers(h.stamp, markerObservations.first);
			//sumDelayMS += chrono::duration_cast<chrono::milliseconds>(t2 - t1).count();

			//msg.data.push_back(pose.t);
			msg.data = std::vector<double>(); //TODO: we should change this in Osb::update_pose, i think 
			Osb::update_pose(msg, pose.t, actualModelState.getQ()); //this is from opensimbridge, another package that shouldnt exist TODO: this is not working properly, it is appending to the end and this creates a huge msg.data... not sure if this was intended, but now that we dont restart msg every frame, this is a problem. 

			/*
			   if(plottable_outputs.size()>0) // we don't have the labels here, this is stupid
			   for (const auto& joint_angle:actualModelState.getQ())
			   {
			   ROS_DEBUG_STREAM("some joint_angle: "<<joint_angle << " will be sent to topic: " << plottable_outputs[i].getTopic());
			   std_msgs::Float64 j_msg;
			   j_msg.data = joint_angle*180/3.14159265;
			   plottable_outputs[i].publish(j_msg);
			   }
			   else ROS_ERROR_ONCE("TODO: you should have the labels, we are creating them, the initialization order is wrong, please create the topics after reading the model");
			   */
			pub.publish(msg); 
			addEvent("afternormal_pub"+std::to_string(ij),msg);
			if(publish_filtered)
			{
				auto ikFiltered = ikfilter->filter({pose.t, actualModelState.getQ()});
				auto q = ikFiltered.x;
				auto qDot = ikFiltered.xDot;
				auto qDDot = ikFiltered.xDDot;
				ROS_DEBUG_STREAM("Filter ran ok");
				if (!ikFiltered.isValid) {
					ROS_DEBUG_STREAM("filter results are NOT valid");
					continue; }
				ROS_DEBUG_STREAM("Filter results are valid");
				addEvent("afterfilter"+std::to_string(ij),msg);

				opensimrt_msgs::PosVelAccTimed msg_filtered = Osb::get_as_ik_filtered_msg(h, ikFiltered.t, q, qDot, qDDot);
				pub_filtered.publish(msg_filtered); // not working
				addEvent("afterfilter_pub"+std::to_string(ij),msg);

				//adding the data to the loggers
				if (isRecording())
				{
					qLogger.appendRow(pose.t,~q);
					qDotLogger.appendRow(pose.t,~qDot);
					qDDotLogger.appendRow(pose.t,~qDDot);
				}
			}
			// record
			if (isRecording())
			{
				ROS_YE("Recording!");
				if(useOrientationMarkers)
					imuLogger.appendRow(ori_time, driver->frame);//
				if(usePositionMarkers)
				{
					posLogger.appendRow(pos_time,markerObservations.first.first );

				}
				qRawLogger.appendRow(pose.t, ~actualModelState.getQ());
			}


			//this changed. we are no longer using cond.wait() because if we are using 2 different acquisition drivers, then this becomes half the rate plus jitter, now we acquire at double rate and rate limit here! 

			r->sleep();
			addEvent("afterrate"+std::to_string(ij),msg);

		}
	} catch (std::exception& e) {
		cout << e.what() << endl;

		driver->shouldTerminate(true);
		pointGetter->shouldTerminate(true);
	}

	//cout << "Mean delay: " << (double) sumDelayMS / numFrames << " ms" << endl;

	//CSVFileAdapter::write( qRawLogger, loggerFileNameIK);
	//CSVFileAdapter::write( imuLogger, loggerFileNameIMUs);

	// // store results
	// STOFileAdapter::write(
	//         qRawLogger, subjectDir + "real_time/inverse_kinematics/qRaw_imu.sto");
}






