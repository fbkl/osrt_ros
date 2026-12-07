cmake_minimum_required(VERSION 3.0.2)
project(osrt_ros)

set( CMAKE_EXPORT_COMPILE_COMMANDS ON )

#add_compile_options(-std=c++17 -O3 -g -Wall -pedantic -Wno-undef)
add_compile_options(-std=c++17 -O3 -g -Wall -Wno-undef)
add_compile_definitions(register=) ## this was removed, actually my code shouldnt be compiling in amd64 either
#add_compile_options(-std=c++17 -O0 -g)
#set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++17 -O3 -g")
	
find_package(Qt5 REQUIRED COMPONENTS Widgets Core Gui) 

find_package(OpenSim REQUIRED PATHS "${OPENSIM_HOME}"
		simbody
	)
#find_package(SimTK REQUIRED)

#find_package(TinyXML2 REQUIRED) ## how was this working?
find_package(PkgConfig REQUIRED) 
pkg_check_modules(TinyXML2 REQUIRED tinyxml2)


find_package(Eigen3 3.3 REQUIRED)

find_package(catkin REQUIRED COMPONENTS
	dynamic_reconfigure
	message_runtime
	message_generation
	opensimrt
	opensimrt_msgs
	opensimrt_bridge
	resource_retriever
	roscpp
	rosdoc_lite
	rospy
	rviz
	sensor_msgs
	tf
	tf2
	tf2_ros
	urdf
	visualization_msgs
	interactive_markers
        vicon_bridge
	)
find_package(assimp REQUIRED)
find_package(VTK REQUIRED COMPONENTS vtkIOXML vtkIOGeometry vtkIOPLY vtkCommonDataModel vtkFiltersCore)
include(${VTK_USE_FILE})

#find_package(Simbody REQUIRED PATHS "/opt/dependencies/opensim-core/dependencies/simbody/lib/cmake/simbody/")

# Define the target for Doxygen documentation
message(NOTICE "Building doxygen?-----------------------------------------------------------------")
# consider adding tags to link to docs from each package.
add_custom_target(${PROJECT_NAME}_docs ALL
  COMMAND rosdoc_lite -o docs ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "Generating Doxygen documentation"
)
catkin_python_setup()

generate_dynamic_reconfigure_options(
	cfg/UIMU.cfg
	cfg/heading.cfg
	cfg/delay.cfg
)

add_service_files(
	DIRECTORY srv
	FILES
	Float.srv
	)
generate_messages(
   DEPENDENCIES
   std_msgs  # Or other packages containing msgs
   )

find_package(opensimrt REQUIRED COMPONENTS
	Common
	Realtime)

find_package(opensimrt_bridge REQUIRED COMPONENTS
	conversions
	)


catkin_package(
	INCLUDE_DIRS include
	CATKIN_DEPENDS 
	message_runtime
	opensimrt_msgs 
	opensimrt_bridge
	pluginlib
	roscpp
	rviz
	sensor_msgs
	tf2
	tf2_ros
  	vicon_bridge
	LIBRARIES osrtRosUIMU osrtRosPipeline
	osrt_rviz_plugin	
	)

message(NOTICE "Eigen3")
message(STATUS
	${EIGEN3_INCLUDE_DIRS}

	)
message(NOTICE "OpenSim")
message(STATUS
	${OpenSim_INCLUDE_DIRS}

	)
message(NOTICE "simbody")
message(STATUS
	${simbody_INCLUDE_DIRS}

	)

message(NOTICE "catkin")
foreach(dir ${catkin_INCLUDE_DIRS})
	message(STATUS
		"catkin_dir=${dir}"
		)
endforeach()

include_directories(
	include
	${catkin_INCLUDE_DIRS}
	${EIGEN3_INCLUDE_DIRS}
	)

##PIPELINE ############################################################

file (GLOB Pipeline_SOURCES CONFIGURE_DEPENDS "src/osrt_ros/Pipeline/*.cpp" "src/osrt_ros/events.cpp" "src/osrt_ros/parameters.cpp")
file (GLOB Pipeline_HEADERS CONFIGURE_DEPENDS "include/Pipeline/*.h")

set(target osrtRosPipeline)

#include_directories("/opt/dependencies/opensim-core/include/OpenSim/"
#	"/opt/dependencies/opensim-core/include/simbody/"
#	)

add_library(osrtRosPipeline ${Pipeline_HEADERS} ${Pipeline_SOURCES} )

target_link_libraries(osrtRosPipeline ${catkin_LIBRARIES} ${OpenSim_LIBRARIES})

add_dependencies(osrtRosPipeline ${catkin_EXPORTED_TARGETS})

add_subdirectory(src/osrt_ros/Pipeline)

###/PIPELINE############################################################

###VISUALIZER############################################################

file (GLOB Visualizers_SOURCES CONFIGURE_DEPENDS "src/osrt_ros/Visualizers/*.cpp" "src/osrt_ros/events.cpp" "src/osrt_ros/parameters.cpp") # do i need events?
file (GLOB Visualizers_HEADERS CONFIGURE_DEPENDS "include/Visualizers/*.h")

set(target osrtRosVisualizers)

add_library(osrtRosVisualizers ${Visualizers_HEADERS} ${Visualizers_SOURCES} )

target_link_libraries(osrtRosVisualizers ${catkin_LIBRARIES} ${OpenSim_LIBRARIES})

add_dependencies(osrtRosVisualizers ${catkin_EXPORTED_TARGETS})

add_subdirectory(src/osrt_ros/Visualizers)
###\VISUALIZER############################################################

###UIMU############################################################
file (GLOB UIMU_SOURCES CONFIGURE_DEPENDS "src/osrt_ros/UIMU/*.cpp" "src/osrt_ros/events.cpp" )
file (GLOB UIMU_HEADERS CONFIGURE_DEPENDS "include/UIMU/*.h")

add_subdirectory(src/osrt_ros/UIMU)

set(target osrtRosUIMU)

add_library(osrtRosUIMU ${UIMU_HEADERS} ${UIMU_SOURCES} )

add_dependencies(osrtRosUIMU ${catkin_EXPORTED_TARGETS})

target_link_libraries(osrtRosUIMU ${catkin_LIBRARIES} ${OpenSim_LIBRARIES} ${opensimrt_LIBRARIES} Eigen3::Eigen)

###\UIMU############################################################

add_executable(custom_joints_node src/osrt_ros/custom_joints_node.cpp)
add_dependencies(custom_joints_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(custom_joints_node
  ${catkin_LIBRARIES}
  ${OpenSim_LIBRARIES}
  ${opensimrt_LIBRARIES}
  osrtRosPipeline
)

add_executable(osim_to_simple_urdf src/osrt_ros/osim_urdf_node.cpp src/osrt_ros/osim_to_simple_urdf.cpp)
add_dependencies(osim_to_simple_urdf ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(osim_to_simple_urdf
  ${catkin_LIBRARIES}
 tinyxml2
  ${OpenSim_LIBRARIES}
  ${opensimrt_LIBRARIES}
  osrtRosPipeline
	assimp 
	${VTK_LIBRARIES}
)


add_executable(external_average_quaternion_node src/osrt_ros/external_average_pose.cpp)
add_dependencies(external_average_quaternion_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})


target_link_libraries(external_average_quaternion_node
  ${catkin_LIBRARIES}
)


add_executable(o_node src/osrt_ros/osimtfpublisher.cpp src/osrt_ros/parameters.cpp)
add_dependencies(o_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})


target_link_libraries(o_node
  ${catkin_LIBRARIES}
  ${OpenSim_LIBRARIES}
  ${opensimrt_LIBRARIES}
)


##testing assimp and vtk at the same time:
add_executable(assimp_test src/osrt_ros/assimp.cpp)
target_link_libraries(assimp_test assimp ${VTK_LIBRARIES} ${catkin_LIBRARIES})

## what does IMUCalibrator::computeAvgStaticPose() actually compute? SimTK only, no ROS,
## no OpenSim, no model -- builds in seconds, so it can be run on every host to compare
## simbody versions. See doc/ or paper_notes.md.
add_executable(quaternion_test src/osrt_ros/quaternion_test.cpp)
target_link_libraries(quaternion_test ${OpenSim_LIBRARIES})


set(BUILD_RVIZ_PLUGIN ON)

if(BUILD_RVIZ_PLUGIN)
	set(CMAKE_AUTOMOC ON)
	set(CMAKE_AUTOUIC ON)
	#set(QT_LIBRARIES Qt5::Widgets)
	#qt5_wrap_cpp(MOC_FILES src/osrt_ros/osrt_rviz_plugin.cpp)
	add_library(osrt_rviz_plugin SHARED 
		src/osrt_ros/osim_to_simple_urdf.cpp
		src/osrt_ros/osim_rviz_plugin.cpp
		#${MOC_FILES}
			include/osrt_ros/osim_rviz_filep.h
		)
	#target_include_directories(osrt_rviz_plugin PUBLIC 
	#	${QT_INCLUDE_DIR} 
	#	/usr/include/x85_64-linux-gnu/qt5/QtCore
	#	/usr/include/x85_64-linux-gnu/qt5/QtGui
	#	/usr/include/x85_64-linux-gnu/qt5
	#	) ## i love how well these things just dont seem to work, or i cant seem to figure out how to make them work without hardcoding paths :(
	foreach(dir ${Qt5_INCLUDE_DIRS})
		message(STATUS
			"qt5_dir=${dir}"
			)
	endforeach()
	foreach(dir ${QT_INCLUDE_DIR})
		message(STATUS
			"qt_dir=${dir}"
			)
	endforeach()
	add_dependencies(osrt_rviz_plugin ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
	target_link_libraries(osrt_rviz_plugin
	  ${catkin_LIBRARIES}
	 tinyxml2
	  ${OpenSim_LIBRARIES}
	  ${opensimrt_LIBRARIES}
	  osrtRosPipeline
	  Qt5::Widgets
	  Qt5::Core
	  Qt5::Gui
	assimp 
	${VTK_LIBRARIES}
	)

endif()

add_library(lib_urdf_to_osim src/urdf_to_osim.cpp)
target_link_libraries(lib_urdf_to_osim ${catkin_LIBRARIES} ${OpenSim_LIBRARIES})

install(
	TARGETS lib_urdf_to_osim
	ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
	LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
	RUNTIME DESTINATION ${CATKIN_GLOBAL_BIN_DESTINATION}
)


## urdf_to_osim executable (rosrun)
add_executable(urdf_to_osim src/urdf_to_osim.cpp)
target_link_libraries(urdf_to_osim assimp ${catkin_LIBRARIES} ${OpenSim_LIBRARIES} lib_urdf_to_osim)
