cmake_minimum_required(VERSION 3.0.2)
project(blf_three_layer_1027)
find_package(catkin REQUIRED COMPONENTS rospy geometry_msgs sensor_msgs std_msgs std_srvs dynamic_reconfigure)
catkin_python_setup()
generate_dynamic_reconfigure_options(cfg/Tracking.cfg)
catkin_package()
catkin_install_python(PROGRAMS src/blf_three_layer_1027/control_app.py
  scripts/blf_whitebox.py scripts/blf_dual_nn.py scripts/record_field.py
  scripts/preview_rviz_mock.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY src/blf_three_layer_1027/models DESTINATION ${CATKIN_PACKAGE_PYTHON_DESTINATION})
install(DIRECTORY launch config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(FILES plugin.xml DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
