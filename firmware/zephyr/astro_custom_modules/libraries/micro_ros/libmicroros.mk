.NOTPARALLEL:

ifndef COMPONENT_PATH
$(error COMPONENT_PATH must point to the micro-ROS module)
endif
ifndef BUILD_DIR
$(error BUILD_DIR must point to the micro-ROS build directory)
endif

UROS_DIR = $(BUILD_DIR)/micro_ros_src
DEBUG ?= 0

ifeq ($(DEBUG), 1)
	BUILD_TYPE = Debug
else
	BUILD_TYPE = Release
endif

CFLAGS_INTERNAL := $(X_CFLAGS)
CXXFLAGS_INTERNAL := $(X_CXXFLAGS)

CFLAGS_INTERNAL := -c -I$(ZEPHYR_BASE)/include/posix -I$(PROJECT_BINARY_DIR)/include/generated $(CFLAGS_INTERNAL)
CXXFLAGS_INTERNAL := -c -I$(ZEPHYR_BASE)/include/posix -I$(PROJECT_BINARY_DIR)/include/generated $(CXXFLAGS_INTERNAL)

all: $(BUILD_DIR)/libmicroros.a

clean:
	rm -rf $(BUILD_DIR)/libmicroros.a; \
	rm -rf $(BUILD_DIR)/include; \
	rm -rf $(BUILD_DIR)/zephyr_toolchain.cmake; \
	rm -rf $(BUILD_DIR)/micro_ros_dev; \
	rm -rf $(BUILD_DIR)/micro_ros_src;

ZEPHYR_CONF_FILE := $(PROJECT_BINARY_DIR)/.config

get_package_names: $(BUILD_DIR)/micro_ros_src/.sources-ready
	@cd $(BUILD_DIR)/micro_ros_src/src || exit 1; \
	packages=$$(colcon list) || exit 1; \
	printf '%s\n' "$$packages" | awk '{print $$1}' | awk -v d=";" '{s=(NR==1?s:s d)$$0}END{print s}'

configure_colcon_meta: $(COMPONENT_PATH)/colcon.meta $(BUILD_DIR)/micro_ros_src/.sources-ready
	set -e; export BUILD_DIR="$(BUILD_DIR)"; . $(COMPONENT_PATH)/utils.sh; \
	cp $(COMPONENT_PATH)/colcon.meta $(BUILD_DIR)/configured_colcon.meta; \
	ZEPHYR_CONF_FILE=$(ZEPHYR_CONF_FILE); \
	update_meta_from_zephyr_config "CONFIG_MICROROS_NODES" "rmw_microxrcedds" "RMW_UXRCE_MAX_NODES"; \
	update_meta_from_zephyr_config "CONFIG_MICROROS_PUBLISHERS" "rmw_microxrcedds" "RMW_UXRCE_MAX_PUBLISHERS"; \
	update_meta_from_zephyr_config "CONFIG_MICROROS_SUBSCRIBERS" "rmw_microxrcedds" "RMW_UXRCE_MAX_SUBSCRIPTIONS"; \
	update_meta_from_zephyr_config "CONFIG_MICROROS_CLIENTS" "rmw_microxrcedds" "RMW_UXRCE_MAX_CLIENTS"; \
	update_meta_from_zephyr_config "CONFIG_MICROROS_SERVERS" "rmw_microxrcedds" "RMW_UXRCE_MAX_SERVICES"; \
	update_meta_from_zephyr_config "CONFIG_MICROROS_GUARD_CONDITIONS" "rmw_microxrcedds" "RMW_UXRCE_MAX_GUARD_CONDITION"; \
	update_meta_from_zephyr_config "CONFIG_MICROROS_RMW_HISTORIC" "rmw_microxrcedds" "RMW_UXRCE_MAX_HISTORY"; \
	update_meta_from_zephyr_config "CONFIG_MICROROS_XRCE_DDS_HISTORIC" "rmw_microxrcedds" "RMW_UXRCE_STREAM_HISTORY"; \
	update_meta_from_zephyr_config "CONFIG_MICROROS_XRCE_DDS_MTU" "microxrcedds_client" "UCLIENT_CUSTOM_TRANSPORT_MTU"; \
	update_meta "microxrcedds_client" "UCLIENT_PROFILE_SERIAL=OFF"; \
	update_meta "microxrcedds_client" "UCLIENT_PROFILE_UDP=OFF"; \
	update_meta "microxrcedds_client" "UCLIENT_PROFILE_TCP=OFF"; \
	update_meta "microxrcedds_client" "UCLIENT_PROFILE_CUSTOM_TRANSPORT=ON"; \
	if grep -q "^CONFIG_MICROROS_TRANSPORT_UDP=y" "$${ZEPHYR_CONF_FILE}"; then \
		update_meta "microxrcedds_client" "UCLIENT_PROFILE_STREAM_FRAMING=OFF"; \
	else \
		update_meta "microxrcedds_client" "UCLIENT_PROFILE_STREAM_FRAMING=ON"; \
	fi; \
	update_meta "rmw_microxrcedds" "RMW_UXRCE_TRANSPORT=custom";


configure_toolchain: $(COMPONENT_PATH)/zephyr_toolchain.cmake.in
	rm -f $(BUILD_DIR)/zephyr_toolchain.cmake; \
	cat $(COMPONENT_PATH)/zephyr_toolchain.cmake.in | \
		sed "s|@CMAKE_C_COMPILER@|$(X_CC)|g" | \
		sed "s|@CMAKE_CXX_COMPILER@|$(X_CXX)|g" | \
		sed "s|@CMAKE_SYSROOT@|$(COMPONENT_PATH)|g" | \
		sed "s|@CFLAGS@|$(CFLAGS_INTERNAL)|g" | \
		sed "s|@CXXFLAGS@|$(CXXFLAGS_INTERNAL)|g" \
		> $(BUILD_DIR)/zephyr_toolchain.cmake

$(BUILD_DIR)/micro_ros_dev/install:
	set -e; . $(COMPONENT_PATH)/utils.sh; isolate_microros_build_environment; \
	cd $(BUILD_DIR); rm -rf micro_ros_dev; \
	mkdir micro_ros_dev; cd micro_ros_dev; \
	git clone -b humble https://github.com/ament/ament_cmake src/ament_cmake; \
	git clone -b humble https://github.com/ament/ament_lint src/ament_lint; \
	git clone -b humble https://github.com/ament/ament_package src/ament_package; \
	git clone -b humble https://github.com/ament/googletest src/googletest; \
	git clone -b humble https://github.com/ros2/ament_cmake_ros src/ament_cmake_ros; \
	git clone -b humble https://github.com/ament/ament_index src/ament_index; \
	cd ..; \
	while read -r repo revision; do \
		case "$$repo" in micro_ros_dev/*) \
			git -C "micro_ros_dev/src/$${repo#micro_ros_dev/}" checkout --detach "$$revision";; \
		esac; \
	done < $(COMPONENT_PATH)/revisions.lock; \
	cd micro_ros_dev; \
	colcon build --cmake-args -DBUILD_TESTING=OFF;

$(BUILD_DIR)/micro_ros_src/.sources-ready:
	@set -e; cd $(BUILD_DIR); rm -rf micro_ros_src; \
	mkdir micro_ros_src; cd micro_ros_src; \
	git clone -b ros2 https://github.com/eProsima/micro-CDR src/micro-CDR; \
	git clone -b ros2 https://github.com/eProsima/Micro-XRCE-DDS-Client src/Micro-XRCE-DDS-Client; \
	git clone -b humble https://github.com/micro-ROS/rcl src/rcl; \
	git clone -b humble https://github.com/ros2/rclc src/rclc; \
	git clone -b fix/support_zephyr4.2+ https://github.com/furhadjidda/rcutils src/rcutils; \
	git clone -b humble https://github.com/micro-ROS/micro_ros_msgs src/micro_ros_msgs; \
	git clone -b humble https://github.com/micro-ROS/rmw-microxrcedds src/rmw-microxrcedds; \
	git clone -b humble https://github.com/micro-ROS/rosidl_typesupport src/rosidl_typesupport; \
	git clone -b humble https://github.com/micro-ROS/rosidl_typesupport_microxrcedds src/rosidl_typesupport_microxrcedds; \
	git clone -b humble https://github.com/ros2/rosidl src/rosidl; \
	git clone -b humble https://github.com/ros2/rmw src/rmw; \
	git clone -b humble https://github.com/ros2/rcl_interfaces src/rcl_interfaces; \
	git clone -b humble https://github.com/ros2/rosidl_defaults src/rosidl_defaults; \
	git clone -b humble https://github.com/ros2/unique_identifier_msgs src/unique_identifier_msgs; \
	git clone -b humble https://github.com/ros2/common_interfaces src/common_interfaces; \
	git clone -b humble https://github.com/ros2/test_interface_files src/test_interface_files; \
	git clone -b humble https://github.com/ros2/rmw_implementation src/rmw_implementation; \
	git clone -b humble https://github.com/ros2/rcl_logging src/rcl_logging; \
	git clone -b humble https://github.com/ros2/ros2_tracing src/ros2_tracing; \
	git clone -b humble https://github.com/micro-ROS/micro_ros_utilities src/micro_ros_utilities; \
	cd ..; \
	while read -r repo revision; do \
		case "$$repo" in micro_ros_src/*) \
			git -C "micro_ros_src/src/$${repo#micro_ros_src/}" checkout --detach "$$revision";; \
		esac; \
	done < $(COMPONENT_PATH)/revisions.lock; \
	cd micro_ros_src; \
	git -C src/rcutils apply $(COMPONENT_PATH)/patches/rcutils-zephyr-isatty.patch; \
	touch src/ros2_tracing/test_tracetools/COLCON_IGNORE; \
    touch src/rosidl/rosidl_typesupport_introspection_cpp/COLCON_IGNORE; \
    touch src/rclc/rclc_examples/COLCON_IGNORE; \
    touch src/common_interfaces/actionlib_msgs/COLCON_IGNORE; \
	touch src/common_interfaces/std_srvs/COLCON_IGNORE; \
	touch src/rcl/rcl_yaml_param_parser/COLCON_IGNORE; \
    touch src/rcl_logging/rcl_logging_spdlog/COLCON_IGNORE; \
    touch src/rcl_interfaces/test_msgs/COLCON_IGNORE; \
	touch .sources-ready;

$(BUILD_DIR)/micro_ros_src/install: configure_colcon_meta configure_toolchain $(BUILD_DIR)/micro_ros_dev/install $(BUILD_DIR)/micro_ros_src/.sources-ready
	set -e; . $(COMPONENT_PATH)/utils.sh; isolate_microros_build_environment; \
	cd $(UROS_DIR); \
	echo ">>> Sourcing micro-ROS ament environment"; \
	. ../micro_ros_dev/install/local_setup.sh; \
	\
	echo ">>> Building micro-ROS components with colcon"; \
	sleep 1; \
	RMW_IMPLEMENTATION=rmw_microxrcedds colcon build \
		--merge-install \
		--packages-ignore-regex=.*_cpp \
		--metas $(BUILD_DIR)/configured_colcon.meta \
		--cmake-args \
		"--no-warn-unused-cli" \
		-DCMAKE_POSITION_INDEPENDENT_CODE:BOOL=OFF \
		-DTHIRDPARTY=ON \
		-DBUILD_SHARED_LIBS=OFF \
		-DBUILD_TESTING=OFF \
		-DCMAKE_BUILD_TYPE=$(BUILD_TYPE) \
		-DCMAKE_TOOLCHAIN_FILE=$(BUILD_DIR)/zephyr_toolchain.cmake \
		-DCMAKE_VERBOSE_MAKEFILE=OFF; \

$(BUILD_DIR)/libmicroros.a: $(BUILD_DIR)/micro_ros_src/install
	mkdir -p $(UROS_DIR)/libmicroros; cd $(UROS_DIR)/libmicroros; \
	for file in $$(find $(UROS_DIR)/install/lib/ -name '*.a'); do \
		folder=$$(echo $$file | sed -E "s/(.+)\/(.+).a/\2/"); \
		mkdir -p $$folder; cd $$folder; $(X_AR) x $$file; \
		for f in *; do \
			mv $$f ../$$folder-$$f; \
		done; \
		cd ..; rm -rf $$folder; \
	done ; \
	$(X_AR) rc libmicroros.a *.obj; cp libmicroros.a $(BUILD_DIR); ${X_RANLIB} $(BUILD_DIR)/libmicroros.a; \
	cd ..; rm -rf libmicroros; \
	cp -R $(UROS_DIR)/install/include $(BUILD_DIR)/include;
