SHELL := /bin/bash
.SHELLFLAGS := -eu -o pipefail -c

PI ?=
PI_USER ?= astro
IMAGE ?= astro:jazzy-arm64
REMOTE_DIR ?= astro-robot
ROS_DOMAIN_ID ?= 10
RMW_IMPLEMENTATION ?= rmw_cyclonedds_cpp
ROBOT_MODEL ?= waffle
ROBOT_NAMESPACE ?= robot1
BUILD_JOBS ?= 8
PARALLEL_WORKERS ?= 8
CACHE_FROM ?=
CACHE_TO ?=
GHCR_OWNER ?= $(shell git config --get remote.origin.url | sed -E 's#.*[:/]([^/]+)/[^/]+(\.git)?$$#\1#' | tr '[:upper:]' '[:lower:]')
IMAGE_REPOSITORY ?= ghcr.io/$(GHCR_OWNER)/astro
DEPENDENCY_IMAGE ?= $(IMAGE_REPOSITORY):jazzy-arm64-dependencies
BUILDER ?=
UDEV_RULES_DIR ?= ../config/udev
PACKAGE ?=
FLASH_FIRMWARE ?= 0
FIRMWARE_DEVICE ?= /dev/rak_19007_esp32s3
ZEPHYR_VENV ?= $(HOME)/.venvs/zephyr-4.4
ZEPHYR_SDK_INSTALL_DIR ?= $(HOME)/zephyr-sdk-1.0.1
MICROROS_TRANSPORT ?= udp
MICROROS_UDP_PORT ?= 8888
ENABLE_OAK ?= false
ENABLE_REALSENSE ?= false
PUBLISH_ODOM_TF ?= true
REALSENSE_CAMERA_MODE ?= rgb
ENABLE_FOXGLOVE ?= false
OAK_CAMERA_MODE ?= rgb
SSH_TARGET = $(if $(PI_USER),$(PI_USER)@)$(PI)
ifneq ($(FLASH_FIRMWARE),0)
ifneq ($(FLASH_FIRMWARE),1)
$(error FLASH_FIRMWARE must be 0 or 1)
endif
endif
ifneq ($(ROBOT_MODEL),burger)
ifneq ($(ROBOT_MODEL),waffle)
$(error ROBOT_MODEL must be burger or waffle)
endif
endif
ifneq ($(ROBOT_NAMESPACE),)
ifneq ($(shell printf '%s' '$(ROBOT_NAMESPACE)' | grep -Eq '^[a-zA-Z][a-zA-Z0-9_]*$$' && echo yes),yes)
$(error ROBOT_NAMESPACE must start with a letter and contain only letters, numbers, or underscores)
endif
endif
ifneq ($(ENABLE_OAK),true)
ifneq ($(ENABLE_OAK),false)
$(error ENABLE_OAK must be true or false)
endif
endif
ifneq ($(ENABLE_FOXGLOVE),true)
ifneq ($(ENABLE_FOXGLOVE),false)
$(error ENABLE_FOXGLOVE must be true or false)
endif
endif
ifneq ($(ENABLE_REALSENSE),true)
ifneq ($(ENABLE_REALSENSE),false)
$(error ENABLE_REALSENSE must be true or false)
endif
endif
ifneq ($(PUBLISH_ODOM_TF),true)
ifneq ($(PUBLISH_ODOM_TF),false)
$(error PUBLISH_ODOM_TF must be true or false)
endif
endif
ifneq ($(OAK_CAMERA_MODE),rgb)
ifneq ($(OAK_CAMERA_MODE),rgbd)
$(error OAK_CAMERA_MODE must be rgb or rgbd)
endif
endif
ifneq ($(REALSENSE_CAMERA_MODE),rgb)
ifneq ($(REALSENSE_CAMERA_MODE),rgbd)
$(error REALSENSE_CAMERA_MODE must be rgb or rgbd)
endif
endif

REMOTE_COMPOSE = IMAGE='$(IMAGE)' ROS_DOMAIN_ID='$(ROS_DOMAIN_ID)' RMW_IMPLEMENTATION='$(RMW_IMPLEMENTATION)' ASTRO_ROBOT_MODEL='$(ROBOT_MODEL)' ASTRO_ROBOT_NAMESPACE='$(ROBOT_NAMESPACE)' MICROROS_TRANSPORT='$(MICROROS_TRANSPORT)' MICROROS_UDP_PORT='$(MICROROS_UDP_PORT)' ENABLE_OAK='$(ENABLE_OAK)' OAK_CAMERA_MODE='$(OAK_CAMERA_MODE)' ENABLE_REALSENSE='$(ENABLE_REALSENSE)' REALSENSE_CAMERA_MODE='$(REALSENSE_CAMERA_MODE)' ENABLE_FOXGLOVE='$(ENABLE_FOXGLOVE)' PUBLISH_ODOM_TF='$(PUBLISH_ODOM_TF)' docker compose --project-name astro --file '$(REMOTE_DIR)/docker-compose.yml'

.PHONY: setup-buildx build build-dependencies publish-dependencies clean clean-docker-cache ship deploy logs shell stop start restart check-pi overlay-init overlay-deploy overlay-reset

setup-buildx:
	docker run --privileged --rm tonistiigi/binfmt:qemu-v9.2.2 --install arm64
	docker buildx inspect --bootstrap

build:
	docker buildx build $(if $(BUILDER),--builder "$(BUILDER)") --platform linux/arm64 --load -f DockerFile \
		$(if $(CACHE_FROM),--cache-from "$(CACHE_FROM)") \
		$(if $(CACHE_TO),--cache-to "$(CACHE_TO)") \
		--build-context "udev-rules=$(UDEV_RULES_DIR)" \
		--build-context "dependency-image=docker-image://$(DEPENDENCY_IMAGE)" \
		--build-arg BUILD_JOBS=$(BUILD_JOBS) \
		--build-arg PARALLEL_WORKERS=$(PARALLEL_WORKERS) \
		-t "$(IMAGE)" .

build-dependencies:
	docker buildx build $(if $(BUILDER),--builder "$(BUILDER)") --platform linux/arm64 --load -f Dockerfile.dependencies \
		--build-arg BUILD_JOBS=$(BUILD_JOBS) \
		--build-arg PARALLEL_WORKERS=$(PARALLEL_WORKERS) \
		-t "$(DEPENDENCY_IMAGE)" .

publish-dependencies: build-dependencies
	docker push "$(DEPENDENCY_IMAGE)"

clean:
	rm -rf build install log
	-docker image rm "$(IMAGE)"

clean-docker-cache:
	docker buildx prune --all --force

check-pi:
	@test -n "$(PI)" || { echo "Set PI to the Pi host (and optionally PI_USER)." >&2; exit 1; }

ship: check-pi
	docker save "$(IMAGE)" | gzip | ssh "$(SSH_TARGET)" "bash -o pipefail -c 'gzip -dc | docker load'"

deploy: check-pi
ifeq ($(FLASH_FIRMWARE),1)
	@test -r "$(ZEPHYR_VENV)/bin/activate" || { echo "Zephyr environment not found: $(ZEPHYR_VENV)/bin/activate. Set ZEPHYR_VENV to your Zephyr virtualenv." >&2; exit 1; }
	@test -d "$(ZEPHYR_SDK_INSTALL_DIR)" || { echo "Zephyr SDK not found: $(ZEPHYR_SDK_INSTALL_DIR). Set ZEPHYR_SDK_INSTALL_DIR to your SDK directory." >&2; exit 1; }
	source "$(ZEPHYR_VENV)/bin/activate"; \
	ZEPHYR_SDK_INSTALL_DIR="$(ZEPHYR_SDK_INSTALL_DIR)" \
		PI="$(PI)" PI_USER="$(PI_USER)" IMAGE="$(IMAGE)" REMOTE_DIR="$(REMOTE_DIR)" \
		ROS_DOMAIN_ID="$(ROS_DOMAIN_ID)" RMW_IMPLEMENTATION="$(RMW_IMPLEMENTATION)" ROBOT_MODEL="$(ROBOT_MODEL)" \
		ROBOT_NAMESPACE="$(ROBOT_NAMESPACE)" \
		BUILD_JOBS="$(BUILD_JOBS)" PARALLEL_WORKERS="$(PARALLEL_WORKERS)" \
		MICROROS_UDP_PORT="$(MICROROS_UDP_PORT)" FIRMWARE_DEVICE="$(FIRMWARE_DEVICE)" \
		ENABLE_OAK="$(ENABLE_OAK)" OAK_CAMERA_MODE="$(OAK_CAMERA_MODE)" ENABLE_REALSENSE="$(ENABLE_REALSENSE)" REALSENSE_CAMERA_MODE="$(REALSENSE_CAMERA_MODE)" ENABLE_FOXGLOVE="$(ENABLE_FOXGLOVE)" PUBLISH_ODOM_TF="$(PUBLISH_ODOM_TF)" \
		bash scripts/deploy-firmware.sh
else
	$(MAKE) build IMAGE="$(IMAGE)" BUILD_JOBS="$(BUILD_JOBS)" PARALLEL_WORKERS="$(PARALLEL_WORKERS)"
	$(MAKE) ship PI="$(PI)" PI_USER="$(PI_USER)" IMAGE="$(IMAGE)"
	ssh "$(SSH_TARGET)" "mkdir -p '$(REMOTE_DIR)'"
	ssh "$(SSH_TARGET)" "IMAGE='$(IMAGE)' ROS_DOMAIN_ID='$(ROS_DOMAIN_ID)' RMW_IMPLEMENTATION='$(RMW_IMPLEMENTATION)' ASTRO_ROBOT_MODEL='$(ROBOT_MODEL)' ASTRO_ROBOT_NAMESPACE='$(ROBOT_NAMESPACE)' MICROROS_TRANSPORT='$(MICROROS_TRANSPORT)' MICROROS_UDP_PORT='$(MICROROS_UDP_PORT)' ENABLE_OAK='$(ENABLE_OAK)' OAK_CAMERA_MODE='$(OAK_CAMERA_MODE)' ENABLE_REALSENSE='$(ENABLE_REALSENSE)' REALSENSE_CAMERA_MODE='$(REALSENSE_CAMERA_MODE)' ENABLE_FOXGLOVE='$(ENABLE_FOXGLOVE)' PUBLISH_ODOM_TF='$(PUBLISH_ODOM_TF)' flock -n \"\$$HOME/.astro-deploy.lock\" bash -c 'cat > \"\$$1\" && docker compose --project-name astro --file \"\$$1\" up -d' _ '$(REMOTE_DIR)/docker-compose.yml'" < docker-compose.yml
endif

logs: check-pi
	ssh -t "$(SSH_TARGET)" "$(REMOTE_COMPOSE) logs -f"

shell: check-pi
	ssh -t "$(SSH_TARGET)" "$(REMOTE_COMPOSE) exec ros bash"

stop: check-pi
	ssh "$(SSH_TARGET)" "$(REMOTE_COMPOSE) stop ros"

start: check-pi
	ssh "$(SSH_TARGET)" "$(REMOTE_COMPOSE) start ros"

restart: check-pi
	ssh "$(SSH_TARGET)" "$(REMOTE_COMPOSE) restart ros"

overlay-init overlay-deploy overlay-reset: check-pi
	PI="$(PI)" PI_USER="$(PI_USER)" IMAGE="$(IMAGE)" REMOTE_DIR="$(REMOTE_DIR)" \
		DEPENDENCY_IMAGE="$(DEPENDENCY_IMAGE)" \
		ROS_DOMAIN_ID="$(ROS_DOMAIN_ID)" RMW_IMPLEMENTATION="$(RMW_IMPLEMENTATION)" ROBOT_MODEL="$(ROBOT_MODEL)" \
		ROBOT_NAMESPACE="$(ROBOT_NAMESPACE)" \
		MICROROS_TRANSPORT="$(MICROROS_TRANSPORT)" MICROROS_UDP_PORT="$(MICROROS_UDP_PORT)" \
		ENABLE_OAK="$(ENABLE_OAK)" OAK_CAMERA_MODE="$(OAK_CAMERA_MODE)" ENABLE_REALSENSE="$(ENABLE_REALSENSE)" REALSENSE_CAMERA_MODE="$(REALSENSE_CAMERA_MODE)" ENABLE_FOXGLOVE="$(ENABLE_FOXGLOVE)" PUBLISH_ODOM_TF="$(PUBLISH_ODOM_TF)" \
		BUILD_JOBS="$(BUILD_JOBS)" PARALLEL_WORKERS="$(PARALLEL_WORKERS)" \
		PACKAGE="$(PACKAGE)" bash scripts/overlay.sh "$@"
