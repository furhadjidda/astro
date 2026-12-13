# Suggested Makefile changes (optional, 2 small edits)

## 1. Make the "Lidar model" option in the UI take effect
The compose file reads ${LIDAR_MODEL:-c1}, but the Makefile never passes it to the Pi.

Add near the other `?=` lines:
    LIDAR_MODEL ?= c1

Add `LIDAR_MODEL='$(LIDAR_MODEL)'` to the env list in BOTH:
  - REMOTE_COMPOSE (line 45)
  - the `ssh ... docker compose ... up -d` line in `deploy` (line 82)
(For FLASH_FIRMWARE=1 also export it in the env block before `bash scripts/deploy-firmware.sh`
 and forward it inside that script.)

## 2. Real upload progress for the UI progress bar
Replace the `ship` recipe with (needs `sudo apt install pv` on the host):

ship: check-pi
	docker save "$(IMAGE)" | pv -f -s "$$(docker image inspect -f '{{.Size}}' '$(IMAGE)')" -F 'Uploading %p %r' | gzip | ssh "$(SSH_TARGET)" "bash -o pipefail -c 'gzip -dc | docker load'"

The UI picks up the "NN%" text and the "Uploading" phase automatically.
