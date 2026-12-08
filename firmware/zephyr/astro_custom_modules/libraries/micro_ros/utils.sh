isolate_microros_build_environment() {
      PATH=$(awk 'BEGIN {
            n = split(ENVIRON["AMENT_PREFIX_PATH"] ":" ENVIRON["COLCON_PREFIX_PATH"], prefixes, ":")
            for (i = 1; i <= n; i++) sub(/\/+$/, "", prefixes[i])
            count = split(ENVIRON["PATH"], paths, ":")
            sep = ""
            for (i = 1; i <= count; i++) {
                  skip = 0
                  for (j = 1; j <= n; j++)
                        if (prefixes[j] != "" && (paths[i] == prefixes[j] "/bin" || paths[i] == prefixes[j] "/sbin"))
                              skip = 1
                  if (!skip) { printf "%s%s", sep, paths[i]; sep = ":" }
            }
      }') || return 1
      export PATH
      unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH PKG_CONFIG_PATH RMW_IMPLEMENTATION
}

update_meta() {
      python3 -c "import sys; import json; c = '-D' +'$2'; s = json.loads(''.join([l for l in sys.stdin])); k = s['names']['$1']['cmake-args']; i = [c.startswith(v.split('=')[0]) for v in k]; k.pop(i.index(True)) if any(i) else None; k.append(c) if len(c.split('=')[1]) else None; print(json.dumps(s,indent=4))" < "$BUILD_DIR/configured_colcon.meta" > "$BUILD_DIR/configured_colcon_new.meta"
      mv "$BUILD_DIR/configured_colcon_new.meta" "$BUILD_DIR/configured_colcon.meta"
}

remove_meta() {
      python3 -c "import sys; import json; c = '-D' +'$2'; s = json.loads(''.join([l for l in sys.stdin])); k = s['names']['$1']['cmake-args']; i = [c.startswith(v.split('=')[0]) for v in k]; k.pop(i.index(True)) if any(i) else None; print(json.dumps(s,indent=4))" < "$BUILD_DIR/configured_colcon.meta" > "$BUILD_DIR/configured_colcon_new.meta"
      mv "$BUILD_DIR/configured_colcon_new.meta" "$BUILD_DIR/configured_colcon.meta"
}

update_meta_from_zephyr_config() {
      AUX_VARIABLE=$(grep $1 $ZEPHYR_CONF_FILE | awk -F '=' '{gsub(/"/, "", $2); print $2}'); \
      update_meta "$2" "$3=$AUX_VARIABLE"; \
}
