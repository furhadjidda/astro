const workstationParameterKeys = [
    "linear_speed", "angular_speed", "linear_accel", "angular_accel",
    "progress_distance", "progress_time", "goal_distance", "goal_angle",
    "map_resolution", "map_publish_period",
];

// Workstation mode controls for one robot. The backend allows one mode across all robots.
function createWorkstation(robot) {
    const element = robot.element;
    let busy = false;
    let requests = 0;
    let current = {state: "idle"};
    let parametersReady = false;
    let parameterModel = null;
    let shownSession = null;
    let rtabmapShownSession = null;

    function showWorkstationParameters(model, parameters) {
        for (const key of workstationParameterKeys) element(`param_${key}`).value = parameters[key];
        parameterModel = model;
        parametersReady = true;
        element("modeParametersStatus").textContent = `Parameters for ${model} · shared by every ${model} on this workstation`;
        workstationProgressWarning();
    }

    function workstationProgressWarning() {
        const speed = Number(element("param_linear_speed").value);
        const distance = Number(element("param_progress_distance").value);
        const time = Number(element("param_progress_time").value);
        element("modeProgressWarning").textContent =
            speed > 0 && distance > 0 && time > 0 && distance > speed * time
                ? "Progress distance exceeds the maximum straight-line distance at this speed and time. Nav2 may repeatedly report failure to make progress."
                : "";
    }

    function readWorkstationParameters() {
        const parameters = {};
        for (const key of workstationParameterKeys) {
            const value = String(element(`param_${key}`).value).trim();
            const number = Number(value);
            if (!value || !Number.isFinite(number) || number <= 0)
                throw Error(`${key} must be a positive finite number`);
            parameters[key] = number;
        }
        return parameters;
    }

    function renderWorkstationMode(state) {
        const wasActive = ["starting", "running", "stopping"].includes(current.state);
        current = state;
        const active = ["starting", "running", "stopping"].includes(state.state);
        const offline = busy || robot.state === "disconnected";
        const locked = offline || active || !!state.blocked_by;
        if (active && state.snapshot?.parameters && shownSession !== state.log_name) {
            showWorkstationParameters(state.snapshot.model, state.snapshot.parameters);
            shownSession = state.log_name;
        }
        const mapping = state.state === "running" && ["map", "map_imu"].includes(state.mode);
        element("modeStartMap").disabled = locked || !parametersReady;
        element("modeStartNav").disabled = locked || !parametersReady;
        element("modeSave").disabled = offline || !mapping;
        element("modeStop").disabled = offline || !active || state.state === "stopping" || state.mode === "rtabmap";
        element("rtabmapStart").disabled = locked;
        element("rtabmapStop").disabled = offline || !active || state.state === "stopping" || state.mode !== "rtabmap";
        element("rtabmapSettings").disabled = locked;
        if (active && state.mode === "rtabmap" && state.snapshot && rtabmapShownSession !== state.log_name) {
            element("rtabmapBox").value = state.snapshot.distrobox;
            element("rtabmapSession").value = state.snapshot.session;
            element("rtabmapCamera").value = state.snapshot.camera_profile;
            element("rtabmapOdometry").value = state.snapshot.odometry_mode;
            element("rtabmapTransport").value = state.snapshot.image_transport || "raw";
            rtabmapShownSession = state.log_name;
        }
        element("modeParameters").disabled = locked || !parametersReady;
        element("modeSaveParameters").disabled = locked || !parametersReady;
        element("modeReloadParameters").disabled = locked;
        const target = state.snapshot
            ? ` · ${state.snapshot.namespace} · domain ${state.snapshot.domain_id} · ${state.snapshot.model}`
            : "";
        const blocked = state.blocked_by;
        const owner = blocked?.owner ? blocked.owner.name : "the active deployment profile";
        element("modeStatus").textContent = blocked
            ? `Unavailable: ${owner} owns the workstation mode (${blocked.mode} · ${blocked.state}). Stop it there first.`
            : `${state.state}${state.mode ? " · " + state.mode : ""}${target}${state.warning ? " · " + state.warning : ""}`;
        element("rtabmapStatus").textContent = element("modeStatus").textContent;
        const log = element("modeLog");
        const follow = log.scrollHeight - log.scrollTop - log.clientHeight <= 2;
        log.textContent = state.log || "";
        if (follow) log.scrollTop = log.scrollHeight;
        element("modeLogMessage").textContent = state.log_name
            ? `Session log: ${state.log_name}. The console shows only the most recent output.`
            : "Each mode session is automatically saved on this workstation.";
        const rtabmapLog = element("rtabmapLog");
        const rtabmapFollow = rtabmapLog.scrollHeight - rtabmapLog.scrollTop - rtabmapLog.clientHeight <= 2;
        rtabmapLog.textContent = state.mode === "rtabmap" ? state.log || "" : "";
        if (rtabmapFollow) rtabmapLog.scrollTop = rtabmapLog.scrollHeight;
        element("rtabmapLogMessage").textContent = state.mode === "rtabmap" && state.log_name
            ? `Session log: ${state.log_name}. The console shows only the most recent output.`
            : "Session output is automatically saved on this workstation.";
        element("rtabmapDatabase").textContent = state.mode === "rtabmap" && state.snapshot?.database_path
            ? `Database: ${state.snapshot.database_path}` : "";
        if (wasActive && !active) refreshWorkstationLogs();
    }

    async function pollWorkstationMode() {
        if (busy) return;
        const request = ++requests;
        try {
            const state = await api(`${robot.base}/modes`);
            if (request === requests) renderWorkstationMode(state);
        } catch (error) {
            if (request !== requests) return;
            element("modeStatus").textContent = `Status unavailable: ${error.message}`;
            element("rtabmapStatus").textContent = `Status unavailable: ${error.message}`;
            element("rtabmapStart").disabled = true;
            element("rtabmapStop").disabled = true;
        }
    }

    function openRtabmap() {
        refreshWorkstationLogs();
        return pollWorkstationMode();
    }

    function openWorkstationModes() {
        refreshWorkstationMaps();
        refreshWorkstationLogs();
        if (!parametersReady) loadWorkstationParameters();
        return pollWorkstationMode();
    }

    async function loadWorkstationParameters() {
        try {
            const result = await api(`${robot.base}/modes/parameters`);
            const active = ["starting", "running", "stopping"].includes(current.state);
            if (active && current.snapshot?.parameters) {
                showWorkstationParameters(current.snapshot.model, current.snapshot.parameters);
            } else {
                showWorkstationParameters(result.model, result.parameters);
            }
        } catch (error) {
            parametersReady = false;
            element("modeParametersStatus").textContent = `Could not load parameters: ${error.message}`;
        }
        renderWorkstationMode(current);
    }

    async function saveWorkstationParameters() {
        await workstationAction(async () => {
            const result = await api(`${robot.base}/modes/parameters`, J("PUT", {
                model: parameterModel,
                parameters: readWorkstationParameters(),
            }));
            showWorkstationParameters(result.model, result.parameters);
            element("modeMessage").textContent = "Parameters saved for the next mode.";
        });
    }

    function previewWorkstationMap() {
        const image = element("modeMapPreview"), name = element("modeMap").value;
        image.hidden = true;
        if (!name) {
            image.removeAttribute("src");
            element("modePreviewStatus").textContent = "Select a saved map to preview it.";
            return;
        }
        element("modePreviewStatus").textContent = `Loading preview for ${name}…`;
        image.src = `/api/maps/${encodeURIComponent(name)}/preview`;
    }

    function workstationPreviewLoaded() {
        element("modeMapPreview").hidden = false;
        element("modePreviewStatus").textContent = `Saved map: ${element("modeMap").value}`;
    }

    function workstationPreviewFailed() {
        element("modeMapPreview").hidden = true;
        element("modePreviewStatus").textContent = "Could not load the selected map preview.";
    }

    async function refreshWorkstationLogs() {
        try {
            const logs = await api("/api/modes/logs");
            for (const prefix of ["mode", "rtabmap"]) {
                const list = element(`${prefix}Logs`);
                list.replaceChildren();
                for (const log of logs) {
                    const row = document.createElement("p"), link = document.createElement("a");
                    link.textContent = `${log.target ? log.target + " · " : ""}${log.name} (${log.bytes} bytes)`;
                    link.href = `/api/modes/logs/${encodeURIComponent(log.name)}`;
                    link.download = log.name;
                    link.style.color = "var(--accent)";
                    row.append(link);
                    list.append(row);
                }
                element(`${prefix}LogsStatus`).textContent = logs.length
                    ? "Newest 100 logs from all robots shown. An active session's download may be incomplete."
                    : "No saved mode logs yet.";
            }
        } catch (error) {
            element("modeLogsStatus").textContent = `Could not load mode logs: ${error.message}`;
            element("rtabmapLogsStatus").textContent = `Could not load mode logs: ${error.message}`;
        }
    }

    async function refreshWorkstationMaps() {
        try {
            const result = await api("/api/maps");
            const select = element("modeMap"), selected = select.value;
            select.replaceChildren();
            const placeholder = document.createElement("option");
            placeholder.value = "";
            placeholder.textContent = "Select a saved map";
            select.append(placeholder);
            for (const name of result.maps) {
                const option = document.createElement("option");
                option.value = name;
                option.textContent = name;
                select.append(option);
            }
            select.value = result.maps.includes(selected) ? selected : "";
            element("modeMapsPath").textContent = `Maps: ${result.directory} · shared by all robots`;
            previewWorkstationMap();
        } catch (error) {
            element("modeMessage").textContent = error.message;
        }
    }

    async function workstationAction(action, messageId = "modeMessage") {
        busy = true;
        requests++;
        renderWorkstationMode(current);
        element(messageId).textContent = "";
        try {
            await action();
            renderWorkstationMode(await api(`${robot.base}/modes`));
        } catch (error) {
            element(messageId).textContent = error.message;
        } finally {
            busy = false;
            renderWorkstationMode(current);
        }
    }

    async function startWorkstationMode(mode) {
        await workstationAction(async () => {
            const body = {
                mode: mode === "map" && element("modeImu").checked ? "map_imu" : mode,
                distrobox: element("modeBox").value,
                map: element("modeMap").value,
                bench_ack: element("modeBench").checked,
                parameter_model: parameterModel,
                parameters: readWorkstationParameters(),
            };
            await api(`${robot.base}/modes/start`, J("POST", body));
        });
    }

    async function stopWorkstationMode() {
        await workstationAction(() => api(`${robot.base}/modes/stop`, {method: "POST"}));
    }

    async function startRtabmap() {
        await workstationAction(() => api(`${robot.base}/modes/start`, J("POST", {
            mode: "rtabmap",
            distrobox: element("rtabmapBox").value,
            session: element("rtabmapSession").value,
            camera_profile: element("rtabmapCamera").value,
            odometry_mode: element("rtabmapOdometry").value,
            image_transport: element("rtabmapTransport").value,
        })), "rtabmapMessage");
    }

    async function stopRtabmap() {
        await workstationAction(
            () => api(`${robot.base}/modes/rtabmap/stop`, {method: "POST"}),
            "rtabmapMessage"
        );
    }

    async function saveWorkstationMap() {
        await workstationAction(async () => {
            const result = await api(`${robot.base}/maps`, J("POST", {name: element("modeMapName").value}));
            await refreshWorkstationMaps();
            element("modeMap").value = result.name;
            previewWorkstationMap();
            element("modeMessage").textContent = `Saved ${result.path}`;
        });
    }

    return {
        loadWorkstationParameters, openRtabmap, openWorkstationModes, pollWorkstationMode,
        previewWorkstationMap, refreshWorkstationLogs, refreshWorkstationMaps,
        renderWorkstationMode, rerender: () => renderWorkstationMode(current),
        saveWorkstationMap, saveWorkstationParameters, startRtabmap, startWorkstationMode,
        stopRtabmap, stopWorkstationMode, workstationPreviewFailed, workstationPreviewLoaded,
        workstationProgressWarning,
    };
}
