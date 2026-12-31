let workstationPoll = null;
let workstationBusy = false;
let workstationState = {state: "idle"};
let workstationParametersReady = false;
let workstationParameterModel = null;
let workstationShownSession = null;
let rtabmapShownSession = null;
const workstationParameterKeys = [
    "linear_speed", "angular_speed", "linear_accel", "angular_accel",
    "progress_distance", "progress_time", "goal_distance", "goal_angle",
    "map_resolution", "map_publish_period",
];

function showWorkstationParameters(model, parameters) {
    for (const key of workstationParameterKeys) $(`param_${key}`).value = parameters[key];
    workstationParameterModel = model;
    workstationParametersReady = true;
    $("modeParametersStatus").textContent = `Parameters for ${model}`;
    workstationProgressWarning();
}

function workstationProgressWarning() {
    const speed = Number($("param_linear_speed").value);
    const distance = Number($("param_progress_distance").value);
    const time = Number($("param_progress_time").value);
    $("modeProgressWarning").textContent =
        speed > 0 && distance > 0 && time > 0 && distance > speed * time
            ? "Progress distance exceeds the maximum straight-line distance at this speed and time. Nav2 may repeatedly report failure to make progress."
            : "";
}

function readWorkstationParameters() {
    const parameters = {};
    for (const key of workstationParameterKeys) {
        const value = String($(`param_${key}`).value).trim();
        const number = Number(value);
        if (!value || !Number.isFinite(number) || number <= 0)
            throw Error(`${key} must be a positive finite number`);
        parameters[key] = number;
    }
    return parameters;
}

function renderWorkstationMode(state) {
    const wasActive = ["starting", "running", "stopping"].includes(workstationState.state);
    workstationState = state;
    const active = ["starting", "running", "stopping"].includes(state.state);
    if (active && state.snapshot?.parameters && workstationShownSession !== state.log_name) {
        showWorkstationParameters(state.snapshot.model, state.snapshot.parameters);
        workstationShownSession = state.log_name;
    }
    const mapping = state.state === "running" && ["map", "map_imu"].includes(state.mode);
    $("modeStartMap").disabled = workstationBusy || active || !workstationParametersReady;
    $("modeStartNav").disabled = workstationBusy || active || !workstationParametersReady;
    $("modeSave").disabled = workstationBusy || !mapping;
    $("modeStop").disabled = workstationBusy || !active || state.state === "stopping" || state.mode === "rtabmap";
    $("rtabmapStart").disabled = workstationBusy || active;
    $("rtabmapStop").disabled = workstationBusy || !active || state.state === "stopping" || state.mode !== "rtabmap";
    $("rtabmapSettings").disabled = workstationBusy || active;
    if (active && state.mode === "rtabmap" && state.snapshot && rtabmapShownSession !== state.log_name) {
        $("rtabmapBox").value = state.snapshot.distrobox;
        $("rtabmapSession").value = state.snapshot.session;
        $("rtabmapCamera").value = state.snapshot.camera_profile;
        $("rtabmapOdometry").value = state.snapshot.odometry_mode;
        $("rtabmapTransport").value = state.snapshot.image_transport || "raw";
        rtabmapShownSession = state.log_name;
    }
    $("modeParameters").disabled = workstationBusy || active || !workstationParametersReady;
    $("modeSaveParameters").disabled = workstationBusy || active || !workstationParametersReady;
    $("modeReloadParameters").disabled = workstationBusy || active;
    const target = state.snapshot
        ? ` · ${state.snapshot.namespace} · domain ${state.snapshot.domain_id} · ${state.snapshot.model}`
        : "";
    $("modeStatus").textContent = `${state.state}${state.mode ? " · " + state.mode : ""}${target}${state.warning ? " · " + state.warning : ""}`;
    $("rtabmapStatus").textContent = $("modeStatus").textContent;
    const log = $("modeLog");
    const follow = log.scrollHeight - log.scrollTop - log.clientHeight <= 2;
    log.textContent = state.log || "";
    if (follow) log.scrollTop = log.scrollHeight;
    $("modeLogMessage").textContent = state.log_name
        ? `Session log: ${state.log_name}. The console shows only the most recent output.`
        : "Each mode session is automatically saved on this workstation.";
    const rtabmapLog = $("rtabmapLog");
    const rtabmapFollow = rtabmapLog.scrollHeight - rtabmapLog.scrollTop - rtabmapLog.clientHeight <= 2;
    rtabmapLog.textContent = state.mode === "rtabmap" ? state.log || "" : "";
    if (rtabmapFollow) rtabmapLog.scrollTop = rtabmapLog.scrollHeight;
    $("rtabmapLogMessage").textContent = state.mode === "rtabmap" && state.log_name
        ? `Session log: ${state.log_name}. The console shows only the most recent output.`
        : "Session output is automatically saved on this workstation.";
    $("rtabmapDatabase").textContent = state.mode === "rtabmap" && state.snapshot?.database_path
        ? `Database: ${state.snapshot.database_path}` : "";
    if (wasActive && !active) refreshWorkstationLogs();
}

async function pollWorkstationMode() {
    try {
        renderWorkstationMode(await api("/api/modes"));
    } catch (error) {
        $("modeStatus").textContent = `Status unavailable: ${error.message}`;
        $("rtabmapStatus").textContent = `Status unavailable: ${error.message}`;
        $("rtabmapStart").disabled = true;
        $("rtabmapStop").disabled = true;
    } finally {
        workstationPoll = setTimeout(pollWorkstationMode, 1000);
    }
}

function openRtabmap() {
    refreshWorkstationLogs();
    if (!workstationPoll) {
        workstationPoll = true;
        pollWorkstationMode();
    }
}

function openWorkstationModes() {
    refreshWorkstationMaps();
    refreshWorkstationLogs();
    if (!workstationPoll) {
        workstationPoll = true;
        pollWorkstationMode();
    }
    if (!workstationParametersReady) loadWorkstationParameters();
}

async function loadWorkstationParameters() {
    try {
        const result = await api("/api/modes/parameters");
        const active = ["starting", "running", "stopping"].includes(workstationState.state);
        if (active && workstationState.snapshot?.parameters) {
            showWorkstationParameters(workstationState.snapshot.model, workstationState.snapshot.parameters);
        } else {
            showWorkstationParameters(result.model, result.parameters);
        }
    } catch (error) {
        workstationParametersReady = false;
        $("modeParametersStatus").textContent = `Could not load parameters: ${error.message}`;
    }
    renderWorkstationMode(workstationState);
}

async function saveWorkstationParameters() {
    await workstationAction(async () => {
        const result = await api("/api/modes/parameters", J("PUT", {
            model: workstationParameterModel,
            parameters: readWorkstationParameters(),
        }));
        showWorkstationParameters(result.model, result.parameters);
        $("modeMessage").textContent = "Parameters saved for the next mode.";
    });
}

function previewWorkstationMap() {
    const image = $("modeMapPreview"), name = $("modeMap").value;
    image.hidden = true;
    if (!name) {
        image.removeAttribute("src");
        $("modePreviewStatus").textContent = "Select a saved map to preview it.";
        return;
    }
    $("modePreviewStatus").textContent = `Loading preview for ${name}…`;
    image.src = `/api/maps/${encodeURIComponent(name)}/preview`;
}

function workstationPreviewLoaded() {
    $("modeMapPreview").hidden = false;
    $("modePreviewStatus").textContent = `Saved map: ${$("modeMap").value}`;
}

function workstationPreviewFailed() {
    $("modeMapPreview").hidden = true;
    $("modePreviewStatus").textContent = "Could not load the selected map preview.";
}

async function refreshWorkstationLogs() {
    try {
        const logs = await api("/api/modes/logs");
        for (const prefix of ["mode", "rtabmap"]) {
            const list = $(`${prefix}Logs`);
            list.replaceChildren();
            for (const log of logs) {
                const row = document.createElement("p"), link = document.createElement("a");
                link.textContent = `${log.name} (${log.bytes} bytes)`;
                link.href = `/api/modes/logs/${encodeURIComponent(log.name)}`;
                link.download = log.name;
                link.style.color = "var(--accent)";
                row.append(link);
                list.append(row);
            }
            $(`${prefix}LogsStatus`).textContent = logs.length
                ? "Newest 100 logs shown. An active session's download may be incomplete."
                : "No saved mode logs yet.";
        }
    } catch (error) {
        $("modeLogsStatus").textContent = `Could not load mode logs: ${error.message}`;
        $("rtabmapLogsStatus").textContent = `Could not load mode logs: ${error.message}`;
    }
}

async function refreshWorkstationMaps() {
    try {
        const result = await api("/api/maps");
        const select = $("modeMap"), selected = select.value;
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
        $("modeMapsPath").textContent = `Maps: ${result.directory}`;
        previewWorkstationMap();
    } catch (error) {
        $("modeMessage").textContent = error.message;
    }
}

async function workstationAction(action, messageId = "modeMessage") {
    workstationBusy = true;
    renderWorkstationMode(workstationState);
    $(messageId).textContent = "";
    try {
        await action();
        renderWorkstationMode(await api("/api/modes"));
    } catch (error) {
        $(messageId).textContent = error.message;
    } finally {
        workstationBusy = false;
        renderWorkstationMode(workstationState);
    }
}

async function startWorkstationMode(mode) {
    await workstationAction(async () => {
        const body = {
            mode: mode === "map" && $("modeImu").checked ? "map_imu" : mode,
            distrobox: $("modeBox").value,
            map: $("modeMap").value,
            bench_ack: $("modeBench").checked,
            parameter_model: workstationParameterModel,
            parameters: readWorkstationParameters(),
        };
        await api("/api/modes/start", J("POST", body));
    });
}

async function stopWorkstationMode() {
    await workstationAction(() => api("/api/modes/stop", {method: "POST"}));
}

async function startRtabmap() {
    await workstationAction(() => api("/api/modes/start", J("POST", {
        mode: "rtabmap",
        distrobox: $("rtabmapBox").value,
        session: $("rtabmapSession").value,
        camera_profile: $("rtabmapCamera").value,
        odometry_mode: $("rtabmapOdometry").value,
        image_transport: $("rtabmapTransport").value,
    })), "rtabmapMessage");
}

async function stopRtabmap() {
    await workstationAction(
        () => api("/api/modes/rtabmap/stop", {method: "POST"}),
        "rtabmapMessage"
    );
}

async function saveWorkstationMap() {
    await workstationAction(async () => {
        const result = await api("/api/maps", J("POST", {name: $("modeMapName").value}));
        await refreshWorkstationMaps();
        $("modeMap").value = result.name;
        previewWorkstationMap();
        $("modeMessage").textContent = `Saved ${result.path}`;
    });
}
