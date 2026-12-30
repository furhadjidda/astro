let workstationPoll = null;
let workstationBusy = false;
let workstationState = {state: "idle"};

function renderWorkstationMode(state) {
    workstationState = state;
    const active = ["starting", "running", "stopping"].includes(state.state);
    const mapping = state.state === "running" && ["map", "map_imu"].includes(state.mode);
    $("modeStartMap").disabled = workstationBusy || active;
    $("modeStartNav").disabled = workstationBusy || active;
    $("modeSave").disabled = workstationBusy || !mapping;
    $("modeStop").disabled = workstationBusy || !active || state.state === "stopping";
    const target = state.snapshot
        ? ` · ${state.snapshot.namespace} · domain ${state.snapshot.domain_id} · ${state.snapshot.model}`
        : "";
    $("modeStatus").textContent = `${state.state}${state.mode ? " · " + state.mode : ""}${target}${state.warning ? " · " + state.warning : ""}`;
    const log = $("modeLog");
    const follow = log.scrollHeight - log.scrollTop - log.clientHeight <= 2;
    log.textContent = state.log || "";
    if (follow) log.scrollTop = log.scrollHeight;
}

async function pollWorkstationMode() {
    try {
        renderWorkstationMode(await api("/api/modes"));
    } catch (error) {
        $("modeStatus").textContent = `Status unavailable: ${error.message}`;
    } finally {
        workstationPoll = setTimeout(pollWorkstationMode, 1000);
    }
}

function openWorkstationModes() {
    refreshWorkstationMaps();
    if (!workstationPoll) {
        workstationPoll = true;
        pollWorkstationMode();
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
    } catch (error) {
        $("modeMessage").textContent = error.message;
    }
}

async function workstationAction(action) {
    workstationBusy = true;
    renderWorkstationMode(workstationState);
    $("modeMessage").textContent = "";
    try {
        await action();
        renderWorkstationMode(await api("/api/modes"));
    } catch (error) {
        $("modeMessage").textContent = error.message;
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
        };
        await api("/api/modes/start", J("POST", body));
    });
}

async function stopWorkstationMode() {
    await workstationAction(() => api("/api/modes/stop", {method: "POST"}));
}

async function saveWorkstationMap() {
    await workstationAction(async () => {
        const result = await api("/api/maps", J("POST", {name: $("modeMapName").value}));
        await refreshWorkstationMaps();
        $("modeMap").value = result.name;
        $("modeMessage").textContent = `Saved ${result.path}`;
    });
}
