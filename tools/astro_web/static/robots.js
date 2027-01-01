const ROBOT_VIEWS = {
    robot: "Telemetry", serial: "Serial", container: "ROS Logs",
    ros: "ROS 2", modes: "Modes", rtabmap: "RTAB-Map",
};
const ROBOT_STATES = {
    connected: "Connected", unavailable: "Unavailable", disconnected: "Disconnected",
};
// Controls that stay usable after a robot disconnects, for reading what it left behind.
const OFFLINE_ACTIONS = new Set([
    "closeRobot", "reconnectRobot", "clearSerial", "clearContainerLogs",
    "refreshSerialLogs", "refreshContainerLogs", "refreshWorkstationLogs",
]);
const robots = new Map();
let selectedRobot = null;
let robotChannel = null;
let robotListRequest = 0;
let otherRobotSessions = [];
let consoleExiting = false;

const robotTarget = robot => `${robot.settings.user}@${robot.settings.host}`;
const renderedKeys = new Map();

// Polling must not rebuild unchanged controls: that drops focus, clicks and open menus.
function replaceWhenChanged(id, key, build) {
    const text = JSON.stringify(key);
    if (renderedKeys.get(id) === text) return;
    renderedKeys.set(id, text);
    $(id).replaceChildren(...build());
}

const modeLabel = mode => `${mode.mode} · ${mode.state}`;

function createRobot(info) {
    const elements = new Map(), requests = {};
    const robot = {
        id: info.id, name: info.name, settings: info.settings, clientId: info.client_id,
        mode: info.mode, base: `/api/robots/${info.id}`, addedAt: robotListRequest,
        state: "connected", detail: "", view: "robot", topic: "", runningModel: null, elements,
        element: id => elements.get(id),
        // Returns a check that turns false once a newer request of the same kind starts.
        latest(kind) {
            const request = requests[kind] = (requests[kind] || 0) + 1;
            return () => requests[kind] === request && robot.state !== "disconnected";
        },
    };
    robot.monitors = createRobotMonitors(robot);
    robot.workstation = createWorkstation(robot);
    return robot;
}

function robotActions(robot) {
    const {serial, container} = robot.monitors, workstation = robot.workstation;
    return {
        ...workstation,
        status: () => refreshRobot(robot), rosLoad: () => loadRobotGraph(robot),
        queryTopic: mode => queryRobotTopic(robot, mode),
        startSerial: serial.start, stopSerial: serial.stop, clearSerial: serial.clear,
        refreshSerialLogs: serial.refreshLogs,
        startContainerLogs: container.start, stopContainerLogs: container.stop,
        clearContainerLogs: container.clear, refreshContainerLogs: container.refreshLogs,
        showView: view => showRobotView(robot, view),
        disconnectRobot: () => disconnectRobot(robot),
        closeRobot: () => removeRobot(robot), reconnectRobot: () => reconnectRobot(robot),
    };
}

// Each robot gets its own copy of the page, so late responses cannot reach another tab.
function buildRobotPanel(robot) {
    const root = $("robotTemplate").content.firstElementChild.cloneNode(true);
    const actions = robotActions(robot);
    for (const element of root.querySelectorAll("*")) {
        if (element.id) {
            robot.elements.set(element.id, element);
            element.id = `${element.id}-${robot.id}`;
        }
        if (element.htmlFor) element.htmlFor = `${element.htmlFor}-${robot.id}`;
        for (const type of ["click", "change", "input", "load", "error"]) {
            const action = element.dataset?.[type];
            if (!action) continue;
            const [name, argument] = action.split(":");
            element.addEventListener(type, () => {
                if (robot.state !== "disconnected" || OFFLINE_ACTIONS.has(name) || name === "showView")
                    actions[name](argument);
            });
        }
    }
    robot.root = root;
    root.id = `robotPanel-${robot.id}`;
    root.setAttribute("aria-labelledby", `robotTab-${robot.id}`);
    robot.element("robotTitle").textContent = robot.name;
    robot.element("robotSubtitle").textContent =
        `${robotTarget(robot)} · ${robot.settings.model} · ${robot.settings.namespace} · ROS domain ${robot.settings.domain_id}`;
    robot.element("serialDevice").value = robot.settings.firmware_device;
    $("robotPanels").append(root);
}

function robotWarnings(robot) {
    const warnings = [];
    if (robot.runningModel && robot.runningModel !== robot.settings.model)
        warnings.push(`The running container is configured as ${robot.runningModel}, but this connection uses ${robot.settings.model}. Check the target before starting a mode.`);
    for (const other of robots.values()) {
        if (other !== robot && other.state !== "disconnected" &&
            other.settings.namespace === robot.settings.namespace &&
            other.settings.domain_id === robot.settings.domain_id)
            warnings.push(`${other.name} uses the same namespace and ROS domain. Their topics, transforms and RTAB-Map databases can mix.`);
    }
    return warnings.join(" ");
}

function renderRobots() {
    const tabs = [...robots.values()];
    replaceWhenChanged("robotTabs", [selectedRobot, tabs.map(robot =>
        [robot.id, robot.state, robot.mode])], () => tabs.map(robot => {
        const button = document.createElement("button");
        button.id = `robotTab-${robot.id}`;
        button.className = `robot-tab state-${robot.state}`;
        button.setAttribute("role", "tab");
        button.setAttribute("aria-selected", String(robot.id === selectedRobot));
        button.setAttribute("aria-controls", `robotPanel-${robot.id}`);
        const name = document.createElement("strong"), detail = document.createElement("small");
        name.textContent = robot.name;
        detail.textContent = `${robot.settings.host} · ${ROBOT_STATES[robot.state]}${robot.mode ? " · " + modeLabel(robot.mode) : ""}`;
        button.append(name, detail);
        button.addEventListener("click", () => selectRobot(robot.id));
        return button;
    }));
    for (const robot of robots.values()) {
        const offline = robot.state === "disconnected";
        robot.root.hidden = robot.id !== selectedRobot;
        robot.element("robotState").textContent =
            ROBOT_STATES[robot.state] + (robot.detail ? `: ${robot.detail}` : "");
        robot.element("robotState").className = `robot-state state-${robot.state}`;
        const warning = robotWarnings(robot);
        robot.element("robotWarning").hidden = !warning;
        robot.element("robotWarning").textContent = warning;
        robot.element("disconnectButton").hidden = offline;
        robot.element("disconnectButton").disabled = !!robot.mode;
        robot.element("disconnectButton").title = robot.mode
            ? "Stop this robot's workstation mode first" : "";
        robot.element("reconnectButton").hidden = robot.element("closeButton").hidden = !offline;
        robot.element("lifecycleNotice").textContent = robot.mode
            ? `${modeLabel(robot.mode)} keeps running on this workstation if you close or reload this page; reattach to this robot afterwards. Its log viewers stop. Stop the mode before disconnecting.`
            : "Closing or reloading this page stops this robot's log viewers and releases the connection; reconnect afterwards. Cleanup is best effort and may be delayed.";
    }
    const connected = [...robots.values()].filter(robot => robot.state !== "disconnected").length;
    $("robotEmpty").hidden = robots.size > 0;
    $("conn").textContent = connected
        ? `${connected} robot${connected === 1 ? "" : "s"} connected` : "No robots connected";
    renderOtherSessions();
    renderDiagnosticSources();
}

function renderOtherSessions() {
    $("otherRobots").hidden = !otherRobotSessions.length;
    replaceWhenChanged("otherRobotList", otherRobotSessions, () => otherRobotSessions.map(session => {
        const row = document.createElement("div"), label = document.createElement("span");
        row.className = "toolbar";
        label.textContent = `${session.name} · ${session.settings.host} · ` + (session.mode
            ? `Retained: ${modeLabel(session.mode)}`
            : session.client_id ? "Open in another console page" : "Not open in any page");
        const attach = document.createElement("button"), close = document.createElement("button");
        attach.className = close.className = "btn alt";
        attach.textContent = "Reattach";
        attach.addEventListener("click", () => attachRobot(session));
        close.textContent = "Disconnect";
        close.disabled = !!session.mode;
        close.title = session.mode ? "Reattach and stop the mode first" : "";
        close.addEventListener("click", () => closeOtherSession(session));
        row.append(label, attach, close);
        return row;
    }));
}

function selectRobot(id) {
    selectedRobot = id;
    renderRobots();
    const robot = robots.get(id);
    if (robot) showRobotView(robot, robot.view);
}

function showRobotView(robot, view) {
    const changed = robot.view !== view;
    robot.view = view;
    for (const name in ROBOT_VIEWS) {
        robot.element(`view_${name}`).hidden = name !== view;
        robot.element(`tab_${name}`).classList.toggle("on", name === view);
    }
    robot.monitors[view]?.shown();
    if (robot.state === "disconnected") return;
    if (view === "serial" || view === "container") robot.monitors[view].refreshLogs();
    if (view === "ros" && changed) loadRobotGraph(robot);
    if (view === "modes") robot.workstation.openWorkstationModes();
    if (view === "rtabmap") robot.workstation.openRtabmap();
}

function addRobot(info) {
    const previous = robots.get(info.id);
    if (previous) removeRobot(previous);
    const robot = createRobot(info);
    buildRobotPanel(robot);
    robots.set(robot.id, robot);
    otherRobotSessions = otherRobotSessions.filter(session => session.id !== robot.id);
    if (robot.mode) robot.view = robot.mode.mode === "rtabmap" ? "rtabmap" : "modes";
    selectRobot(robot.id);
    refreshRobot(robot);
    return robot;
}

function removeRobot(robot) {
    robot.state = "disconnected";
    robots.delete(robot.id);
    robot.root.remove();
    if (selectedRobot === robot.id) selectRobot(robots.keys().next().value ?? null);
    else renderRobots();
}

function loseRobot(robot, reason) {
    if (robot.state === "disconnected") return;
    robot.state = "disconnected";
    robot.detail = reason;
    robot.mode = null;
    for (const monitor of Object.values(robot.monitors)) monitor.lost(reason);
    robot.workstation.rerender();
    renderRobots();
}

function openRobotChannel() {
    if (!robotChannel) {
        const channel = {controller: new AbortController()};
        robotChannel = channel;
        channel.ready = new Promise((resolve, reject) => {
            readRobotChannel(channel, resolve).catch(error => error).then(error => {
                if (robotChannel === channel) robotChannel = null;
                reject(Error(`Console connection failed${error ? ": " + error.message : ""}`));
                for (const robot of [...robots.values()])
                    if (robot.clientId === channel.id) loseRobot(robot, "Console connection lost");
            });
        });
        channel.ready.catch(() => {});
    }
    return robotChannel.ready;
}

async function readRobotChannel(channel, ready) {
    const response = await fetch("/api/robots/events", {signal: channel.controller.signal});
    if (!response.ok) throw Error(`HTTP ${response.status}`);
    const reader = response.body.getReader(), decoder = new TextDecoder();
    let pending = "";
    while (true) {
        const {value, done} = await reader.read();
        if (done) return;
        pending += decoder.decode(value, {stream: true});
        const lines = pending.split("\n");
        pending = lines.pop();
        for (const line of lines) {
            const event = JSON.parse(line);
            if (event.type === "ready") {
                channel.id = event.client_id;
                ready(channel.id);
            } else if (event.type !== "ping") {
                robots.get(event.robot)?.monitors[event.viewer].message(event);
            }
        }
    }
}

const connectionAttempts = new Map();

async function openRobot(label, request) {
    for (const [key, attempt] of connectionAttempts) {
        if (key !== label && attempt.className !== "err") continue;
        attempt.remove();
        connectionAttempts.delete(key);
    }
    const message = document.createElement("p");
    message.className = "msg";
    message.textContent = `Connecting to ${label}…`;
    connectionAttempts.set(label, message);
    $("robotAttempts").append(message);
    try {
        if (typeof createRobotMonitors !== "function" || typeof createWorkstation !== "function")
            throw Error("Console scripts are outdated or failed to load. Hard-reload this page; if the error persists, check the console server.");
        const info = await request(await openRobotChannel());
        const robot = addRobot(info);
        if (info.cleanup_errors?.length) {
            message.textContent = `${label}: connected, but previous viewer cleanup reported: ${info.cleanup_errors.join("; ")}`;
        } else {
            message.remove();
            if (connectionAttempts.get(label) === message) connectionAttempts.delete(label);
        }
        return robot;
    } catch (error) {
        message.className = "err";
        message.textContent = `${label}: ${error.message}`;
        refreshRobotSessions();
        return null;
    }
}

function connectRobot(label, body) {
    return openRobot(label, clientId => api("/api/robots", J("POST", {...body, client_id: clientId})));
}

function connectSavedRobot() {
    const profile = profiles.find(item => item.id === $("robotProfile").value);
    if (!profile) {
        $("robotFormMessage").textContent = "Select a saved profile";
        return;
    }
    $("robotFormMessage").textContent = "";
    return connectRobot(`${profile.name} (${profile.settings.host})`, {profile_id: profile.id});
}

function connectManualRobot() {
    const value = id => $(`manual_${id}`).value.trim();
    const settings = Object.fromEntries(
        ["host", "user", "model", "namespace", "firmware_device"].map(key => [key, value(key)]));
    const domain = value("domain_id");
    const missing = [["name", "name"], ["host", "host"], ["user", "SSH user"], ["namespace", "namespace"]]
        .filter(([key]) => !value(key)).map(([, label]) => label);
    if (!/^\d+$/.test(domain)) missing.push("ROS domain");
    $("robotFormMessage").textContent = missing.length ? `Enter a valid ${missing.join(", ")}` : "";
    if (missing.length) return;
    return connectRobot(`${value("name")} (${settings.host})`,
        {name: value("name"), settings: {...settings, domain_id: Number(domain)}});
}

function reconnectRobot(robot) {
    return connectRobot(`${robot.name} (${robot.settings.host})`,
        {name: robot.name, settings: robot.settings}).then(added => { if (added) removeRobot(robot); });
}

function attachRobot(session) {
    return openRobot(`${session.name} (${session.settings.host})`, clientId =>
        api(`/api/robots/${session.id}/attach`, J("POST", {client_id: clientId})));
}

async function closeOtherSession(session) {
    if (session.client_id && !confirm(`${session.name} is open in another console page. Disconnect it there?`)) return;
    try {
        const result = await api(`/api/robots/${session.id}`, {method: "DELETE"});
        reportDisconnect(session.name, result);
    } catch (error) {
        $("robotFormMessage").textContent = error.message;
    }
    return refreshRobotSessions();
}

function reportDisconnect(name, result) {
    $("robotFormMessage").textContent = result.cleanup_errors.length
        ? `${name} disconnected, but cleanup reported: ${result.cleanup_errors.join("; ")}`
        : `${name} disconnected`;
}

async function disconnectRobot(robot) {
    robot.element("robotMessage").textContent = "Disconnecting…";
    try {
        const result = await api(robot.base, {method: "DELETE"});
        removeRobot(robot);
        reportDisconnect(robot.name, result);
    } catch (error) {
        robot.element("robotMessage").textContent = error.message;
    }
}

async function refreshRobotSessions() {
    const request = ++robotListRequest;
    let sessions;
    try {
        sessions = await api("/api/robots");
    } catch (error) {
        if (request === robotListRequest)
            $("robotSessionsMessage").textContent = `Could not check robot connections: ${error.message}`;
        return;
    }
    if (request !== robotListRequest) return;
    $("robotSessionsMessage").textContent = "";
    for (const robot of robots.values()) {
        // A list requested before this robot was added says nothing about it.
        if (robot.state === "disconnected" || robot.addedAt >= request) continue;
        const session = sessions.find(item => item.id === robot.id);
        if (!session) loseRobot(robot, "The console no longer has this connection");
        else if (session.client_id !== robot.clientId) loseRobot(robot, "Opened in another console page");
        else robot.mode = session.mode;
    }
    otherRobotSessions = sessions.filter(session =>
        (robots.get(session.id)?.state ?? "disconnected") === "disconnected");
    renderRobots();
}

function refreshRobot(robot) {
    return Promise.all([refreshRobotStatus(robot), refreshRobotVersions(robot)]);
}

function refreshRobots() {
    for (const robot of robots.values()) if (robot.state !== "disconnected") refreshRobot(robot);
}

async function refreshRobotStatus(robot) {
    const current = robot.latest("status");
    const gigabytes = n => (n / 1e9).toFixed(1) + " GB";
    const metric = (label, percent, text) => `<div class="metric"><label>${label}</label><strong>${escapeDiagnostic(text)}</strong><div class="bar"><i style="width:${Number(percent)}%"></i></div></div>`;
    try {
        const s = await api(`${robot.base}/status`);
        if (!current()) return;
        robot.element("stats").innerHTML =
            metric("CPU load", s.cpu_pct, s.load.join(" / ")) +
            metric("Disk /", parseInt(s.disk.pct), `${gigabytes(s.disk.used)} used`) +
            metric("Memory", Math.round(100 * s.mem.used / s.mem.total), `${gigabytes(s.mem.used)} / ${gigabytes(s.mem.total)}`) +
            `<div class="metric"><label>Temperature / uptime</label><strong>${escapeDiagnostic(s.temp_c ?? "?")} °C</strong><span class="msg">${escapeDiagnostic(s.uptime)}</span></div>`;
        robot.element("statusMessage").textContent = `Updated ${new Date().toLocaleTimeString()}`;
        robot.state = "connected";
        robot.detail = "SSH reachable";
    } catch (error) {
        if (!current()) return;
        robot.element("stats").replaceChildren();
        robot.element("statusMessage").textContent = error.message;
        robot.state = "unavailable";
        robot.detail = error.message;
    }
    renderRobots();
}

function showVersion(robot, id, label, result) {
    const element = robot.element(id);
    element.textContent = label + ": " + (result.version ?? "unknown");
    element.title = result.detail || "Running version";
}

function showModel(robot, result) {
    const detail = result.detail || "Model configured in the running robot container";
    robot.runningModel = result.value;
    robot.element("robotModel").textContent = "Model: " + (result.value ?? "unknown");
    robot.element("robotModel").title = detail;
    robot.element("identifiedModel").textContent = result.value
        ? "Configured in running container: " + result.value : "Model unknown";
    robot.element("identifiedModel").title = detail;
    showHardwareImage(robot.element("identifiedModelImage"),
        Object.hasOwn(MODEL_IMAGES, result.value) ? MODEL_IMAGES[result.value] : null);
}

async function refreshRobotVersions(robot) {
    const current = robot.latest("versions");
    let versions;
    try {
        versions = await api(`${robot.base}/versions`);
    } catch (error) {
        const unknown = {version: null, value: null, detail: error.message};
        versions = {pi: unknown, rak: unknown, model: unknown};
    }
    if (!current()) return;
    showModel(robot, versions.model);
    showVersion(robot, "piVersion", "Pi", versions.pi);
    showVersion(robot, "rakVersion", "RAK", versions.rak);
    const problems = [["Model", versions.model], ["Pi", versions.pi], ["RAK", versions.rak]]
        .filter(([, result]) => result.detail).map(([label, result]) => `${label}: ${result.detail}`);
    robot.element("versionMessage").textContent = problems.join(" · ");
    renderRobots();
}

function graphRow(cells) {
    const row = document.createElement("tr");
    for (const text of cells) {
        const cell = document.createElement("td");
        cell.textContent = text;
        row.append(cell);
    }
    return row;
}

async function loadRobotGraph(robot) {
    const current = robot.latest("graph");
    robot.element("graphMessage").textContent = "Loading…";
    try {
        const [nodes, topics] = await Promise.all([
            api(`${robot.base}/ros/nodes`), api(`${robot.base}/ros/topics`)]);
        if (!current()) return;
        robot.element("nodes").replaceChildren(...nodes.map(node => graphRow([node])));
        robot.element("topics").replaceChildren(...topics.map(topic => {
            const row = graphRow([topic.name, topic.type]);
            row.className = "pick";
            row.addEventListener("click", () => {
                robot.topic = topic.name;
                robot.element("topicName").textContent = topic.name;
                queryRobotTopic(robot, "info");
            });
            return row;
        }));
        robot.element("graphMessage").textContent = `${nodes.length} nodes · ${topics.length} topics`;
    } catch (error) {
        if (current()) robot.element("graphMessage").textContent = error.message;
    }
}

async function queryRobotTopic(robot, mode) {
    if (!robot.topic || robot.state === "disconnected") return;
    const current = robot.latest("topic"), output = robot.element("topicOutput");
    output.textContent = "Running…";
    try {
        const result = await api(`${robot.base}/ros/topic?mode=${mode}&name=${encodeURIComponent(robot.topic)}`);
        if (current()) output.textContent = result.text || "(no output)";
    } catch (error) {
        if (current()) output.textContent = error.message;
    }
}

function renderRobotProfiles() {
    const select = $("robotProfile"), selected = select.value;
    select.replaceChildren(new Option("Select a saved profile", ""), ...profiles.map(profile =>
        new Option(`${profile.name} · ${profile.settings.model} · ${profile.settings.namespace} · ${profile.settings.host}`, profile.id)));
    select.value = profiles.some(profile => profile.id === selected) ? selected : "";
}

async function pollRobotMode() {
    const robot = robots.get(selectedRobot);
    if (robot && robot.state !== "disconnected" && ["modes", "rtabmap"].includes(robot.view))
        await robot.workstation.pollWorkstationMode();
    setTimeout(pollRobotMode, 1000);
}

async function pollRobotSessions() {
    await refreshRobotSessions();
    setTimeout(pollRobotSessions, 3000);
}

async function startRobots() {
    let model = $("manual_model").value;
    $("manual_model").addEventListener("change", event => {
        const namespace = $("manual_namespace");
        namespace.value = namespaceAfterModelChange(namespace.value, model, event.target.value);
        model = event.target.value;
    });
    await pollRobotSessions();
    if (otherRobotSessions.length) tab("robots");
    pollRobotMode();
    setInterval(refreshRobots, 30000);
}

function leaveRobots() {
    consoleExiting = true;
    robotChannel?.controller.abort();
}

// Browsers show their own generic text here; the panel explains what is lost.
window.addEventListener("beforeunload", event => {
    if (consoleExiting || ![...robots.values()].some(robot => robot.state !== "disconnected")) return;
    event.preventDefault();
    event.returnValue = "";
});
// The backend releases this page's robots when the stream closes.
window.addEventListener("pagehide", () => robotChannel?.controller.abort());
window.addEventListener("pageshow", event => { if (event.persisted) location.reload(); });
