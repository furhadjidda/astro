const diagnosticState = new Map();
let diagnosticEpoch = 0;
let diagnosticTimer = null;
let diagnosticRenderTimer = null;
let diagnosticSource = null;
let diagnosticSourceId = "deployment";
const diagnosticTargetKey = settings => JSON.stringify([settings.user, settings.host, settings.remote_dir]);

function diagnosticNamespace(name) {
    const [node, task] = name.split(": ", 2);
    if (task !== undefined) {
        const parts = node.replace(/^\/|\/$/g, "").split("/");
        return parts.length > 1 ? parts.slice(0, -1).join("/") : "Unassigned";
    }
    const direct = name.replace(/^\/|\/$/g, "");
    const match = direct.match(/^(.+)\/(?:motors\/[^/]+|[^/]+\/firmware)$/);
    return match ? match[1] : "Unassigned";
}

function escapeDiagnostic(value) {
    return String(value).replace(/[&<>"']/g, char => ({
        "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;"
    })[char]);
}

function isFirmwareDiagnostic(name) {
    return !name.includes(": ") && name.endsWith("/firmware");
}

function diagnosticPlot(label, unit, points) {
    if (!points.length) return "";
    const values = points.map(point => point.value);
    const low = Math.min(...values), high = Math.max(...values);
    const span = high - low || 1;
    const first = points[0].time, elapsed = points[points.length - 1].time - first || 1;
    const path = points.map(point =>
        `${(100 * (point.time - first) / elapsed).toFixed(2)},${(45 - 40 * (point.value - low) / span).toFixed(2)}`
    ).join(" ");
    return `<div class="diagnostic-plot"><strong>${escapeDiagnostic(label)}</strong> <span class="msg">${escapeDiagnostic(unit)} · ${values[values.length - 1].toFixed(3)} · range ${low.toFixed(3)}–${high.toFixed(3)}</span><svg viewBox="0 0 100 50" preserveAspectRatio="none" role="img" aria-label="${escapeDiagnostic(label)} history"><polyline points="${path}" fill="none" stroke="currentColor" stroke-width="1.5" vector-effect="non-scaling-stroke"/></svg><span class="msg">Oldest → newest · sampled diagnostics, not raw IMU rate</span></div>`;
}

function renderDiagnostics(now = Date.now()) {
    const groups = new Map();
    const watchdogs = new Map();
    const firmwareNames = new Set();
    for (const entry of diagnosticState.values()) {
        const status = entry.status;
        if (isFirmwareDiagnostic(status.name)) firmwareNames.add(status.name);
        const source = status.values.find(item => item.key === "source_status")?.value;
        if (source && source.endsWith("/firmware") &&
            status.name.split(": ").pop() === `watchdog/${source}`) {
            const previous = watchdogs.get(source);
            if (!previous || entry.seen > previous.seen) watchdogs.set(source, entry);
        }
        const namespace = diagnosticNamespace(entry.status.name);
        if (!groups.has(namespace)) groups.set(namespace, []);
        groups.get(namespace).push(entry);
    }
    for (const [name] of watchdogs) {
        if (firmwareNames.has(name)) continue;
        const namespace = diagnosticNamespace(name);
        if (!groups.has(namespace)) groups.set(namespace, []);
        groups.get(namespace).push({
            status: {name, hardware_id: "", message: "No firmware diagnostic received in this session", values: []},
            placeholder: true, acceleration: [], angular: [],
        });
    }
    if (!groups.size) {
        $("diagnosticResults").innerHTML = '<div class="card msg">No diagnostics received. Check that the robot publishes /diagnostics on the configured ROS domain.</div>';
        return;
    }
    const html = [...groups.entries()].sort(([a], [b]) => a.localeCompare(b)).map(([namespace, entries]) => {
        const components = entries.sort((a, b) => a.status.name.localeCompare(b.status.name)).map(entry => {
            const s = entry.status, stale = now - entry.seen > 15000;
            const level = entry.placeholder ? "NO DATA" : stale ? "STALE" : (["OK", "WARN", "ERROR", "STALE"][s.level] || "UNKNOWN");
            let fields = s.values.map(item => `<tr><th>${escapeDiagnostic(item.key)}</th><td>${escapeDiagnostic(item.value)}</td></tr>`).join("");
            if (isFirmwareDiagnostic(s.name)) {
                const watchdog = watchdogs.get(s.name);
                const age = watchdog?.status.values.find(item => item.key === "last_status_age_s")?.value;
                let text = "unavailable (no Pi watchdog received)";
                if (watchdog) {
                    const elapsed = Math.max(0, Math.floor((now - watchdog.seen) / 1000));
                    const number = age && age.trim() !== "" ? Number(age) : NaN;
                    const reading = Number.isFinite(number) && number >= 0 ? `${age} s` : "unavailable";
                    text = `${reading} (Pi watchdog update ${elapsed}s ago${now - watchdog.seen > 15000 ? "; stale" : ""})`;
                }
                fields += `<tr><th>Last firmware diagnostic age (Pi watchdog)</th><td>${escapeDiagnostic(text)}</td></tr>`;
            }
            let bar = "";
            const component = s.name.split(": ").pop();
            const key = component === "system/cpu" ? "usage_percent" :
                (component === "system/memory" || component === "system/disk" ? "used_percent" : null);
            const field = s.values.find(item => item.key === key);
            const value = field && field.value.trim() !== "" ? Number(field.value) : NaN;
            if (Number.isFinite(value) && value >= 0 && value <= 100) {
                bar = `<div class="diagnostic-meter"><span>Usage · ${value.toFixed(1)}%</span><div class="bar" role="progressbar" aria-label="Usage" aria-valuemin="0" aria-valuemax="100" aria-valuenow="${value}"><i style="width:${value}%"></i></div></div>`;
            }
            const plots = diagnosticPlot("Acceleration magnitude", "m/s²", entry.acceleration) +
                diagnosticPlot("Angular speed", "rad/s", entry.angular);
            const lastSeen = entry.placeholder ? "" : ` · last seen ${Math.max(0, Math.floor((now - entry.seen) / 1000))}s ago`;
            const levelClass = entry.placeholder ? "unknown" : level.toLowerCase();
            return `<article class="diagnostic-component"><div class="diagnostic-heading"><h3>${escapeDiagnostic(s.name)}</h3><span class="diagnostic-level level-${levelClass}">${level}</span></div><p class="sub">${escapeDiagnostic(s.message)} · ${escapeDiagnostic(s.hardware_id || "No hardware ID")}${lastSeen}</p>${bar}${plots}<table><tbody>${fields}</tbody></table></article>`;
        }).join("");
        return `<div class="card diagnostic-group"><h2>Namespace: ${escapeDiagnostic(namespace)}</h2><p class="sub">${entries.length} diagnostic component${entries.length === 1 ? "" : "s"}</p><div class="diagnostic-components">${components}</div></div>`;
    }).join("");
    $("diagnosticResults").innerHTML = html;
}

async function updateDiagnostics(epoch) {
    try {
        const statuses = await api("/api/ros/diagnostics");
        if (epoch !== diagnosticEpoch) return;
        const now = Date.now();
        statuses.forEach(status => receiveDiagnostic(status, now));
        renderDiagnostics(now);
        $("diagnosticMessage").textContent = `Updated ${new Date(now).toLocaleTimeString()} · refreshes while this tab is open`;
    } catch (error) {
        if (epoch !== diagnosticEpoch) return;
        renderDiagnostics();
        $("diagnosticMessage").textContent = `Diagnostics unavailable: ${error.message}`;
    }
    diagnosticTimer = setTimeout(() => updateDiagnostics(epoch), 1000);
}

function receiveDiagnostic(status, now) {
    const id = JSON.stringify([status.name, status.hardware_id]);
    const startup = !status.hardware_id && status.message === "Node starting up";
    if (startup) {
        if ([...diagnosticState.values()].some(entry =>
            entry.status.name === status.name && entry.status.message !== "Node starting up")) return;
    } else {
        const startupId = JSON.stringify([status.name, ""]);
        if (diagnosticState.get(startupId)?.status.message === "Node starting up") {
            diagnosticState.delete(startupId);
        }
    }
    let entry = diagnosticState.get(id);
    if (!entry) {
        entry = {acceleration: [], angular: []};
        diagnosticState.set(id, entry);
    }
    entry.status = status;
    entry.seen = now;
    for (const [key, history] of [["acceleration_magnitude_m_s2", entry.acceleration], ["angular_speed_rad_s", entry.angular]]) {
        const item = status.values.find(value => value.key === key);
        const number = item && item.value.trim() !== "" ? Number(item.value) : NaN;
        if (Number.isFinite(number)) history.push({time: now, value: number});
        if (history.length > 60) history.shift();
    }
}

function diagnosticSourceLabel() {
    return diagnosticSourceId === "deployment"
        ? "Deployment profile" : `Robot ${robots.get(diagnosticSourceId).name}`;
}

function renderDiagnosticSources() {
    const select = $("diagnosticSource");
    const connected = [...robots.values()].filter(robot => robot.state !== "disconnected");
    if (diagnosticSourceId && diagnosticSourceId !== "deployment" &&
        !connected.some(robot => robot.id === diagnosticSourceId)) {
        stopDiagnostics();
        diagnosticSourceId = "";
        $("diagnosticMessage").textContent =
            "The selected robot disconnected; the data below is no longer updating. Choose a source.";
    }
    replaceWhenChanged("diagnosticSource",
        [!diagnosticSourceId, connected.map(robot => robot.id)], () => [
            ...(diagnosticSourceId ? [] : [new Option("Choose a source", "")]),
            new Option("Deployment profile target", "deployment"),
            ...connected.map(robot => new Option(`${robot.name} · ${robotTarget(robot)}`, robot.id)),
        ]);
    select.value = diagnosticSourceId;
}

function selectDiagnosticSource() {
    diagnosticSourceId = $("diagnosticSource").value;
    if (diagnosticSourceId) startDiagnostics();
    renderDiagnosticSources();
}

// Pass a source to restart only when it is the one being shown.
function startDiagnostics(onlySource) {
    if (onlySource && onlySource !== diagnosticSourceId) return;
    stopDiagnostics();
    diagnosticState.clear();
    $("diagnosticResults").innerHTML = "";
    $("diagnosticMessage").textContent = "Connecting to diagnostics…";
    const source = new EventSource(diagnosticSourceId === "deployment"
        ? "/api/ros/diagnostics/stream"
        : `/api/robots/${diagnosticSourceId}/diagnostics/stream`);
    diagnosticSource = source;
    const label = diagnosticSourceLabel();
    let target = `${label} (unknown target)`;
    source.addEventListener("target", event => {
        if (source !== diagnosticSource) return;
        target = `${label} (${JSON.parse(event.data)})`;
        $("diagnosticMessage").textContent = `Connecting to ${target}…`;
    });
    source.onmessage = event => {
        if (source !== diagnosticSource) return;
        try {
            const now = Date.now();
            receiveDiagnostic(JSON.parse(event.data), now);
            renderDiagnostics(now);
            $("diagnosticMessage").textContent = `Live from ${target} · updated ${new Date(now).toLocaleTimeString()}`;
        } catch (error) {
            $("diagnosticMessage").textContent = `Invalid diagnostics update: ${error.message}`;
        }
    };
    source.onerror = () => {
        if (source !== diagnosticSource) return;
        $("diagnosticMessage").textContent = source.readyState === 2
            ? `Diagnostics connection to ${target} closed; choose the source again to retry.`
            : `Diagnostics connection to ${target} lost; reconnecting…`;
    };
    diagnosticRenderTimer = setInterval(() => {
        if (diagnosticState.size) renderDiagnostics();
    }, 1000);
}

function stopDiagnostics() {
    diagnosticEpoch++;
    clearTimeout(diagnosticTimer);
    clearInterval(diagnosticRenderTimer);
    diagnosticRenderTimer = null;
    if (diagnosticSource) {
        diagnosticSource.close();
        diagnosticSource = null;
    }
}

async function exitConsole() {
    if (!confirm("Stop the local web console and any workstation mode? This disconnects every robot and console user but does not stop Pi bringup.")) return;
    try {
        await api("/api/exit", {method: "POST"});
        stopDiagnostics();
        leaveRobots();
        document.body.innerHTML = '<main class="main"><div class="card"><h1>Console stopped</h1><p>The robot was not shut down. You can close this tab.</p></div></main>';
    } catch (error) {
        $("exitMessage").textContent = error.message;
    }
}
