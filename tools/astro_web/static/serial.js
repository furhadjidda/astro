const LOG_OUTPUT_LIMIT = 200000;
const LOG_LINE_LIMIT = 5000;

function createLogMonitor(prefix, endpoint, requestBody, lineClass) {
    let controller = null;
    let errorSeen = false;
    let outputLength = 0;
    let currentLine = null;
    let escape = "";
    const element = suffix => $(prefix + suffix);
    const colorLine = line => { line.className = lineClass(line.textContent); };

    function clear() {
        element("Output").textContent = "";
        outputLength = 0;
        currentLine = null;
        escape = "";
    }

    function append(text) {
        const output = element("Output");
        const follow = output.scrollHeight - output.scrollTop - output.clientHeight <= 2;
        text = escape + text;
        escape = "";
        const incomplete = text.match(/\x1b(?:\[[0-9;]*)?$/);
        if (incomplete && incomplete[0].length <= 128) {
            escape = incomplete[0];
            text = text.slice(0, -escape.length);
        }
        text = text.replace(/\x1b\[[0-9;]*m/g, "").replace(/\r/g, "");
        while (text.length) {
            const newline = text.indexOf("\n");
            const piece = newline < 0 ? text : text.slice(0, newline + 1);
            text = newline < 0 ? "" : text.slice(newline + 1);
            if (!currentLine) {
                currentLine = document.createElement("span");
                output.append(currentLine);
            }
            currentLine.textContent += piece;
            outputLength += piece.length;
            colorLine(currentLine);
            if (newline >= 0) currentLine = null;
        }
        while (outputLength > LOG_OUTPUT_LIMIT || output.childElementCount > LOG_LINE_LIMIT) {
            const first = output.firstChild;
            const excess = outputLength - LOG_OUTPUT_LIMIT;
            const length = first.textContent.length;
            if (length <= excess || output.childElementCount > LOG_LINE_LIMIT) {
                if (first === currentLine) currentLine = null;
                first.remove();
                outputLength -= length;
            } else {
                first.textContent = first.textContent.slice(excess);
                colorLine(first);
                outputLength -= excess;
            }
        }
        if (follow) output.scrollTop = output.scrollHeight;
    }

    function message(update) {
        if (update.type === "data") {
            append(update.value);
        } else if (update.type === "error") {
            errorSeen = true;
            element("Status").textContent = `Error: ${update.value}`;
        } else if (update.type === "status") {
            element("Status").textContent = update.value;
        } else if (update.type === "log") {
            element("LogMessage").textContent = `Saving session to ${update.value}`;
        } else if (update.type === "end" && !errorSeen) {
            element("Status").textContent = update.value;
        }
    }

    async function refreshLogs() {
        try {
            const logs = await api(`${endpoint}/logs`);
            const list = element("Logs");
            list.textContent = "";
            for (const log of logs) {
                const row = document.createElement("p");
                const link = document.createElement("a");
                link.textContent = `${log.name} (${log.bytes} bytes)`;
                link.href = `${endpoint}/logs/${encodeURIComponent(log.name)}`;
                link.download = log.name;
                link.style.color = "var(--accent)";
                row.append(link);
                list.append(row);
            }
            element("LogsStatus").textContent = logs.length ?
                "Newest 100 logs shown. Downloaded active logs may be incomplete." : "No saved logs yet.";
        } catch (error) {
            element("LogsStatus").textContent = `Could not load saved logs: ${error.message}`;
        }
    }

    async function start() {
        if (controller) return;
        const active = new AbortController();
        controller = active;
        errorSeen = false;
        element("Start").disabled = true;
        element("Status").textContent = "Connecting...";
        element("LogMessage").textContent = "Preparing session log...";
        try {
            const response = await fetch(`${endpoint}/stream`, {
                method: "POST",
                headers: {"Content-Type": "application/json", "X-Astro-Request": "1"},
                body: JSON.stringify(requestBody()),
                signal: active.signal,
            });
            if (!response.ok) {
                const result = await response.json();
                throw Error(result.detail || `HTTP ${response.status}`);
            }
            element("Stop").disabled = false;
            const reader = response.body.getReader(), decoder = new TextDecoder();
            let pending = "", ended = false;
            while (true) {
                const {value, done} = await reader.read();
                if (done) break;
                pending += decoder.decode(value, {stream: true});
                let newline;
                while ((newline = pending.indexOf("\n")) !== -1) {
                    const line = pending.slice(0, newline);
                    pending = pending.slice(newline + 1);
                    if (!line) continue;
                    const update = JSON.parse(line);
                    message(update);
                    if (update.type === "end") ended = true;
                }
            }
            if (!ended) throw Error("Log stream disconnected; remote cleanup may be delayed");
        } catch (error) {
            if (error.name !== "AbortError") {
                errorSeen = true;
                element("Status").textContent = `Error: ${error.message}`;
            }
        } finally {
            if (controller === active) controller = null;
            element("Start").disabled = false;
            element("Stop").disabled = true;
            refreshLogs();
        }
    }

    async function stop() {
        if (!controller) return;
        element("Stop").disabled = true;
        element("Status").textContent = "Stopping...";
        try {
            await api(`${endpoint}/stop`, {method: "POST"});
        } catch (error) {
            errorSeen = true;
            element("Status").textContent = `Error: ${error.message}`;
            if (controller) element("Stop").disabled = false;
        }
    }

    window.addEventListener("pagehide", () => controller?.abort());
    window.addEventListener("DOMContentLoaded", refreshLogs);
    return {clear, message, start, stop, refreshLogs};
}

const serialMonitor = createLogMonitor("serial", "/api/serial",
    () => ({device: $("serialDevice").value, baud: Number($("serialBaud").value)}),
    text => text.includes("err") ? "serial-err" :
        text.includes("dbg") ? "serial-dbg" :
        text.includes("inf") ? "serial-inf" : "");
const containerMonitor = createLogMonitor("container", "/api/container", () => ({}),
    text => /\[(?:ERROR|FATAL)\]/i.test(text) ? "serial-err" :
        /\[WARN(?:ING)?\]/i.test(text) ? "serial-inf" :
        /\[DEBUG\]/i.test(text) ? "serial-dbg" :
        /\[INFO\]/i.test(text) ? "log-info" : "");

function clearSerial() { serialMonitor.clear(); }
function serialMessage(message) { serialMonitor.message(message); }
function startSerial() { return serialMonitor.start(); }
function stopSerial() { return serialMonitor.stop(); }
function refreshSerialLogs() { return serialMonitor.refreshLogs(); }
function clearContainerLogs() { containerMonitor.clear(); }
function startContainerLogs() { return containerMonitor.start(); }
function stopContainerLogs() { return containerMonitor.stop(); }
function refreshContainerLogs() { return containerMonitor.refreshLogs(); }
