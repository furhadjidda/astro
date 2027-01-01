const LOG_OUTPUT_LIMIT = 200000;
const LOG_LINE_LIMIT = 5000;

// One viewer of one robot. Output arrives through the page's shared robot stream.
function createLogMonitor(robot, viewer, requestBody, lineClass) {
    let active = false;
    let following = true;
    let errorSeen = false;
    let outputLength = 0;
    let currentLine = null;
    let escape = "";
    const element = suffix => robot.element(viewer + suffix);
    const colorLine = line => { line.className = lineClass(line.textContent); };

    function clear() {
        element("Output").textContent = "";
        outputLength = 0;
        currentLine = null;
        escape = "";
    }

    function append(text) {
        const output = element("Output");
        // A hidden output has no height; keep its last follow state until it is shown.
        if (output.clientHeight)
            following = output.scrollHeight - output.scrollTop - output.clientHeight <= 2;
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
        shown();
    }

    function shown() {
        if (following) element("Output").scrollTop = element("Output").scrollHeight;
    }

    function finish() {
        active = false;
        element("Start").disabled = false;
        element("Stop").disabled = true;
        refreshLogs();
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
        } else if (update.type === "end") {
            if (!errorSeen) element("Status").textContent = update.value;
            finish();
        }
    }

    async function refreshLogs() {
        try {
            const logs = await api(`/api/${viewer}/logs`);
            const list = element("Logs");
            list.textContent = "";
            for (const log of logs) {
                const row = document.createElement("p");
                const link = document.createElement("a");
                link.textContent = `${log.target ? log.target + " · " : ""}${log.name} (${log.bytes} bytes)`;
                link.href = `/api/${viewer}/logs/${encodeURIComponent(log.name)}`;
                link.download = log.name;
                link.style.color = "var(--accent)";
                row.append(link);
                list.append(row);
            }
            element("LogsStatus").textContent = logs.length ?
                "Newest 100 logs from all robots shown. Downloaded active logs may be incomplete." : "No saved logs yet.";
        } catch (error) {
            element("LogsStatus").textContent = `Could not load saved logs: ${error.message}`;
        }
    }

    function fail(text) {
        errorSeen = true;
        element("Status").textContent = `Error: ${text}`;
    }

    async function start() {
        if (active) return;
        active = true;
        errorSeen = false;
        element("Start").disabled = true;
        element("Status").textContent = "Connecting...";
        element("LogMessage").textContent = "Preparing session log...";
        try {
            await api(`${robot.base}/${viewer}/start`, J("POST", requestBody()));
            if (active) element("Stop").disabled = false;
        } catch (error) {
            fail(error.message);
            finish();
        }
    }

    async function stop() {
        if (!active) return;
        element("Stop").disabled = true;
        element("Status").textContent = "Stopping...";
        try {
            await api(`${robot.base}/${viewer}/stop`, {method: "POST"});
        } catch (error) {
            fail(error.message);
            if (active) element("Stop").disabled = false;
        }
    }

    function lost(reason) {
        if (active) {
            fail(`${reason}; remote cleanup may be delayed`);
            active = false;
        }
        element("Start").disabled = element("Stop").disabled = true;
    }

    return {clear, message, start, stop, lost, shown, refreshLogs, isActive: () => active};
}

function createRobotMonitors(robot) {
    return {
        serial: createLogMonitor(robot, "serial",
            () => ({
                device: robot.element("serialDevice").value,
                baud: Number(robot.element("serialBaud").value),
            }),
            text => text.includes("err") ? "serial-err" :
                text.includes("dbg") ? "serial-dbg" :
                text.includes("inf") ? "serial-inf" : ""),
        container: createLogMonitor(robot, "container", () => ({}),
            text => /\[(?:ERROR|FATAL)\]/i.test(text) ? "serial-err" :
                /\[WARN(?:ING)?\]/i.test(text) ? "serial-inf" :
                /\[DEBUG\]/i.test(text) ? "serial-dbg" :
                /\[INFO\]/i.test(text) ? "log-info" : ""),
    };
}
