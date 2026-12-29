let serialController = null;
let serialError = false;
const SERIAL_OUTPUT_LIMIT = 200000;
const SERIAL_LINE_LIMIT = 5000;
let serialOutputLength = 0;
let serialLine = null;
let serialEscape = "";

function clearSerial() {
    $("serialOutput").textContent = "";
    serialOutputLength = 0;
    serialLine = null;
    serialEscape = "";
}

function colorSerialLine(line) {
    const text = line.textContent;
    line.className = text.includes("err") ? "serial-err" :
        text.includes("dbg") ? "serial-dbg" :
        text.includes("inf") ? "serial-inf" : "";
}

function appendSerial(text) {
    const output = $("serialOutput");
    const follow = output.scrollHeight - output.scrollTop - output.clientHeight <= 2;
    text = serialEscape + text;
    serialEscape = "";
    const incomplete = text.match(/\x1b(?:\[[0-9;]*)?$/);
    if (incomplete && incomplete[0].length <= 128) {
        serialEscape = incomplete[0];
        text = text.slice(0, -serialEscape.length);
    }
    text = text.replace(/\x1b\[[0-9;]*m/g, "").replace(/\r/g, "");
    while (text.length) {
        const newline = text.indexOf("\n");
        const piece = newline < 0 ? text : text.slice(0, newline + 1);
        text = newline < 0 ? "" : text.slice(newline + 1);
        if (!serialLine) {
            serialLine = document.createElement("span");
            output.append(serialLine);
        }
        serialLine.textContent += piece;
        serialOutputLength += piece.length;
        colorSerialLine(serialLine);
        if (newline >= 0) serialLine = null;
    }
    while (serialOutputLength > SERIAL_OUTPUT_LIMIT || output.childElementCount > SERIAL_LINE_LIMIT) {
        const first = output.firstChild;
        const excess = serialOutputLength - SERIAL_OUTPUT_LIMIT;
        const length = first.textContent.length;
        if (length <= excess || output.childElementCount > SERIAL_LINE_LIMIT) {
            if (first === serialLine) serialLine = null;
            first.remove();
            serialOutputLength -= length;
        } else {
            first.textContent = first.textContent.slice(excess);
            colorSerialLine(first);
            serialOutputLength -= excess;
        }
    }
    if (follow) output.scrollTop = output.scrollHeight;
}

function serialMessage(message) {
    if (message.type === "data") {
        appendSerial(message.value);
    } else if (message.type === "error") {
        serialError = true;
        $("serialStatus").textContent = `Error: ${message.value}`;
    } else if (message.type === "status") {
        $("serialStatus").textContent = message.value;
    } else if (message.type === "end" && !serialError) {
        $("serialStatus").textContent = message.value;
    }
}

async function startSerial() {
    if (serialController) return;
    const controller = new AbortController();
    serialController = controller;
    serialError = false;
    $("serialStart").disabled = true;
    $("serialStatus").textContent = "Connecting...";
    try {
        const response = await fetch("/api/serial/stream", {
            method: "POST",
            headers: {"Content-Type": "application/json", "X-Astro-Request": "1"},
            body: JSON.stringify({device: $("serialDevice").value, baud: Number($("serialBaud").value)}),
            signal: controller.signal,
        });
        if (!response.ok) {
            const result = await response.json();
            throw Error(result.detail || `HTTP ${response.status}`);
        }
        $("serialStop").disabled = false;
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
                const message = JSON.parse(line);
                serialMessage(message);
                if (message.type === "end") ended = true;
            }
        }
        if (!ended) throw Error("Serial stream disconnected; remote cleanup may be delayed");
    } catch (error) {
        if (error.name !== "AbortError") {
            serialError = true;
            $("serialStatus").textContent = `Error: ${error.message}`;
        }
    } finally {
        if (serialController === controller) serialController = null;
        $("serialStart").disabled = false;
        $("serialStop").disabled = true;
    }
}

async function stopSerial() {
    if (!serialController) return;
    $("serialStop").disabled = true;
    $("serialStatus").textContent = "Stopping...";
    try {
        await api("/api/serial/stop", {method: "POST"});
    } catch (error) {
        serialError = true;
        $("serialStatus").textContent = `Error: ${error.message}`;
        if (serialController) $("serialStop").disabled = false;
    }
}

window.addEventListener("pagehide", () => serialController?.abort());
