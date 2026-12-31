const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const test = require("node:test");
const vm = require("node:vm");

class Element {
    constructor() {
        this.children = [];
        this.text = "";
        this.className = "";
        this.style = {};
    }
    get textContent() {
        return this.children.length ? this.children.map(child => child.textContent).join("") : this.text;
    }
    set textContent(value) {
        this.children = [];
        this.text = value;
    }
    get firstChild() { return this.children[0]; }
    get childElementCount() { return this.children.length; }
    append(child) {
        child.parent = this;
        this.children.push(child);
    }
    remove() {
        const index = this.parent.children.indexOf(this);
        this.parent.children.splice(index, 1);
    }
}

function monitor() {
    const elements = {
        serialDevice: {value: "/dev/ttyUSB0"},
        serialBaud: {value: "115200"},
        serialOutput: new Element(),
        serialStart: {},
        serialStop: {},
        serialStatus: {},
        serialLogMessage: {},
        serialLogsStatus: {},
        serialLogs: new Element(),
        containerOutput: new Element(),
        containerStart: {},
        containerStop: {},
        containerStatus: {},
        containerLogMessage: {},
        containerLogsStatus: {},
        containerLogs: new Element(),
    };
    const context = {
        document: {createElement: () => new Element()},
        J: (method, body) => ({method, body}),
        api: async () => [],
        Number,
    };
    vm.runInNewContext(fs.readFileSync(path.join(__dirname, "static/serial.js"), "utf8"), context);
    const {serial, container} = context.createRobotMonitors({
        base: "/api/robots/r1", element: id => elements[id],
    });
    Object.assign(context, {
        start: serial.start, stop: serial.stop, message: serial.message, clear: serial.clear,
        refreshLogs: serial.refreshLogs, lost: serial.lost, shown: serial.shown, container,
    });
    return {context, elements};
}

test("starts on its robot, renders output as text and bounds it", async () => {
    const {context, elements} = monitor();
    const calls = [];
    context.api = async (url, options) => { calls.push([url, options?.body]); return []; };
    await context.start();
    assert.equal(calls[0][0], "/api/robots/r1/serial/start");
    assert.deepEqual({...calls[0][1]}, {device: "/dev/ttyUSB0", baud: 115200});
    assert.equal(elements.serialStart.disabled, true);
    assert.equal(elements.serialStop.disabled, false);
    context.message({type: "data", value: "<b>RAK µ</b>\n"});
    context.message({type: "end", value: "Serial monitor stopped"});
    assert.equal(elements.serialOutput.textContent, "<b>RAK µ</b>\n");
    assert.equal(elements.serialStatus.textContent, "Serial monitor stopped");
    assert.equal(elements.serialStart.disabled, false);
    assert.equal(elements.serialStop.disabled, true);
    context.message({type: "data", value: "x".repeat(200001)});
    assert.equal(elements.serialOutput.textContent.length, 200000);
});

test("a rejected start is reported and can be retried", async () => {
    const {context, elements} = monitor();
    context.api = async url => {
        if (url.endsWith("/start")) throw Error("Port in use");
        return [];
    };
    await context.start();
    assert.equal(elements.serialStatus.textContent, "Error: Port in use");
    assert.equal(elements.serialStart.disabled, false);
});

test("hidden output keeps following and a lost connection is reported", async () => {
    const {context, elements} = monitor();
    await context.start();
    elements.serialOutput.clientHeight = 0;
    context.message({type: "data", value: "hidden\n"});
    elements.serialOutput.scrollHeight = 900;
    context.shown();
    assert.equal(elements.serialOutput.scrollTop, 900);
    context.lost("Console connection lost");
    assert.match(elements.serialStatus.textContent, /Console connection lost; remote cleanup may be delayed/);
    assert.equal(elements.serialStart.disabled, true);
});

test("colors complete and split lines like Astromon and strips split ANSI colors", () => {
    const {context, elements} = monitor();
    for (const value of [
        "\x1b[3", "1m[er", "r] <img src=x>\x1b[0", "m\n[dbg] detail\n",
        "[inf] ready\nplain\ninf dbg err\n",
    ]) context.message({type: "data", value});
    const lines = elements.serialOutput.children;
    assert.deepEqual(lines.map(line => line.className),
        ["serial-err", "serial-dbg", "serial-inf", "", "serial-err"]);
    assert.equal(lines[0].textContent, "[err] <img src=x>\n");
    assert.equal(elements.serialOutput.textContent,
        "[err] <img src=x>\n[dbg] detail\n[inf] ready\nplain\ninf dbg err\n");
    context.clear();
    context.message({type: "data", value: "[inf] after clear\n"});
    assert.equal(elements.serialOutput.children[0].className, "serial-inf");
    assert.equal(elements.serialOutput.textContent, "[inf] after clear\n");
});

test("keeps the newest text and limits the number of rendered lines", () => {
    const {context, elements} = monitor();
    context.message({type: "data", value: "err" + "x".repeat(200000)});
    assert.equal(elements.serialOutput.textContent.length, 200000);
    assert.equal(elements.serialOutput.firstChild.className, "");
    context.clear();
    context.message({type: "data", value: "a\n".repeat(5001)});
    assert.equal(elements.serialOutput.childElementCount, 5000);
    assert.equal(elements.serialOutput.textContent.length, 10000);
});

test("follows at the bottom, pauses while scrolled up, and resumes at the bottom", () => {
    const {context, elements} = monitor();
    const output = elements.serialOutput;
    output.scrollHeight = 1000;
    output.clientHeight = 300;
    output.scrollTop = 699;
    context.message({type: "data", value: "[inf] following\n"});
    assert.equal(output.scrollTop, 1000);
    output.scrollTop = 250;
    context.message({type: "data", value: "[inf] paused\n"});
    assert.equal(output.scrollTop, 250);
    output.scrollTop = 700;
    context.message({type: "data", value: "[inf] following again\n"});
    assert.equal(output.scrollTop, 1000);
});

test("stop calls the backend and preserves a stream error", async () => {
    const {context, elements} = monitor();
    await context.start();
    const calls = [];
    context.api = async url => {
        calls.push(url);
        context.message({type: "error", value: "Port disconnected"});
        context.message({type: "end", value: "Stopped"});
        return [];
    };
    await context.stop();
    assert.equal(calls[0], "/api/robots/r1/serial/stop");
    assert.equal(elements.serialStatus.textContent, "Error: Port disconnected");
});

test("shows the saved session and downloadable logs without interpreting filenames as HTML", async () => {
    const {context, elements} = monitor();
    const name = "20261229T194000123456Z_0123456789abcdef0123456789abcdef.log";
    context.message({type: "log", value: name});
    assert.equal(elements.serialLogMessage.textContent, `Saving session to ${name}`);
    context.api = async url => {
        assert.equal(url, "/api/serial/logs");
        return [{name, bytes: 123, target: "astro@burger.local"}];
    };
    await context.refreshLogs();
    const link = elements.serialLogs.firstChild.firstChild;
    assert.equal(link.href, `/api/serial/logs/${name}`);
    assert.equal(link.download, name);
    assert.equal(link.textContent, `astro@burger.local · ${name} (123 bytes)`);
    context.api = async () => { throw Error("Read failed"); };
    await context.refreshLogs();
    assert.equal(elements.serialLogsStatus.textContent, "Could not load saved logs: Read failed");
});

test("ROS logs use their own controls, archive, severity colors and scroll following", async () => {
    const {context, elements} = monitor();
    await context.container.start();
    context.container.message({type: "data", value: "[INFO] Ready\n[WARN] Slow\n[DEBUG] Detail\n[ERROR] Failed\n"});
    context.api = async url => {
        assert.equal(url, "/api/container/logs");
        return [{name: "ros.log", bytes: 10}];
    };
    context.container.message({type: "end", value: "ROS logs stopped"});
    assert.deepEqual(elements.containerOutput.children.map(line => line.className),
        ["log-info", "serial-inf", "serial-dbg", "serial-err"]);
    assert.equal(elements.serialOutput.textContent, "");
    assert.equal(elements.containerStatus.textContent, "ROS logs stopped");
    await context.container.refreshLogs();
    assert.equal(elements.containerLogs.firstChild.firstChild.href, "/api/container/logs/ros.log");
    const output = elements.containerOutput;
    output.scrollHeight = 1000;
    output.clientHeight = 300;
    output.scrollTop = 100;
    context.container.message({type: "data", value: "[INFO] new\n"});
    assert.equal(output.scrollTop, 100);
    output.scrollTop = 700;
    context.container.message({type: "data", value: "[INFO] latest\n"});
    assert.equal(output.scrollTop, 1000);
});
