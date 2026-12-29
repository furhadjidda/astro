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
    };
    const context = {
        $: id => elements[id],
        window: {addEventListener() {}},
        document: {createElement: () => new Element()},
        AbortController, TextDecoder, Number, JSON,
    };
    vm.runInNewContext(fs.readFileSync(path.join(__dirname, "static/serial.js"), "utf8") +
        "\nglobalThis.start = startSerial; globalThis.stop = stopSerial; globalThis.message = serialMessage; globalThis.clear = clearSerial;", context);
    return {context, elements};
}

test("renders split stream data as text and bounds output", async () => {
    const {context, elements} = monitor();
    const bytes = new TextEncoder().encode([
        JSON.stringify({type: "status", value: "Connected"}),
        JSON.stringify({type: "data", value: "<b>RAK µ</b>\n"}),
        JSON.stringify({type: "end", value: "Serial monitor stopped"}),
        "",
    ].join("\n"));
    let index = 0;
    context.fetch = async (_url, options) => {
        assert.deepEqual(JSON.parse(options.body), {device: "/dev/ttyUSB0", baud: 115200});
        return {ok: true, body: {getReader: () => ({read: async () => {
            if (index >= bytes.length) return {done: true};
            const value = bytes.slice(index, index + 3);
            index += 3;
            return {value, done: false};
        }})}};
    };
    await context.start();
    assert.equal(elements.serialOutput.textContent, "<b>RAK µ</b>\n");
    assert.equal(elements.serialStatus.textContent, "Serial monitor stopped");
    assert.equal(elements.serialStart.disabled, false);
    assert.equal(elements.serialStop.disabled, true);
    context.message({type: "data", value: "x".repeat(200001)});
    assert.equal(elements.serialOutput.textContent.length, 200000);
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
    let release, stopCalled = false;
    context.fetch = async () => ({ok: true, body: {getReader: () => ({
        read: () => new Promise(resolve => { release = resolve; }),
    })}});
    context.api = async url => {
        assert.equal(url, "/api/serial/stop");
        stopCalled = true;
        release({value: new TextEncoder().encode(
            '{"type":"error","value":"Port disconnected"}\n{"type":"end","value":"Stopped"}\n'
        ), done: false});
    };
    const running = context.start();
    await new Promise(resolve => setImmediate(resolve));
    await context.stop();
    assert.equal(stopCalled, true);
    await new Promise(resolve => setImmediate(resolve));
    release({done: true});
    await running;
    assert.equal(elements.serialStatus.textContent, "Error: Port disconnected");
});
