const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const test = require("node:test");
const vm = require("node:vm");

const code = fs.readFileSync(path.join(__dirname, "static/dashboard.js"), "utf8");

function dashboard() {
    const elements = {};
    const context = {
        $: id => elements[id] ||= {},
        Date, Map, Number, Math, String, JSON, setTimeout, clearTimeout, setInterval, clearInterval,
    };
    vm.runInNewContext(code + `
        globalThis.namespace = diagnosticNamespace;
        globalThis.state = diagnosticState;
        globalThis.render = renderDiagnostics;
        globalThis.receive = receiveDiagnostic;
        globalThis.update = updateDiagnostics;
        globalThis.start = startDiagnostics;
        globalThis.stop = stopDiagnostics;
    `, context);
    return {context, elements};
}

test("groups updater and direct component names by namespace", () => {
    const {context} = dashboard();
    assert.equal(context.namespace("/robot1/astro_diagnostics: system/cpu"), "robot1");
    assert.equal(context.namespace("/fleet/robot2/astro_diagnostics: streams/imu"), "fleet/robot2");
    assert.equal(context.namespace("robot2/motors/left"), "robot2");
    assert.equal(context.namespace("robot1/iim42652/firmware"), "robot1");
    assert.equal(context.namespace("/astro_diagnostics: system/cpu"), "Unassigned");
    assert.equal(context.namespace("other"), "Unassigned");
});

test("renders robot sections, resource bars, sensor plots, stale status and escaped fields", () => {
    const {context, elements} = dashboard();
    const sample = (name, values) => ({
        status: {name, hardware_id: "device", level: 0, message: "<healthy>", values},
        seen: 1000, acceleration: [], angular: [],
    });
    const cpu = sample("/robot1/astro_diagnostics: system/cpu", [{key: "usage_percent", value: "62.5"}]);
    const imu = sample("/robot2/astro_diagnostics: streams/imu", []);
    imu.acceleration.push({time: 1000, value: 9.81}, {time: 2000, value: 10});
    imu.angular.push({time: 1000, value: 0.2});
    context.state.set("cpu", cpu);
    context.state.set("imu", imu);
    context.render(17001);
    const html = elements.diagnosticResults.innerHTML;
    assert.match(html, /Namespace: robot1/);
    assert.match(html, /Namespace: robot2/);
    assert.match(html, /aria-valuenow="62.5"/);
    assert.match(html, /Acceleration magnitude/);
    assert.match(html, /Angular speed/);
    assert.match(html, /STALE/);
    assert.match(html, /&lt;healthy&gt;/);
    assert.doesNotMatch(html, /<healthy>/);
});

test("replaces only the empty-hardware startup record, retaining distinct real sources", () => {
    const {context} = dashboard();
    const status = {
        name: "/robot1/astro_diagnostics: streams/imu", hardware_id: "",
        message: "Node starting up", level: 0, values: [],
    };
    context.receive(status, 1000);
    context.receive({...status, hardware_id: "imu1", message: "Receiving data"}, 2000);
    context.receive({...status, hardware_id: "imu2", message: "Receiving data"}, 3000);
    context.receive(status, 4000);
    assert.equal(context.state.size, 2);
    assert.deepEqual([...context.state.values()].map(entry => entry.status.hardware_id), ["imu1", "imu2"]);
});

test("shows the matching Pi watchdog age on firmware cards, including after reload", () => {
    const {context, elements} = dashboard();
    const source = "robot1/iim42652/firmware";
    const watchdog = {
        name: `/robot1/astro_diagnostics: watchdog/${source}`, hardware_id: "pi",
        message: "Diagnostic source missing", level: 2,
        values: [{key: "source_status", value: source}, {key: "last_status_age_s", value: "62.50"}],
    };
    context.receive(watchdog, 1000);
    context.render(2000);
    let html = elements.diagnosticResults.innerHTML;
    assert.match(html, /NO DATA/);
    assert.match(html, /No firmware diagnostic received in this session/);
    assert.match(html, /62\.50 s \(Pi watchdog update 1s ago\)/);
    assert.equal((html.match(/Last firmware diagnostic age \(Pi watchdog\)/g) || []).length, 1);

    context.receive({name: source, hardware_id: "imu", message: "Healthy", level: 0, values: []}, 3000);
    context.render(4000);
    html = elements.diagnosticResults.innerHTML;
    assert.doesNotMatch(html, /NO DATA/);
    assert.match(html, /Last firmware diagnostic age \(Pi watchdog\)/);
    assert.match(html, /62\.50 s \(Pi watchdog update 3s ago\)/);
    assert.equal((html.match(/Last firmware diagnostic age \(Pi watchdog\)/g) || []).length, 1);

    context.render(17001);
    assert.match(elements.diagnosticResults.innerHTML, /62\.50 s \(Pi watchdog update 16s ago; stale\)/);
    context.receive({...watchdog, values: [watchdog.values[0], {key: "last_status_age_s", value: "unavailable"}]}, 18000);
    context.render(18000);
    assert.match(elements.diagnosticResults.innerHTML, /unavailable \(Pi watchdog update 0s ago\)/);
});

test("does not attribute another source's watchdog to a firmware card", () => {
    const {context, elements} = dashboard();
    context.receive({
        name: "robot1/iim42652/firmware", hardware_id: "imu", message: "Healthy", level: 0, values: [],
    }, 1000);
    context.receive({
        name: "/robot2/astro_diagnostics: watchdog/robot2/iim42652/firmware", hardware_id: "pi",
        message: "Active", level: 0,
        values: [{key: "source_status", value: "robot2/iim42652/firmware"}, {key: "last_status_age_s", value: "3.00"}],
    }, 1000);
    context.render(1000);
    const html = elements.diagnosticResults.innerHTML;
    assert.match(html, /unavailable \(no Pi watchdog received\)/);
    assert.match(html, /3\.00 s \(Pi watchdog update 0s ago\)/);
});

test("refreshes staleness when no diagnostics arrive and stops the timer", () => {
    const {context, elements} = dashboard();
    let tick, cleared;
    context.EventSource = class { addEventListener() {} close() {} };
    context.setInterval = callback => { tick = callback; return 42; };
    context.clearInterval = id => { cleared = id; };
    context.start();
    context.receive({name: "robot1/iim42652/firmware", hardware_id: "imu", message: "Healthy", level: 0, values: []}, Date.now() - 16000);
    tick();
    assert.match(elements.diagnosticResults.innerHTML, /STALE/);
    context.stop();
    assert.equal(cleared, 42);
});

test("restarting diagnostics clears old data and ignores events from the previous stream", () => {
    const {context, elements} = dashboard();
    const sources = [];
    context.EventSource = class {
        constructor() { sources.push(this); this.listeners = {}; }
        addEventListener(name, callback) { this.listeners[name] = callback; }
        close() { this.closed = true; }
    };
    context.start();
    sources[0].listeners.target({data: JSON.stringify("user@old")});
    const old = {name: "old/firmware", hardware_id: "imu", message: "OK", level: 0, values: []};
    sources[0].onmessage({data: JSON.stringify(old)});
    context.start();
    assert.equal(sources[0].closed, true);
    assert.equal(context.state.size, 0);
    sources[0].onmessage({data: JSON.stringify(old)});
    assert.equal(context.state.size, 0);
    sources[1].listeners.target({data: JSON.stringify("user@new")});
    sources[1].onmessage({data: JSON.stringify({...old, name: "new/firmware"})});
    assert.match(elements.diagnosticMessage.textContent, /user@new/);
    assert.equal(context.state.size, 1);
    context.stop();
});

test("collects bounded numeric history and ignores responses after leaving", async () => {
    const {context, elements} = dashboard();
    const status = {
        name: "/robot1/astro_diagnostics: streams/imu", hardware_id: "imu",
        message: "OK", level: 0,
        values: [{key: "acceleration_magnitude_m_s2", value: "9.81"},
                 {key: "angular_speed_rad_s", value: "unavailable"}],
    };
    context.api = async () => [status];
    await context.update(0);
    context.stop();
    const entry = [...context.state.values()][0];
    assert.equal(entry.acceleration.length, 1);
    assert.equal(entry.angular.length, 0);
    assert.match(elements.diagnosticResults.innerHTML, /9.810/);

    let resolve;
    context.api = () => new Promise(r => { resolve = r; });
    const pending = context.update(1);
    context.stop();
    resolve([{...status, name: "robot2/motors/left"}]);
    await pending;
    assert.equal(context.state.size, 1);
});
