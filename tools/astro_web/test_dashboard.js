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
        Date, Map, Number, Math, String, JSON, setTimeout, clearTimeout,
    };
    vm.runInNewContext(code + `
        globalThis.namespace = diagnosticNamespace;
        globalThis.state = diagnosticState;
        globalThis.render = renderDiagnostics;
        globalThis.update = updateDiagnostics;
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
