const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const test = require("node:test");
const vm = require("node:vm");

const script = fs.readFileSync(path.join(__dirname, "static/modes.js"), "utf8");

function setup() {
    const calls = [], elements = {}, base = "/api/robots/r1";
    const parameters = {
        linear_speed: 0.22, angular_speed: 2.84, linear_accel: 0.2, angular_accel: 0.5,
        progress_distance: 0.5, progress_time: 10, goal_distance: 0.25, goal_angle: 0.25,
        map_resolution: 0.05, map_publish_period: 1,
    };
    const element = id => elements[id] ||= {
        value: "", checked: false, textContent: "", children: [],
        scrollHeight: 0, scrollTop: 0, clientHeight: 0,
        style: {},
        append(item) { this.children.push(item); },
        replaceChildren() { this.children = []; },
        removeAttribute(name) { delete this[name]; },
    };
    const context = {
        document: {createElement: () => ({
            textContent: "", value: "", children: [], style: {},
            append(item) { this.children.push(item); },
        })},
        J: (method, body) => ({method, body}),
        api: async (url, options) => {
            calls.push([url, options]);
            if (url === "/api/maps") return {maps: ["lab"], directory: "/maps"};
            if (url === `${base}/modes/parameters`) return {model: "burger", parameters};
            if (url === "/api/modes/logs") return [{name: "test.log", bytes: 42}];
            if (url === `${base}/modes`) return {state: "idle", log: "<script>unsafe</script>"};
            return {};
        },
    };
    vm.runInNewContext(script, context);
    Object.assign(context, context.createWorkstation({base, element, state: "connected"}));
    return {context, calls, elements, element};
}

test("mapping selects the optional IMU and passes the chosen Distrobox", async () => {
    const {context, calls, element} = setup();
    element("modeImu").checked = true;
    element("modeBox").value = "jazzy";
    await context.loadWorkstationParameters();
    await context.startWorkstationMode("map");
    const body = calls.find(([url]) => url === "/api/robots/r1/modes/start")[1].body;
    assert.equal(body.mode, "map_imu");
    assert.equal(body.distrobox, "jazzy");
    assert.equal(body.parameter_model, "burger");
    assert.equal(body.parameters.map_resolution, 0.05);
    assert.equal(element("modeLog").textContent, "<script>unsafe</script>");
});

test("navigation passes the explicit map and bench confirmation", async () => {
    const {context, calls, element} = setup();
    element("modeMap").value = "lab";
    element("modeBench").checked = true;
    await context.loadWorkstationParameters();
    await context.startWorkstationMode("navigate");
    const body = calls.find(([url]) => url === "/api/robots/r1/modes/start")[1].body;
    assert.equal(body.map, "lab");
    assert.equal(body.bench_ack, true);
});

test("active mode shows its snapshot and locks parameter editing", async () => {
    const {context, element} = setup();
    await context.loadWorkstationParameters();
    context.renderWorkstationMode({
        state: "running", mode: "navigate", log_name: "run.log",
        snapshot: {model: "burger", namespace: "robot1", domain_id: 10,
            parameters: {
                linear_speed: 0.04, angular_speed: 0.5, linear_accel: 0.2, angular_accel: 0.5,
                progress_distance: 0.1, progress_time: 20, goal_distance: 0.25, goal_angle: 0.25,
                map_resolution: 0.05, map_publish_period: 1,
            }},
    });
    assert.equal(element("param_linear_speed").value, 0.04);
    assert.equal(element("modeParameters").disabled, true);
    assert.equal(element("modeSaveParameters").disabled, true);
});

test("warns when requested progress exceeds the speed-time limit", async () => {
    const {context, element} = setup();
    await context.loadWorkstationParameters();
    element("param_linear_speed").value = "0.04";
    context.workstationProgressWarning();
    assert.match(element("modeProgressWarning").textContent, /failure to make progress/);
    element("param_progress_time").value = "20";
    context.workstationProgressWarning();
    assert.equal(element("modeProgressWarning").textContent, "");
});

test("selected map preview and saved log download use encoded paths", async () => {
    const {context, element} = setup();
    element("modeMap").value = "lab";
    context.previewWorkstationMap();
    assert.equal(element("modeMapPreview").src, "/api/maps/lab/preview");
    context.workstationPreviewLoaded();
    assert.equal(element("modeMapPreview").hidden, false);
    await context.refreshWorkstationLogs();
    const link = element("modeLogs").children[0].children[0];
    assert.equal(link.href, "/api/modes/logs/test.log");
    assert.equal(link.download, "test.log");
    const rtabmapLink = element("rtabmapLogs").children[0].children[0];
    assert.equal(rtabmapLink.href, "/api/modes/logs/test.log");
    assert.equal(rtabmapLink.download, "test.log");
});

test("RTAB-Map starts with session settings and stops only its own mode", async () => {
    const {context, calls, element} = setup();
    element("rtabmapBox").value = "jazzy";
    element("rtabmapSession").value = "lab";
    element("rtabmapCamera").value = "d455";
    element("rtabmapOdometry").value = "wheel";
    element("rtabmapTransport").value = "compressed";
    await context.startRtabmap();
    const body = calls.find(([url]) => url === "/api/robots/r1/modes/start")[1].body;
    assert.equal(body.mode, "rtabmap");
    assert.equal(body.session, "lab");
    assert.equal(body.camera_profile, "d455");
    assert.equal(body.odometry_mode, "wheel");
    assert.equal(body.image_transport, "compressed");
    assert.equal(body.parameters, undefined);
    await context.stopRtabmap();
    assert.ok(calls.some(([url]) => url === "/api/robots/r1/modes/rtabmap/stop"));
});

test("RTAB-Map session snapshot and output share the workstation mode lock", () => {
    const {context, element} = setup();
    context.renderWorkstationMode({
        state: "running", mode: "rtabmap", log_name: "run.log",
        log: "<b>mapping</b>",
        snapshot: {
            model: "waffle", namespace: "robot1", domain_id: 10,
            distrobox: "jazzy", session: "lab", camera_profile: "d455",
            odometry_mode: "wheel", database_path: "/maps/lab.db",
            image_transport: "compressed",
        },
    });
    assert.equal(element("modeStartMap").disabled, true);
    assert.equal(element("modeStop").disabled, true);
    assert.equal(element("rtabmapStart").disabled, true);
    assert.equal(element("rtabmapStop").disabled, false);
    assert.equal(element("rtabmapSettings").disabled, true);
    assert.equal(element("rtabmapSession").value, "lab");
    assert.equal(element("rtabmapTransport").value, "compressed");
    assert.equal(element("rtabmapLog").textContent, "<b>mapping</b>");
    assert.match(element("rtabmapDatabase").textContent, /\/maps\/lab.db/);
    context.renderWorkstationMode({state: "running", mode: "navigate"});
    assert.equal(element("rtabmapStop").disabled, true);
    assert.equal(element("rtabmapLog").textContent, "");
});

test("map names are inserted as text and no map is selected automatically", async () => {
    const {context, element} = setup();
    await context.refreshWorkstationMaps();
    assert.equal(element("modeMap").children[1].textContent, "lab");
    assert.equal(element("modeMap").value, "");
});

test("another robot's mode locks the controls and names its owner", async () => {
    const {context, element} = setup();
    await context.loadWorkstationParameters();
    context.renderWorkstationMode({
        state: "idle", mode: null, log: "", snapshot: null,
        blocked_by: {state: "running", mode: "navigate", owner: {id: "r2", name: "Waffle"}},
    });
    for (const id of ["modeStartMap", "modeStartNav", "modeStop", "modeSave", "rtabmapStart", "rtabmapStop"])
        assert.equal(element(id).disabled, true, id);
    assert.match(element("modeStatus").textContent, /Waffle owns the workstation mode \(navigate · running\)/);
});

test("a status requested before an action cannot overwrite its result", async () => {
    const {context, element} = setup();
    const api = context.api;
    let release;
    context.api = () => new Promise(resolve => { release = resolve; });
    const stale = context.pollWorkstationMode();
    context.api = async (url, options) => url.endsWith("/modes")
        ? {state: "running", mode: "rtabmap"} : api(url, options);
    await context.startRtabmap();
    release({state: "idle"});
    await stale;
    assert.match(element("rtabmapStatus").textContent, /running/);
});
