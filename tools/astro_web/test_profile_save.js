const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const test = require("node:test");
const vm = require("node:vm");

const html = fs.readFileSync(path.join(__dirname, "static/index.html"), "utf8");
const save = html.slice(html.indexOf("async function saveS()"), html.indexOf("\nasync function run(a)"));
const run = html.slice(html.indexOf("async function run(a)"), html.indexOf("const cancel="));
const fields = html.slice(html.indexOf("const GROUPS="), html.indexOf("\nfunction buildForm()"));
const namespaceSync = html.slice(html.indexOf("const MODEL_NAMESPACES="), html.indexOf("const MODEL_IMAGES="));
const read = html.slice(html.indexOf("const readS="), html.indexOf(";async function saveS()"));

function setup(failSave) {
    const calls = [];
    const elements = {};
    const context = {
        $: id => elements[id] ||= {textContent: ""},
        readS: () => ({model: "burger"}),
        J: (method, body) => ({method, body}),
        api: async (url, options) => {
            calls.push([url, options]);
            if (url === "/api/settings") {
                if (failSave) throw Error("save failed");
                return options.body;
            }
            return {id: "job1"};
        },
        follow: id => calls.push(["follow", id]),
        clearVersions: () => {},
        refreshVersions: () => {},
    };
    vm.runInNewContext(`let S={},job=null; ${save} ${run} globalThis.start=run;`, context);
    return {start: context.start, calls, elements};
}

test("a failed profile save does not start a flash", async () => {
    const {start, calls, elements} = setup(true);
    await start("flash-usb");
    assert.equal(calls.length, 1);
    assert.equal(elements.sm.textContent, "save failed");
    assert.equal(elements.ph.textContent, "Profile not saved; action not started");
});

test("a successful profile save starts the requested flash", async () => {
    const {start, calls} = setup(false);
    await start("flash-usb");
    assert.equal(calls[0][1].body.model, "burger");
    assert.equal(calls[1][0], "/api/run/flash-usb");
    assert.equal(calls[2][1], "job1");
});

test("the Foxglove checkbox is included in the saved profile", () => {
    const elements = {};
    const context = {$: id => elements[id] ||= {value: "", checked: false}};
    vm.runInNewContext(`${fields} ${read}; globalThis.readProfile=readS;`, context);
    assert.equal(context.readProfile().foxglove, false);
    elements.s_foxglove.checked = true;
    assert.equal(context.readProfile().foxglove, true);
});

test("the RealSense checkbox is included in the saved profile", () => {
    const elements = {};
    const context = {$: id => elements[id] ||= {value: "", checked: false}};
    vm.runInNewContext(`${fields} ${read}; globalThis.readProfile=readS;`, context);
    assert.equal(context.readProfile().realsense, false);
    elements.s_realsense.checked = true;
    assert.equal(context.readProfile().realsense, true);
});

test("the robot model selects its namespace default without replacing a custom namespace", () => {
    const context = {};
    vm.runInNewContext(`${namespaceSync}; globalThis.sync=namespaceAfterModelChange;`, context);
    assert.equal(context.sync("robot_waffle_1", "waffle", "burger"), "robot_burger_1");
    assert.equal(context.sync("robot1", "waffle", "burger"), "robot_burger_1");
    assert.equal(context.sync("custom_robot", "waffle", "burger"), "custom_robot");
});

test("deployment fields are grouped without losing profile values", () => {
    const elements = {};
    const context = {$: id => elements[id] ||= {value: "custom", checked: true}};
    vm.runInNewContext(`${fields} ${read}; globalThis.groups=GROUPS; globalThis.readProfile=readS;`, context);
    const keys = context.groups.flatMap(group => group.fields.map(field => field[0]));
    assert.equal(new Set(keys).size, keys.length);
    assert.deepEqual([...keys].sort(), [
        "domain_id", "extra_make", "firmware_device", "flash", "foxglove", "fw_dir",
        "host", "lidar", "model", "namespace", "oak", "oak_mode", "remote_dir",
        "realsense", "repo", "transport", "udp_port", "user", "video_port",
    ].sort());
    const byTitle = Object.fromEntries(context.groups.map(group => [group.title, group.fields.map(field => field[0])]));
    assert.deepEqual([...byTitle["OAK-D camera"]], ["oak", "oak_mode"]);
    assert.deepEqual([...byTitle["RealSense camera"]], ["realsense"]);
    assert.deepEqual([...byTitle["micro-ROS"]], ["transport", "udp_port", "domain_id"]);
    elements.s_udp_port = {value: "9999"};
    const profile = context.readProfile();
    assert.equal(profile.udp_port, 9999);
    assert.equal(profile.oak, true);
    assert.equal(profile.oak_mode, "custom");
    assert.equal(profile.host, "custom");
});
