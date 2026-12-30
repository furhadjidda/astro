const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const test = require("node:test");
const vm = require("node:vm");

const script = fs.readFileSync(path.join(__dirname, "static/modes.js"), "utf8");

function setup() {
    const calls = [], elements = {};
    const element = id => elements[id] ||= {
        value: "", checked: false, textContent: "", children: [],
        scrollHeight: 0, scrollTop: 0, clientHeight: 0,
        append(item) { this.children.push(item); },
        replaceChildren() { this.children = []; },
    };
    const context = {
        $: element,
        document: {createElement: () => ({textContent: "", value: ""})},
        J: (method, body) => ({method, body}),
        api: async (url, options) => {
            calls.push([url, options]);
            if (url === "/api/maps") return {maps: ["lab"], directory: "/maps"};
            if (url === "/api/modes") return {state: "idle", log: "<script>unsafe</script>"};
            return {};
        },
        setTimeout() {},
    };
    vm.runInNewContext(script, context);
    return {context, calls, elements, element};
}

test("mapping selects the optional IMU and passes the chosen Distrobox", async () => {
    const {context, calls, element} = setup();
    element("modeImu").checked = true;
    element("modeBox").value = "jazzy";
    await context.startWorkstationMode("map");
    const body = calls.find(([url]) => url === "/api/modes/start")[1].body;
    assert.equal(body.mode, "map_imu");
    assert.equal(body.distrobox, "jazzy");
    assert.equal(element("modeLog").textContent, "<script>unsafe</script>");
});

test("navigation passes the explicit map and bench confirmation", async () => {
    const {context, calls, element} = setup();
    element("modeMap").value = "lab";
    element("modeBench").checked = true;
    await context.startWorkstationMode("navigate");
    const body = calls.find(([url]) => url === "/api/modes/start")[1].body;
    assert.equal(body.map, "lab");
    assert.equal(body.bench_ack, true);
});

test("map names are inserted as text and no map is selected automatically", async () => {
    const {context, element} = setup();
    await context.refreshWorkstationMaps();
    assert.equal(element("modeMap").children[1].textContent, "lab");
    assert.equal(element("modeMap").value, "");
});
