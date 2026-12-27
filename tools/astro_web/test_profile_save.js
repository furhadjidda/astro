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
const build = html.slice(html.indexOf("function buildForm()"), html.indexOf("const readS="));
const namedProfiles = html.slice(html.indexOf("let profiles=[];"), html.indexOf("\nlet versionEpoch="));
const firmwareUI = html.slice(html.indexOf("let conf=null,confSource=null;"), html.indexOf("async function refreshConsoleVersion()"));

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

test("legacy visualization controls are not included in the deployment form", () => {
    const elements = {};
    const context = {$: id => elements[id] ||= {value: "", checked: false}};
    vm.runInNewContext(`${fields} ${read}; globalThis.readProfile=readS;`, context);
    assert.equal(context.readProfile().foxglove, undefined);
    assert.equal(context.readProfile().video_port, undefined);
    assert.doesNotMatch(html, /section id="video"|api\/video\//);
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
        "domain_id", "extra_make", "firmware_device", "flash", "fw_dir",
        "host", "lidar", "model", "namespace", "oak", "oak_mode", "remote_dir",
        "realsense", "repo", "transport", "udp_port", "user",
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

test("named profiles display model and namespace and load the selected robot", async () => {
    const saved = [
        {id: "1", name: "Lab", settings: {model: "burger", namespace: "robot_burger_2", host: "burger.local"}},
        {id: "2", name: "Lab", settings: {model: "waffle", namespace: "robot_waffle_3", host: "waffle.local"}},
    ];
    const elements = {
        savedProfiles: {value: "", children: [], replaceChildren() { this.children = []; }, append(child) { this.children.push(child); }},
        profileName: {value: ""},
        profileMessage: {}, sm: {}, conn: {}, cf: {}, cp: {}, cm: {},
    };
    const calls = [];
    const context = {
        document: {createElement: () => ({})},
        $: id => elements[id],
        api: async (url, options) => {
            calls.push([url, options]);
            return url === "/api/profiles" ? saved : {settings: saved[1].settings, firmware: {gitignored: true}};
        },
        J: (method, body) => ({method, body}),
        confirm: () => true,
        buildForm: () => calls.push(["buildForm"]),
        clearVersions: () => {},
        refreshVersions: () => {},
    };
    vm.runInNewContext(`let S={},conf=null,confSource=null; ${namedProfiles}; globalThis.refresh=refreshProfiles; globalThis.load=loadNamedProfile; globalThis.current=()=>S;`, context);
    await context.refresh("2");
    assert.equal(elements.savedProfiles.children[1].textContent, "Lab · burger · robot_burger_2");
    assert.equal(elements.savedProfiles.children[2].textContent, "Lab · waffle · robot_waffle_3");
    await context.load();
    assert.equal(calls[1][0], "/api/profiles/2/load");
    assert.equal(context.current().host, "waffle.local");
    assert.equal(elements.profileName.value, "Lab");
    assert.equal(calls[2][0], "buildForm");
});

test("a failed profile load leaves the current form unchanged", async () => {
    const elements = {savedProfiles: {value: "1"}, profileMessage: {}};
    let built = false;
    const context = {
        $: id => elements[id],
        api: async () => { throw Error("load failed"); },
        J: (method, body) => ({method, body}),
        confirm: () => true,
        buildForm: () => { built = true; },
    };
    vm.runInNewContext(`let S={host:'old'}; ${namedProfiles}; profiles=[{id:'1',name:'Lab',settings:{host:'new'}}]; globalThis.load=loadNamedProfile; globalThis.current=()=>S;`, context);
    await context.load();
    assert.equal(context.current().host, "old");
    assert.equal(built, false);
    assert.equal(elements.profileMessage.textContent, "load failed");
});

test("building a loaded profile preserves its custom namespace", () => {
    const elements = {form: {innerHTML: "", append() {}}, firmwareTemplate: {content: {cloneNode: () => ({})}}, legacyWarning: {}};
    const context = {
        $: id => elements[id],
        showHardwareImage: () => {},
        document: {createElement: () => ({
            set innerHTML(value) {
                for (const match of value.matchAll(/id="([^"]+)"/g)) {
                    elements[match[1]] = {value: "", checked: false, addEventListener() {}, removeAttribute() {}};
                }
            },
            querySelector: () => ({append() {}}),
            append() {},
        })},
    };
    vm.runInNewContext(`let S={model:'burger',namespace:'robot1'}; ${fields} ${build}; globalThis.build=buildForm;`, context);
    context.build();
    assert.equal(elements.s_namespace.value, "robot1");
});

test("saving a duplicate profile requires confirmation before overwriting", async () => {
    const settings = {model: "burger", namespace: "robot1", host: "new.local"};
    const elements = {profileName: {value: " Lab "}, profileMessage: {}, savedProfiles: {
        value: "", replaceChildren() {}, append() {},
    }};
    const calls = [];
    let confirmed = false;
    const context = {
        $: id => elements[id],
        document: {createElement: () => ({})},
        api: async (url, options) => {
            calls.push([url, options]);
            return options ? {id: "1"} : [];
        },
        J: (method, body) => ({method, body}),
        readS: () => settings,
        firmwareForProfile: async () => [{key: "CONFIG_EXAMPLE", value: "edited"}],
        confirm: () => confirmed,
    };
    vm.runInNewContext(`let S={}; ${namedProfiles}; profiles=[{id:'1',name:'Lab',settings:{model:'burger',namespace:'robot1'}}]; globalThis.save=saveNamedProfile;`, context);
    await context.save();
    assert.equal(calls.length, 0);
    confirmed = true;
    await context.save();
    assert.equal(calls[0][1].body.name, "Lab");
    assert.equal(calls[0][1].body.overwrite, true);
    assert.equal(calls[0][1].body.settings.namespace, "robot1");
    assert.equal(calls[0][1].body.firmware[0].value, "edited");
    assert.equal(elements.profileMessage.textContent, "Named profile saved");
});

test("profile saving uses unsaved firmware edits and does not lose them on tab return", async () => {
    const settings = {repo: ".", fw_dir: "firmware"};
    const elements = {c0: {value: "edited"}};
    let requests = 0;
    const context = {
        $: id => elements[id],
        api: async () => { requests++; throw Error("unexpected request"); },
        J: (method, body) => ({method, body}),
        readS: () => settings,
    };
    vm.runInNewContext(`let S={repo:'.',fw_dir:'firmware'}; ${firmwareUI}; conf={items:[{key:'CONFIG_EXAMPLE',value:'original'}]}; confSource=firmwareSource(S); globalThis.snapshot=firmwareForProfile; globalThis.open=loadConf;`, context);
    await context.open();
    assert.equal((await context.snapshot(settings))[0].value, "edited");
    assert.equal(requests, 0);
    await assert.rejects(context.snapshot({repo: ".", fw_dir: "other"}), /unsaved firmware edits/);
});

test("profile saving reads firmware from its selected path if the tab was not opened", async () => {
    const settings = {repo: ".", fw_dir: "other"};
    const context = {
        api: async (url, options) => {
            assert.equal(url, "/api/localconf/read");
            assert.equal(options.body.settings.fw_dir, "other");
            return {items: [{key: "CONFIG_EXAMPLE", value: "saved"}]};
        },
        J: (method, body) => ({method, body}),
    };
    vm.runInNewContext(`${firmwareUI}; globalThis.snapshot=firmwareForProfile;`, context);
    assert.equal((await context.snapshot(settings))[0].value, "saved");
});

test("firmware editor reads the selected path and refuses to write another active path", async () => {
    let settings = {repo: ".", fw_dir: "new", host: "robot.local"};
    const elements = {cp: {}, cf: {}, cm: {}, c0: {value: "edited"}};
    const calls = [];
    const context = {
        $: id => elements[id],
        readS: () => settings,
        J: (method, body) => ({method, body}),
        api: async (url, options) => {
            calls.push([url, options]);
            return {path: "new/local.conf", exists: false, items: [{key: "CONFIG_EXAMPLE", value: "saved"}]};
        },
    };
    vm.runInNewContext(`let S={repo:'.',fw_dir:'old'}; ${firmwareUI}; globalThis.open=loadConf; globalThis.write=saveConf;`, context);
    await context.open();
    assert.equal(calls[0][1].body.settings.fw_dir, "new");
    await context.write();
    assert.equal(calls.length, 1);
    assert.match(elements.cm.textContent, /Save the matching deployment path/);
    settings = {...settings, fw_dir: "other"};
    await context.open();
    assert.match(elements.cp.textContent, /unsaved firmware edits/);
});

test("deployment timer renders streamed elapsed time and freezes on completion", () => {
    const code = html.slice(html.indexOf("function formatElapsed"), html.indexOf("\nlet profiles=[];"));
    const elements = {log: {}, ph: {}, pc: {}, elapsed: {}, bar: {
        classList: {toggle() {}, remove() {}}, firstElementChild: {style: {}},
    }};
    let source;
    const context = {
        $: id => elements[id],
        EventSource: class {
            constructor() { source = this; }
            addEventListener(_name, listener) { this.state = listener; }
            close() { this.closed = true; }
        },
        clearVersions() {}, refreshVersions() {},
    };
    vm.runInNewContext(`let job='job1'; ${code}; globalThis.follow=follow; globalThis.format=formatElapsed;`, context);
    assert.equal(context.format(3666), "1:01:06");
    context.follow("job1");
    source.state({data: JSON.stringify({phase: "Building", pct: 10, done: false, elapsed: 61})});
    assert.equal(elements.elapsed.textContent, "Elapsed: 01:01");
    source.onerror();
    assert.match(elements.ph.textContent, /interrupted/);
    source.state({data: JSON.stringify({phase: "Done", pct: 100, done: true, rc: 0, elapsed: 62})});
    assert.equal(elements.elapsed.textContent, "Elapsed: 01:02");
    assert.equal(elements.ph.textContent, "Completed");
    assert.equal(source.closed, true);
});
