const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const test = require("node:test");
const vm = require("node:vm");

const html = fs.readFileSync(path.join(__dirname, "static/index.html"), "utf8");
const save = html.slice(html.indexOf("async function saveS()"), html.indexOf("\nasync function run(a)"));
const run = html.slice(html.indexOf("async function run(a)"), html.indexOf("async function cancel()"));
const fields = html.slice(html.indexOf("const GROUPS="), html.indexOf("\nfunction buildForm()"));
const namespaceSync = html.slice(html.indexOf("const MODEL_NAMESPACES="), html.indexOf("const MODEL_IMAGES="));
const read = html.slice(html.indexOf("const readS="), html.indexOf(";async function saveS()"));
const build = html.slice(html.indexOf("function buildForm()"), html.indexOf("const readS="));
const namedProfiles = "const renderRobotProfiles=()=>{};" + html.slice(html.indexOf("let profiles=[];"), html.indexOf("\nlet conf=null;"));
const firmwareUI = html.slice(html.indexOf("let conf=null;"), html.indexOf("async function refreshConsoleVersion()"));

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
        diagnosticTargetKey: settings => JSON.stringify([settings.user, settings.host, settings.remote_dir]),
        startDiagnostics: () => calls.push(["startDiagnostics"]),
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

test("saving a changed target restarts diagnostics", async () => {
    const calls = [];
    const elements = {};
    const context = {
        $: id => elements[id] ||= {},
        readS: () => ({user: "astro", host: "new.local", remote_dir: "astro"}),
        J: (method, body) => ({method, body}),
        api: async (_url, options) => options.body,
        diagnosticTargetKey: settings => JSON.stringify([settings.user, settings.host, settings.remote_dir]),
        startDiagnostics: () => calls.push("restart"),
    };
    vm.runInNewContext(`let S={user:'astro',host:'old.local',remote_dir:'astro'}; ${save} globalThis.save=saveS;`, context);
    assert.equal(await context.save(), true);
    assert.deepEqual(calls, ["restart"]);
});

test("legacy visualization controls are not included in the deployment form", () => {
    const elements = {};
    const context = {$: id => elements[id] ||= {value: "", checked: false}};
    vm.runInNewContext(`${fields} ${read}; globalThis.readProfile=readS;`, context);
    assert.equal(context.readProfile().foxglove, undefined);
    assert.equal(context.readProfile().video_port, undefined);
    assert.doesNotMatch(html, /section id="video"|api\/video\//);
});

test("the RealSense checkbox and mode are included in the saved profile", () => {
    const elements = {};
    const context = {$: id => elements[id] ||= {value: "", checked: false}};
    vm.runInNewContext(`${fields} ${read}; globalThis.readProfile=readS;`, context);
    assert.equal(context.readProfile().realsense, false);
    elements.s_realsense.checked = true;
    elements.s_realsense_mode.value = "rgbd";
    assert.equal(context.readProfile().realsense, true);
    assert.equal(context.readProfile().realsense_mode, "rgbd");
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
        "domain_id", "firmware_device", "flash",
        "host", "lidar", "model", "namespace", "oak", "oak_mode", "publish_odom_tf",
        "realsense", "realsense_mode", "transport", "udp_port", "user",
    ].sort());
    assert.doesNotMatch(html, /Paths and build/);
    const byTitle = Object.fromEntries(context.groups.map(group => [group.title, group.fields.map(field => field[0])]));
    assert.deepEqual([...byTitle["OAK-D camera"]], ["oak", "oak_mode"]);
    assert.deepEqual([...byTitle["RealSense camera"]], ["realsense", "realsense_mode"]);
    assert.deepEqual([...byTitle["Odometry TF"]], ["publish_odom_tf"]);
    assert.deepEqual([...byTitle["micro-ROS"]], ["transport", "udp_port", "domain_id"]);
    elements.s_udp_port = {value: "9999"};
    const profile = context.readProfile();
    assert.equal(profile.udp_port, 9999);
    assert.equal(profile.oak, true);
    assert.equal(profile.publish_odom_tf, true);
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
        deleteProfile: {disabled: true},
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
        showIgnoredOptions: () => {},
        diagnosticTargetKey: settings => JSON.stringify([settings.user, settings.host, settings.remote_dir]),
        startDiagnostics: () => calls.push(["startDiagnostics"]),
    };
    vm.runInNewContext(`let S={},conf=null,confSource=null; ${namedProfiles}; globalThis.refresh=refreshProfiles; globalThis.load=loadNamedProfile; globalThis.current=()=>S;`, context);
    await context.refresh("2");
    assert.equal(elements.savedProfiles.children[1].textContent, "Lab · burger · robot_burger_2");
    assert.equal(elements.savedProfiles.children[2].textContent, "Lab · waffle · robot_waffle_3");
    await context.load();
    assert.equal(calls[1][0], "/api/profiles/2/load");
    assert.equal(context.current().host, "waffle.local");
    assert.equal(elements.profileName.value, "Lab");
    assert.equal(calls[2][0], "startDiagnostics");
    assert.equal(calls[3][0], "buildForm");
});

test("deleting a named profile requires confirmation and refreshes the list", async () => {
    const elements = {
        savedProfiles: {value: "1", replaceChildren() {}, append() {}},
        deleteProfile: {disabled: false},
        profileMessage: {},
    };
    const calls = [];
    let confirmed = false;
    const context = {
        document: {createElement: () => ({})},
        $: id => elements[id],
        api: async (url, options) => {
            calls.push([url, options]);
            return options?.method === "DELETE" ? {deleted: true} : [];
        },
        confirm: () => confirmed,
    };
    vm.runInNewContext(`${namedProfiles}; profiles=[{id:'1',name:'Lab',settings:{model:'waffle',namespace:'robot1'}}]; globalThis.remove=deleteNamedProfile;`, context);

    await context.remove();
    assert.equal(calls.length, 0);

    confirmed = true;
    await context.remove();
    assert.equal(calls[0][0], "/api/profiles/1");
    assert.equal(calls[0][1].method, "DELETE");
    assert.equal(calls[1][0], "/api/profiles");
    assert.equal(elements.savedProfiles.value, "");
    assert.equal(elements.deleteProfile.disabled, true);
    assert.equal(elements.profileMessage.textContent, "Named profile deleted; active deployment settings unchanged");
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

test("legacy profiles warn before restoring firmware to this checkout", async () => {
    let message = "";
    const elements = {savedProfiles: {value: "1"}, profileMessage: {}};
    const context = {
        $: id => elements[id],
        confirm: text => { message = text; return false; },
        api: async () => { throw Error("load must not start"); },
    };
    vm.runInNewContext(`let S={}; ${namedProfiles}; profiles=[{id:'1',settings:{_ignored_options:['fw_dir','remote_dir']}}]; globalThis.load=loadNamedProfile;`, context);
    await context.load();
    assert.match(message, /fw_dir, remote_dir/);
    assert.match(message, /restored to this checkout/);
});

test("active legacy settings show the defaults warning", () => {
    const warning = {hidden: true, textContent: ""};
    const code = html.slice(html.indexOf("function showIgnoredOptions()"), html.indexOf("\nlet profiles=[];"));
    const context = {$: () => warning};
    vm.runInNewContext(`let S={_ignored_options:['repo','extra_make']}; ${code}; showIgnoredOptions();`, context);
    assert.equal(warning.hidden, false);
    assert.match(warning.textContent, /repo, extra_make/);
});

test("building a loaded profile preserves its custom namespace", () => {
    const elements = {deployTarget: {}, form: {innerHTML: "", append() {}}, firmwareTemplate: {content: {cloneNode: () => ({})}}, legacyWarning: {}};
    const context = {
        $: id => elements[id],
        showHardwareImage: () => {},
        readS: () => ({user: "astro", host: "deploy.local", model: "burger", namespace: "robot1"}),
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
    assert.match(elements.deployTarget.textContent, /astro@deploy\.local · burger · robot1/);
});

test("saving a duplicate profile requires confirmation before overwriting", async () => {
    const settings = {model: "burger", namespace: "robot1", host: "new.local"};
    const elements = {profileName: {value: " Lab "}, profileMessage: {}, savedProfiles: {
        value: "", replaceChildren() {}, append() {},
    }, deleteProfile: {disabled: true}};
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
    const elements = {c0: {value: "edited"}};
    let requests = 0;
    const context = {
        $: id => elements[id],
        api: async () => { requests++; throw Error("unexpected request"); },
        J: (method, body) => ({method, body}),
    };
    vm.runInNewContext(`${firmwareUI}; conf={items:[{key:'CONFIG_EXAMPLE',value:'original'}]}; globalThis.snapshot=firmwareForProfile; globalThis.open=loadConf;`, context);
    await context.open();
    assert.equal((await context.snapshot())[0].value, "edited");
    assert.equal(requests, 0);
});

test("profile saving reads checkout firmware if the editor was not opened", async () => {
    const context = {
        api: async url => {
            assert.equal(url, "/api/localconf");
            return {items: [{key: "CONFIG_EXAMPLE", value: "saved"}]};
        },
    };
    vm.runInNewContext(`${firmwareUI}; globalThis.snapshot=firmwareForProfile;`, context);
    assert.equal((await context.snapshot())[0].value, "saved");
});

test("firmware editor reads and writes the checkout configuration", async () => {
    const elements = {cp: {}, cf: {}, cm: {}, c0: {value: "edited"}};
    const calls = [];
    const context = {
        $: id => elements[id],
        J: (method, body) => ({method, body}),
        api: async (url, options) => {
            calls.push([url, options]);
            return options ? {gitignored: true} : {path: "checkout/local.conf", exists: false, items: [{key: "CONFIG_EXAMPLE", value: "saved"}]};
        },
    };
    vm.runInNewContext(`${firmwareUI}; globalThis.open=loadConf; globalThis.write=saveConf;`, context);
    await context.open();
    assert.equal(calls[0][0], "/api/localconf");
    await context.write();
    assert.equal(calls[1][1].body.items[0].value, "edited");
    assert.match(elements.cm.textContent, /local.conf written/);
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
        refreshRobots() {}, refreshOverlay() {},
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

test("quick deploy submits the selected package and starts its timer", async () => {
    const {start, calls, elements} = setup(false);
    await start("overlay-deploy?package=robot_bringup");
    assert.equal(calls[1][0], "/api/run/overlay-deploy?package=robot_bringup");
    assert.equal(elements.elapsed.textContent, "Elapsed: 00:00");
});

test("quick deploy requires a package selection", async () => {
    const code = html.slice(html.indexOf("function runOverlay()"), html.indexOf("\nasync function run(a)"));
    const elements = {overlayPackage: {value: ""}, overlayStatus: {}};
    const calls = [];
    const context = {$: id => elements[id], run: action => calls.push(action)};
    vm.runInNewContext(`${code}; globalThis.start=runOverlay;`, context);
    context.start();
    assert.equal(calls.length, 0);
    assert.match(elements.overlayStatus.textContent, /Select the package/);
    elements.overlayPackage.value = "robot_bringup";
    context.start();
    assert.equal(calls[0], "overlay-deploy?package=robot_bringup");
});

test("reopening detects saved setup and explains incomplete setup without launching a job", async () => {
    const code = html.slice(html.indexOf("async function refreshOverlay()"), html.indexOf("\nfunction runOverlay()"));
    const elements = {
        overlayPackage: {value: "robot_bringup", replaceChildren() {}},
        overlayDeploy: {}, overlayReset: {}, overlayStatus: {},
    };
    let state = {
        packages: ["robot_bringup"], baseline: "2026-12-31T12:00:00Z",
        deployed: ["robot_bringup"], message: "Saved setup found. No setup needed.",
    };
    const context = {
        $: id => elements[id],
        Option: class {},
        api: async url => {
            assert.equal(url, "/api/overlay");
            return state;
        },
    };
    vm.runInNewContext(`${code}; globalThis.refresh=refreshOverlay;`, context);
    await context.refresh();
    assert.equal(elements.overlayDeploy.disabled, false);
    assert.equal(elements.overlayReset.disabled, false);
    assert.match(elements.overlayStatus.textContent, /No setup needed/);
    state = {...state, baseline: null, message: "Previous setup did not finish."};
    await context.refresh();
    assert.equal(elements.overlayDeploy.disabled, true);
    assert.equal(elements.overlayStatus.textContent, state.message);
});
