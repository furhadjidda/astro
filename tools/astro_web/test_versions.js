const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const test = require("node:test");
const vm = require("node:vm");

const html = fs.readFileSync(path.join(__dirname, "static/index.html"), "utf8");
const {robotConsole} = require("./robot_console_fixture.js");
const consoleVersion = html.slice(html.indexOf("async function refreshConsoleVersion()"), html.indexOf("refreshConsoleVersion();tab("));

test("console version displays independently and reports lookup errors", async () => {
    const element = {};
    let fail = false;
    const context = {
        $: () => element,
        api: async () => {
            if (fail) throw Error("version unavailable");
            return {version: "1.2.3"};
        },
    };
    vm.runInNewContext(`${consoleVersion}; globalThis.refresh=refreshConsoleVersion;`, context);
    await context.refresh();
    assert.equal(element.textContent, "Console: 1.2.3");
    fail = true;
    await context.refresh();
    assert.equal(element.textContent, "Console: unknown");
    assert.equal(element.title, "version unavailable");
});

const model = value => ({value, detail: value ? null : "Offline"});

test("versions stay with their robot and outdated requests cannot overwrite them", async () => {
    const {context, add} = robotConsole();
    const first = add("a", "Burger"), second = add("b", "Waffle");
    const pending = [];
    context.api = url => new Promise(resolve => pending.push({url, resolve}));
    const old = context.refreshRobotVersions(first);
    const current = context.refreshRobotVersions(first);
    const other = context.refreshRobotVersions(second);
    assert.deepEqual(pending.map(item => item.url),
        ["/api/robots/a/versions", "/api/robots/a/versions", "/api/robots/b/versions"]);
    pending[2].resolve({pi: {version: "3.0.0"}, rak: {version: "3.1.0"}, model: model("waffle")});
    await other;
    pending[1].resolve({pi: {version: "1.2.3"}, rak: {version: null, detail: "No board"}, model: model("burger")});
    await current;
    pending[0].resolve({pi: {version: "0.1.0"}, rak: {version: "0.1.0"}, model: model("waffle")});
    await old;
    assert.equal(first.element("piVersion").textContent, "Pi: 1.2.3");
    assert.equal(first.element("rakVersion").textContent, "RAK: unknown");
    assert.equal(first.element("rakVersion").title, "No board");
    assert.equal(first.element("identifiedModelImage").src, "/images/burger.png");
    assert.equal(second.element("piVersion").textContent, "Pi: 3.0.0");
    assert.equal(second.element("identifiedModelImage").src, "/images/waffle.png");
});

test("a failed version refresh clears the previous values", async () => {
    const {context, add} = robotConsole();
    const robot = add("a", "Burger");
    context.api = async () => ({pi: {version: "1.2.3"}, rak: {version: "1.2.3"}, model: model("burger")});
    await context.refreshRobotVersions(robot);
    context.api = async () => { throw Error("Robot unavailable"); };
    await context.refreshRobotVersions(robot);
    assert.equal(robot.element("piVersion").textContent, "Pi: unknown");
    assert.equal(robot.element("rakVersion").title, "Robot unavailable");
    assert.equal(robot.element("robotModel").textContent, "Model: unknown");
    assert.equal(robot.element("identifiedModelImage").hidden, true);
    assert.equal(robot.element("identifiedModelImage").src, undefined);
});
