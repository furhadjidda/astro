const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const test = require("node:test");
const vm = require("node:vm");

const html = fs.readFileSync(path.join(__dirname, "static/index.html"), "utf8");
const images = html.slice(html.indexOf("const MODEL_IMAGES="), html.indexOf("\nfunction buildForm()"));
const code = html.slice(html.indexOf("let versionEpoch=0"), html.indexOf("\nconst gb="));
const consoleVersion = html.slice(html.indexOf("async function refreshConsoleVersion()"), html.indexOf("refreshConsoleVersion();api("));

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

test("versions update independently and outdated requests cannot overwrite them", async () => {
    const elements = {};
    const pending = [];
    const context = {
        $: id => elements[id] ||= {removeAttribute(name) { delete this[name]; }},
        api: () => new Promise(resolve => pending.push(resolve)),
    };
    vm.runInNewContext(`${images} ${code}; globalThis.refresh=refreshVersions; globalThis.clear=clearVersions`, context);
    const old = context.refresh();
    context.clear();
    const current = context.refresh();
    pending[1]({pi: {version: "1.2.3"}, rak: {version: null, detail: "Offline"}, model: {value: "burger"}});
    await current;
    pending[0]({pi: {version: "0.1.0"}, rak: {version: "0.1.0"}, model: {value: "waffle"}});
    await old;
    assert.equal(elements.piVersion.textContent, "Pi: 1.2.3");
    assert.equal(elements.rakVersion.textContent, "RAK: unknown");
    assert.equal(elements.rakVersion.title, "Offline");
    assert.equal(elements.robotModel.textContent, "Model: burger");
    assert.equal(elements.identifiedModelImage.src, "/images/burger.png");
    assert.equal(elements.identifiedModelImage.alt, "Burger robot");
    assert.equal(elements.identifiedModelImage.hidden, false);
});

test("failed refresh clears previously displayed versions", async () => {
    const elements = {};
    const context = {
        $: id => elements[id] ||= {removeAttribute(name) { delete this[name]; }},
        api: async () => { throw Error("Robot unavailable"); },
    };
    vm.runInNewContext(`${images} ${code}; globalThis.refresh=refreshVersions`, context);
    await context.refresh();
    assert.equal(elements.piVersion.textContent, "Pi: unknown");
    assert.equal(elements.rakVersion.textContent, "RAK: unknown");
    assert.equal(elements.rakVersion.title, "Robot unavailable");
    assert.equal(elements.robotModel.textContent, "Model: unknown");
    assert.equal(elements.robotModel.title, "Robot unavailable");
    assert.equal(elements.identifiedModelImage.hidden, true);
});

test("running model image changes and clears when the model becomes unknown", () => {
    const elements = {};
    const context = {$: id => elements[id] ||= {removeAttribute(name) { delete this[name]; }}};
    vm.runInNewContext(`${images} ${code}; globalThis.show=showModel`, context);
    context.show({value: "waffle"});
    assert.equal(elements.identifiedModelImage.src, "/images/waffle.png");
    context.show({value: null, detail: "Offline"});
    assert.equal(elements.identifiedModelImage.hidden, true);
    assert.equal(elements.identifiedModelImage.src, undefined);
    assert.equal(elements.identifiedModel.title, "Offline");
});
