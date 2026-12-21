const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const test = require("node:test");
const vm = require("node:vm");

const html = fs.readFileSync(path.join(__dirname, "static/index.html"), "utf8");
const code = html.slice(html.indexOf("let versionEpoch=0"), html.indexOf("\nconst gb="));

test("versions update independently and outdated requests cannot overwrite them", async () => {
    const elements = {};
    const pending = [];
    const context = {
        $: id => elements[id] ||= {},
        api: () => new Promise(resolve => pending.push(resolve)),
    };
    vm.runInNewContext(`${code}; globalThis.refresh=refreshVersions; globalThis.clear=clearVersions`, context);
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
});

test("failed refresh clears previously displayed versions", async () => {
    const elements = {};
    const context = {
        $: id => elements[id] ||= {},
        api: async () => { throw Error("Robot unavailable"); },
    };
    vm.runInNewContext(`${code}; globalThis.refresh=refreshVersions`, context);
    await context.refresh();
    assert.equal(elements.piVersion.textContent, "Pi: unknown");
    assert.equal(elements.rakVersion.textContent, "RAK: unknown");
    assert.equal(elements.rakVersion.title, "Robot unavailable");
    assert.equal(elements.robotModel.textContent, "Model: unknown");
    assert.equal(elements.robotModel.title, "Robot unavailable");
});
