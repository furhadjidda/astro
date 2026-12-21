const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const test = require("node:test");
const vm = require("node:vm");

const html = fs.readFileSync(path.join(__dirname, "static/index.html"), "utf8");
const save = html.slice(html.indexOf("async function saveS()"), html.indexOf("\nasync function run(a)"));
const run = html.slice(html.indexOf("async function run(a)"), html.indexOf("const cancel="));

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
