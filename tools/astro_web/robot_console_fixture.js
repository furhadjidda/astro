const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");

const read = name => fs.readFileSync(path.join(__dirname, "static", name), "utf8");
const html = read("index.html");
const images = html.slice(html.indexOf("const MODEL_IMAGES="), html.indexOf("\nfunction showDeployTarget()"));

class Element {
    constructor() {
        this.children = [];
        this.listeners = {};
        this.style = {};
        this.value = "";
        this.classList = {toggle() {}};
    }
    append(...items) { this.children.push(...items); }
    replaceChildren(...items) { this.children = items; }
    addEventListener(type, listener) { this.listeners[type] = listener; }
    setAttribute(name, value) { this[name] = value; }
    removeAttribute(name) { delete this[name]; }
    remove() { this.removed = true; }
}

// The real scripts with a minimal DOM; every robot panel gets its own element map.
function robotConsole() {
    const elements = {}, calls = [], windowListeners = {};
    const context = {
        $: id => elements[id] ||= new Element(),
        document: {createElement: () => new Element()},
        window: {addEventListener: (type, listener) => { windowListeners[type] = listener; }},
        Option: class { constructor(text, value) { this.text = text; this.value = value; } },
        J: (method, body) => ({method, body}),
        api: async (url, options) => { calls.push([url, options]); return url.endsWith("/logs") ? [] : {}; },
        confirm: () => true, tab() {}, setTimeout() {}, setInterval() {},
        clearTimeout() {}, clearInterval() {},
        AbortController, TextDecoder, Map, Set, Date, Number, JSON,
    };
    vm.runInNewContext(`${images}
        ${["dashboard.js", "serial.js", "modes.js", "robots.js"].map(read).join("\n")}
        buildRobotPanel = robot => {
            robot.root = new Element();
            robot.element = id => {
                if (!robot.elements.has(id)) robot.elements.set(id, new Element());
                return robot.elements.get(id);
            };
            robot.monitors = createRobotMonitors(robot);
            robot.workstation = createWorkstation(robot);
        };
        refreshRobot = () => {};
        globalThis.robots = robots;
        globalThis.selected = () => selectedRobot;
        globalThis.others = () => otherRobotSessions;
        globalThis.channel = () => robotChannel;
    `, Object.assign(context, {Element}));
    const info = (id, name, extra = {}) => ({
        id, name, client_id: "page", mode: null,
        settings: {host: `${id}.local`, user: "astro", model: "burger", namespace: `robot_${id}`,
            domain_id: 10, firmware_device: "/dev/rak_19001_esp32s3"},
        ...extra,
    });
    return {
        context, elements, calls, windowListeners, info,
        add: (id, name, extra) => context.addRobot(info(id, name, extra)),
    };
}

module.exports = {html, robotConsole};
