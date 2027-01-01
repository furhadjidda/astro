const assert = require("node:assert/strict");
const test = require("node:test");
const {html, robotConsole} = require("./robot_console_fixture.js");

function streamOf(context) {
    const encoder = new TextEncoder();
    let push;
    const queue = [];
    context.fetch = async url => {
        assert.equal(url, "/api/robots/events");
        return {ok: true, body: {getReader: () => ({read: () => new Promise(resolve => {
            if (queue.length) resolve(queue.shift());
            else push = resolve;
        })})}};
    };
    const deliver = item => {
        if (!push) return queue.push(item);
        const resolve = push;
        push = null;
        resolve(item);
    };
    const end = () => deliver({done: true});
    const send = text => deliver({value: encoder.encode(text), done: false});
    return {send, end, settle: () => new Promise(resolve => setImmediate(resolve))};
}

test("one page stream keeps each robot's output separate across tab switches", async () => {
    const {context, add} = robotConsole();
    const stream = streamOf(context);
    const ready = context.openRobotChannel();
    await stream.settle();
    stream.send('{"type":"ready","client_id":"page"}\n');
    assert.equal(await ready, "page");
    const first = add("a", "Burger"), second = add("b", "Waffle");
    await first.monitors.serial.start();
    await second.monitors.serial.start();
    assert.equal(context.selected(), "b");
    stream.send('{"robot":"a","viewer":"serial","type":"data","value":"from a\\n"}\n{"robot":"b","viewer":"ser');
    await stream.settle();
    context.selectRobot("a");
    stream.send('ial","type":"data","value":"from b\\n"}\n{"type":"ping"}\n');
    await stream.settle();
    const text = robot => robot.element("serialOutput").children.map(line => line.textContent).join("");
    assert.match(text(first), /from a\n$/);
    assert.doesNotMatch(text(first), /from b/);
    assert.match(text(second), /from b\n$/);
    assert.doesNotMatch(text(second), /from a/);
    assert.equal(second.monitors.serial.isActive(), true);
    stream.end();
    await stream.settle();
    assert.equal(first.state, "disconnected");
    assert.match(second.element("serialStatus").textContent, /Console connection lost/);
    assert.equal(context.channel(), null);
});

test("late responses stay with the robot that asked and stop after it disconnects", async () => {
    const {context, add} = robotConsole();
    const first = add("a", "Burger"), second = add("b", "Waffle");
    first.topic = second.topic = "/scan";
    const pending = [];
    context.api = url => new Promise(resolve => pending.push({url, resolve}));
    const slow = context.queryRobotTopic(first, "hz");
    const latest = context.queryRobotTopic(first, "info");
    const other = context.queryRobotTopic(second, "echo");
    assert.match(pending[0].url, /^\/api\/robots\/a\/ros\/topic\?mode=hz&name=%2Fscan$/);
    assert.match(pending[2].url, /^\/api\/robots\/b\//);
    pending[1].resolve({text: "info for a"});
    pending[0].resolve({text: "stale rate"});
    await Promise.all([slow, latest]);
    assert.equal(first.element("topicOutput").textContent, "info for a");
    context.loseRobot(second, "gone");
    pending[2].resolve({text: "too late"});
    await other;
    assert.equal(second.element("topicOutput").textContent, "Running…");
});

test("an unreachable robot is marked unavailable without affecting the other", async () => {
    const {context, add} = robotConsole();
    const first = add("a", "Burger"), second = add("b", "Waffle");
    context.api = async url => {
        if (url.startsWith("/api/robots/a/")) throw Error("ssh timeout");
        return {load: [1, 1, 1], cpu_pct: 10, disk: {pct: "5%", used: 1}, mem: {used: 1, total: 2},
            temp_c: 40, uptime: "<b>up</b>"};
    };
    await Promise.all([context.refreshRobotStatus(first), context.refreshRobotStatus(second)]);
    assert.equal(first.state, "unavailable");
    assert.equal(first.detail, "ssh timeout");
    assert.equal(second.state, "connected");
    assert.match(second.element("stats").innerHTML, /&lt;b&gt;up/);
});

test("the session list detects lost, moved and retained connections", async () => {
    const {context, add, info} = robotConsole();
    const lost = add("a", "Burger"), moved = add("b", "Waffle");
    context.api = async () => [
        info("b", "Waffle", {client_id: "other"}),
        info("c", "Retained", {client_id: null, mode: {mode: "map", state: "running"}}),
    ];
    await context.refreshRobotSessions();
    assert.match(lost.detail, /no longer has this connection/);
    assert.match(moved.detail, /another console page/);
    assert.deepEqual([...context.others()].map(session => session.id), ["b", "c"]);
    const row = context.$("otherRobotList").children[1];
    assert.match(row.children[0].textContent, /Retained: map · running/);
    assert.equal(row.children[2].disabled, true);
});

test("a list requested before connecting does not drop the new robot", async () => {
    const {context, add} = robotConsole();
    let release;
    context.api = () => new Promise(resolve => { release = resolve; });
    const listing = context.refreshRobotSessions();
    context.api = async () => ({});
    const robot = add("a", "Burger");
    release([]);
    await listing;
    assert.equal(robot.state, "connected");
});

test("saved and manual connections send only their own target", async () => {
    const {context, info} = robotConsole();
    const stream = streamOf(context), bodies = [];
    stream.send('{"type":"ready","client_id":"page"}\n');
    context.api = async (url, options) => {
        if (options?.method === "POST") {
            bodies.push(options.body);
            return info(`r${bodies.length}`, "Robot");
        }
        return [];
    };
    context.profiles = [{id: "p1", name: "Lab", settings: {host: "lab.local"}, firmware: ["secret"]}];
    context.$("robotProfile").value = "p1";
    await context.connectSavedRobot();
    assert.deepEqual({...bodies[0]}, {profile_id: "p1", client_id: "page"});
    context.connectManualRobot();
    assert.match(context.$("robotFormMessage").textContent, /name, host, SSH user, namespace, ROS domain/);
    for (const [key, value] of Object.entries({name: "Bench", host: "bench.local", user: "astro",
        model: "burger", namespace: "robot_burger_1", domain_id: "0", firmware_device: "/dev/rak_19001_esp32s3"}))
        context.$(`manual_${key}`).value = value;
    await context.connectManualRobot();
    assert.equal(bodies[1].name, "Bench");
    assert.equal(bodies[1].settings.host, "bench.local");
    assert.equal(bodies[1].settings.domain_id, 0);
    assert.equal(context.robots.size, 2);
});

test("missing robot scripts are reported before creating a backend session", async () => {
    for (const missing of ["createRobotMonitors", "createWorkstation"]) {
        for (const action of ["connect", "attach"]) {
            const {context, info} = robotConsole();
            context[missing] = undefined;
            let openedChannel = false, sessionRequests = 0;
            context.fetch = async () => { openedChannel = true; };
            context.api = async (_url, options) => {
                if (options?.method === "POST") sessionRequests++;
                return [];
            };
            if (action === "connect") await context.connectRobot("Burger", {profile_id: "p1"});
            else await context.attachRobot(info("a", "Burger"));
            assert.equal(openedChannel, false, `${missing}: ${action}`);
            assert.equal(sessionRequests, 0, `${missing}: ${action}`);
            assert.match(context.$("robotAttempts").children[0].textContent, /hard.reload/i);
            assert.equal(context.robots.size, 0);
        }
    }
});

test("the console uses new script URLs instead of older cached files", () => {
    for (const name of ["dashboard", "serial", "modes", "robots"]) {
        assert.match(html, new RegExp(`<script src="/${name}\\.js\\?[^"]+"></script>`));
    }
});

test("leaving warns only while robots are connected and explains a running mode", () => {
    const {context, add, windowListeners} = robotConsole();
    const leave = () => {
        const event = {prevented: false, preventDefault() { this.prevented = true; }};
        windowListeners.beforeunload(event);
        return event.prevented;
    };
    assert.equal(leave(), false);
    const robot = add("a", "Burger", {mode: {mode: "navigate", state: "running"}});
    assert.equal(leave(), true);
    assert.match(robot.element("lifecycleNotice").textContent, /keeps running .* reattach/);
    assert.equal(robot.element("disconnectButton").disabled, true);
    robot.mode = null;
    context.renderRobots();
    assert.match(robot.element("lifecycleNotice").textContent, /releases the connection/);
    context.leaveRobots();
    assert.equal(leave(), false);
});

test("diagnostics name their source and never switch it silently", () => {
    const {context, add} = robotConsole();
    const sources = [];
    context.EventSource = class {
        constructor(url) { this.url = url; sources.push(this); }
        addEventListener(_type, listener) { this.target = listener; }
        close() { this.closed = true; }
    };
    const robot = add("a", "Burger");
    context.startDiagnostics();
    sources[0].target({data: '"astro@deploy.local"'});
    assert.match(context.$("diagnosticMessage").textContent, /Deployment profile \(astro@deploy\.local\)/);
    context.$("diagnosticSource").value = "a";
    context.selectDiagnosticSource();
    assert.equal(sources[1].url, "/api/robots/a/diagnostics/stream");
    context.startDiagnostics("deployment");
    assert.equal(sources.length, 2);
    context.removeRobot(robot);
    assert.equal(sources[1].closed, true);
    assert.equal(sources.length, 2);
    assert.match(context.$("diagnosticMessage").textContent, /Choose a source/);
});

test("the page has per-robot controls but no robot power buttons", () => {
    const template = html.slice(html.indexOf('<template id="robotTemplate">'), html.indexOf('<template id="firmwareTemplate">'));
    const names = [...template.matchAll(/data-(?:click|change|input|load|error)="(\w+)/g)].map(match => match[1]);
    const {context, add} = robotConsole();
    const actions = context.robotActions(add("a", "Burger"));
    assert.ok(names.length > 30);
    for (const name of names) assert.equal(typeof actions[name], "function", name);
    assert.doesNotMatch(html, /api\/robot\/|Reboot robot|Shutdown robot/);
});
