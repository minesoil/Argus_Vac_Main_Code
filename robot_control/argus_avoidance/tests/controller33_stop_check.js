// Direct-page Stop regression. Every request, clock and browser surface is fake.
"use strict";

const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");

const code = fs.readFileSync(path.join(__dirname, "../argus_avoidance/v33/web/control.js"), "utf8");
const noop = () => {};

async function settled(promise) {
  let result;
  Promise.resolve(promise).then(() => { result = {}; }, error => { result = {error}; });
  for (let turn = 0; turn < 20 && !result; turn++) await Promise.resolve();
  assert.ok(result, "operation waited for an unsettled fake response");
  if ("error" in result) throw result.error;
}

function fixture({allowArm = false, allowNeutralDrive = false} = {}) {
  const elements = new Map(), timers = new Map(), awaiting = [], unexpected = [];
  const listeners = new Map(), requests = [];
  let time = 1000, timerId = 0, captures = 0;
  function element(id) {
    if (!elements.has(id)) elements.set(id, {
      attributes: {}, style: {}, options: [], value: id === "mode" ? "manual" : "35",
      setAttribute(name, value) { this.attributes[name] = String(value); },
      addEventListener: noop, remove: noop,
      setPointerCapture(id) { captures++; this.pointerId = id; },
      hasPointerCapture(id) { return this.pointerId === id; },
      releasePointerCapture(id) { if (this.pointerId === id) this.pointerId = null; },
      getBoundingClientRect: () => ({left: 0, top: 0, width: 100, height: 100}),
    });
    return elements.get(id);
  }
  async function fetchFake(url, options) {
    requests.push(url);
    if (url !== "/state" && url !== "/stop" && !(allowArm && url === "/manual/arm")
        && !(allowNeutralDrive && url === "/drive")) {
      unexpected.push(url);
      throw Error("Unexpected fake endpoint " + url);
    }
    assert.equal(options.method, url === "/state" ? "GET" : "POST");
    assert.equal(options.headers["X-Argus-Direct"], "1");
    assert.equal(options.headers.Authorization, undefined);
    if (url === "/stop") assert.equal(options.body, "{}");
    if (url === "/manual/arm") assert.deepEqual(JSON.parse(options.body), {epoch: 1});
    if (url === "/drive") {
      assert.deepEqual(JSON.parse(options.body), {session: "fake-neutral", seq: 1, l: 0, r: 0});
    }
    return new Promise((resolve, reject) => {
      options.signal.addEventListener("abort", () => reject(Error("Virtual timeout")), {once: true});
      awaiting.push({url, respond: (data) => resolve({ok: true, json: () => data})});
    });
  }
  const sandbox = vm.createContext({
    location: {protocol: "http:"},
    window: {addEventListener(name, callback) { listeners.set(name, callback); },
      confirm() { throw Error("Unexpected network prompt"); }},
    document: {documentElement: {dataset: {direct: "1"}}, hidden: false,
      getElementById: element, querySelectorAll: () => [], addEventListener: noop},
    performance: {now: () => time}, setInterval: noop,
    setTimeout(fn, delay) { timers.set(++timerId, {fn, delay}); return timerId; },
    clearTimeout(id) { timers.delete(id); },
    AbortController, fetch: fetchFake,
  });
  vm.runInContext(code, sandbox, {filename: "control.js"});
  return {
    element, sandbox, unexpected, listeners, requests,
    read(expression) { return vm.runInContext(expression, sandbox); },
    take(url) {
      const call = awaiting.shift();
      assert.equal(call?.url, url);
      return call.respond;
    },
    pendingRequests() { return awaiting.length; },
    timersAt(delay) { return [...timers.values()].filter(timer => timer.delay === delay).length; },
    stopTimeout() {
      // Run only the Stop request's fake timer. Never run the media loops.
      const timer = [...timers.values()].find(({delay}) => delay === 800);
      assert.ok(timer, "missing Stop deadline");
      time += timer.delay;
      timer.fn();
    },
    async blockedPointer() {
      const before = captures;
      this.read("lastTime = performance.now()");
      await settled(element("stick").onpointerdown({isPrimary: true, button: 0, pointerId: 1,
        clientX: 50, clientY: 0}));
      assert.equal(captures, before, "inhibited pointer acquired capture");
      assert.equal(this.read("active"), null);
      assert.deepEqual(unexpected, []);
      this.read("lastTime = 0");
    },
  };
}

function state(reason, available = ["manual"]) {
  return {simulation: false, drive_enabled: true, development_enabled: true, mode: "stopped",
    reason, available, navigation: {state: "READY"}, stop_confirmed: true, epoch: 1};
}

async function finishPoll(page) {
  for (let turn = 0; turn < 20 && page.read("polling"); turn++) await Promise.resolve();
  assert.equal(page.read("polling"), false, "fake state poll did not settle");
}

async function confirmInterruptedStop(page) {
  page.take("/stop")({stop_confirmed: true});
  for (let turn = 0; turn < 20 && page.read("pendingStop"); turn++) await Promise.resolve();
  assert.equal(page.read("pendingStop"), false, "fake interruption Stop did not settle");
  page.take("/state")(state("ready after acknowledgement"));
  await finishPoll(page);
}

async function checkUnconfirmed(reply) {
  const page = fixture();
  const {element, sandbox} = page;
  page.take("/state")(state("initial state"));
  await finishPoll(page);
  assert.equal(element("stick").attributes["aria-disabled"], "false");

  const oldPoll = sandbox.poll();
  const staleState = page.take("/state");
  const stopping = element("stop").onpointerdown();
  const stopReply = page.take("/stop");
  assert.equal(element("message").textContent, "Stopping…");
  await page.blockedPointer();
  staleState(state("stale response", []));
  await settled(oldPoll);
  assert.equal(page.read("statusData.reason"), "initial state");
  assert.equal(element("message").textContent, "Stopping…");

  if (reply === null) page.stopTimeout();
  else stopReply(reply);
  await settled(stopping);
  assert.equal(element("message").textContent, "Stop unconfirmed");
  page.take("/state")(state("fresh poll after unconfirmed Stop"));
  await finishPoll(page);
  assert.equal(element("message").textContent, "Stop unconfirmed");
  assert.equal(element("stick").attributes["aria-disabled"], "true");
  assert.equal(element("development").disabled, true);
  await page.blockedPointer();

  const retry = element("stop").onpointerdown();
  page.take("/stop")({stop_confirmed: true});
  await settled(retry);
  page.take("/state")(state("no manual mode available", []));
  await finishPoll(page);
  assert.equal(page.read("stopUnknown"), false);
  assert.equal(element("stick").attributes["aria-disabled"], "true");
  await page.blockedPointer();

  const readyPoll = sandbox.poll();
  page.take("/state")(state("manual mode available"));
  await settled(readyPoll);
  assert.equal(element("stick").attributes["aria-disabled"], "false");
  assert.equal(element("development").disabled, false);
  await settled(element("stick").onpointerdown({isPrimary: true, button: 0, pointerId: 1}));
  assert.equal(element("message").textContent, "Waiting for video");
  assert.equal(page.pendingRequests(), 0);
  assert.deepEqual(page.unexpected, []);
}

async function interruptedGesture() {
  const page = fixture({allowArm: true});
  page.take("/state")(state("initial state"));
  await finishPoll(page);
  const originalTimers = page.timersAt(80);
  page.read("lastTime = performance.now()");
  const stick = page.element("stick");
  const gesture = stick.onpointerdown({isPrimary: true, button: 0, pointerId: 7, clientX: 50, clientY: 0});
  const armReply = page.take("/manual/arm");
  assert.equal(page.read("active.id"), 7);
  assert.equal(stick.hasPointerCapture(7), true);

  page.listeners.get("blur")();
  assert.equal(page.read("active"), null);
  assert.equal(stick.hasPointerCapture(7), false);
  await confirmInterruptedStop(page);

  armReply({session: "fake-gesture"});
  await settled(gesture);
  assert.deepEqual(page.requests, ["/state", "/manual/arm", "/stop", "/state"]);
  assert.deepEqual(page.unexpected, []);
  assert.equal(page.pendingRequests(), 0);
  assert.equal(page.read("active"), null);
  assert.equal(stick.hasPointerCapture(7), false);
  assert.equal(page.timersAt(80), originalTimers, "late arm reply scheduled a drive timer");
}

async function interruptedNeutralDrive() {
  const page = fixture({allowArm: true, allowNeutralDrive: true});
  page.take("/state")(state("initial state"));
  await finishPoll(page);
  const originalTimers = page.timersAt(80);
  page.read("lastTime = performance.now()");
  const stick = page.element("stick");
  const gesture = stick.onpointerdown({isPrimary: true, button: 0, pointerId: 8, clientX: 50, clientY: 50});
  page.take("/manual/arm")({session: "fake-neutral"});
  await settled(gesture);
  const driveReply = page.take("/drive");
  assert.equal(stick.hasPointerCapture(8), true);

  page.listeners.get("pointerup")({pointerId: 8});
  assert.equal(page.read("active"), null);
  assert.equal(stick.hasPointerCapture(8), false);
  await confirmInterruptedStop(page);

  driveReply({});
  // The drive callback is detached from the pointer handler. Drain its fake
  // response and verify that the request deadline was actually removed.
  for (let turn = 0; turn < 20; turn++) await Promise.resolve();
  assert.equal(page.timersAt(180), 0, "late drive reply did not settle");
  assert.deepEqual(page.requests, ["/state", "/manual/arm", "/drive", "/stop", "/state"]);
  assert.deepEqual(page.unexpected, []);
  assert.equal(page.pendingRequests(), 0);
  assert.equal(page.read("active"), null);
  assert.equal(stick.hasPointerCapture(8), false);
  assert.equal(page.timersAt(80), originalTimers, "late drive reply scheduled another drive timer");
}

async function main() {
  for (const reply of [{}, {stop_confirmed: false}, null]) await checkUnconfirmed(reply);
  await interruptedGesture();
  await interruptedNeutralDrive();
  console.log("PASS direct-page Stop confirmation, stale poll, input inhibition and acknowledged recovery");
}

main().catch(error => {
  console.error(error);
  process.exitCode = 1;
});
