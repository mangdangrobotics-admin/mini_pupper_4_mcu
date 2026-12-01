import assert from "node:assert/strict";
import { createHash } from "node:crypto";
import test from "node:test";

import { sha256HexSync } from "../src/lib/sha256.js";
import {
  RlInstallError,
  installRlSkill,
  isRlListing,
  listRlSkills,
  rlCompatibility,
  rlIsInstalled,
  rlReplaces,
} from "../src/lib/rlStore.js";

/** A minimal policy file: the MPXP header (640 bytes) and some payload. */
function policyBytes({ robot = "sku1", version = 2, size = 4096 } = {}) {
  const b = new Uint8Array(size);
  b.set([0x4d, 0x50, 0x58, 0x50]);                                   // "MPXP"
  new DataView(b.buffer).setUint32(4, version, true);
  b.set(new TextEncoder().encode("hop_sku1"), 16);
  b.set(new TextEncoder().encode(robot), 64);
  for (let i = 640; i < size; i++) b[i] = i % 251;
  return b;
}

function listingFor(bytes, extra = {}) {
  return {
    id: "haris_dev~hop-forward", title: "Hop forward", skill_type: "RL", current_version: "1.0.0",
    robot: "sku1", policy_name: "hop_sku1", policy_kind: "oneshot", policy_format_version: 2,
    artifact_sha256: createHash("sha256").update(bytes).digest("hex"), artifact_size_bytes: bytes.length,
    ...extra,
  };
}

function memoryStorage() {
  const m = new Map();
  return { getItem: (k) => (m.has(k) ? m.get(k) : null), setItem: (k, v) => m.set(k, String(v)) };
}

/** A fake robot: /v1/policy, /v1/system/health, the Store artifact through the proxy, the upload. */
function fakeRobot({ bytes, status = {}, free = 4_000_000, artifact = null, upload = null } = {}) {
  const calls = [];
  const fetchImpl = async (url, opts = {}) => {
    calls.push({ url, method: opts.method || "GET", body: opts.body });
    const ok = (body, code = 200, headers = {}) => ({
      ok: code >= 200 && code < 300, status: code,
      headers: { get: (k) => headers[k.toLowerCase()] ?? null },
      json: async () => (typeof body === "string" ? JSON.parse(body) : body),
      arrayBuffer: async () => body.buffer.slice(body.byteOffset, body.byteOffset + body.byteLength),
      body: null,
    });
    if (url === "/v1/policy") {
      return ok({ available: true, active: false, this_robot: "sku1", builtin: "walk", builtins: ["walk"], ...status });
    }
    if (url === "/v1/system/health") return ok({ valid: true, storage_free: free, warnings: [] });
    if (url.includes("/artifact")) return artifact ? artifact(ok) : ok(bytes, 200, { "content-length": String(bytes.length) });
    if (url === "/v1/policy/upload") return upload ? upload(ok) : ok({ ok: true, builtin: "custom", name: "hop_sku1" });
    return ok({ error: "not found" }, 404);
  };
  return { fetchImpl, calls };
}

test("sha256 matches node's for the edge sizes", () => {
  for (const n of [0, 1, 55, 56, 63, 64, 65, 1000]) {
    const b = new Uint8Array(n).map((_, i) => (i * 7) & 255);
    assert.equal(sha256HexSync(b), createHash("sha256").update(b).digest("hex"));
  }
  assert.equal(sha256HexSync(new TextEncoder().encode("abc")),
    "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
});

test("a Store RL skill installs: checked, downloaded, verified, uploaded, remembered", async () => {
  const bytes = policyBytes();
  const listing = listingFor(bytes);
  const robot = fakeRobot({ bytes });
  const storage = memoryStorage();
  const stages = [];
  const st = await installRlSkill(listing, { fetchImpl: robot.fetchImpl, storage, onStage: (s) => stages.push(s) });
  assert.equal(st.builtin, "custom");
  assert.deepEqual([...new Set(stages)], ["check", "download", "verify", "install"]);
  const dl = robot.calls.find((c) => c.url.includes("/artifact"));
  assert.equal(dl.url, "/v1/marketplace/skills/haris_dev~hop-forward/versions/1.0.0/artifact");
  const up = robot.calls.find((c) => c.url === "/v1/policy/upload");
  assert.equal(up.method, "POST");
  assert.deepEqual(up.body, bytes);
  assert.equal(JSON.parse(storage.getItem("mpx_rl_store_installed")).custom.id, listing.id);
});

test("a running robot is not touched", async () => {
  const bytes = policyBytes();
  const robot = fakeRobot({ bytes, status: { active: true } });
  await assert.rejects(installRlSkill(listingFor(bytes), { fetchImpl: robot.fetchImpl, storage: memoryStorage() }),
    (e) => e instanceof RlInstallError && e.code === "busy");
  assert.ok(!robot.calls.some((c) => c.url.includes("/artifact")));
});

test("no room: refused before downloading, with the sizes", async () => {
  const bytes = policyBytes({ size: 400_000 });
  const robot = fakeRobot({ bytes, free: 100_000 });
  await assert.rejects(installRlSkill(listingFor(bytes), { fetchImpl: robot.fetchImpl, storage: memoryStorage() }),
    (e) => e.code === "no_room" && /needs 423 KB, 97 KB is free/.test(e.message));
  assert.ok(!robot.calls.some((c) => c.url.includes("/artifact")));
});

test("a damaged download is never uploaded", async () => {
  const bytes = policyBytes();
  const listing = listingFor(bytes, { artifact_sha256: "0".repeat(64) });
  const robot = fakeRobot({ bytes });
  await assert.rejects(installRlSkill(listing, { fetchImpl: robot.fetchImpl, storage: memoryStorage() }),
    (e) => e.code === "bad_file" && /checksum/.test(e.message));
  assert.ok(!robot.calls.some((c) => c.url === "/v1/policy/upload"));
});

test("a skill for the other robot model needs the person's yes", async () => {
  const bytes = policyBytes({ robot: "sku2" });
  const listing = listingFor(bytes, { robot: "sku2" });
  const robot = fakeRobot({ bytes });
  await assert.rejects(installRlSkill(listing, { fetchImpl: robot.fetchImpl, storage: memoryStorage() }),
    (e) => e.code === "other_robot" && /Trained for SKU2; your robot is SKU1/.test(e.message));
  const st = await installRlSkill(listing, { fetchImpl: robot.fetchImpl, storage: memoryStorage(), allowOtherRobot: true });
  assert.equal(st.ok, true);
});

test("the robot's own refusals are explained", async () => {
  const bytes = policyBytes();
  const full = fakeRobot({ bytes, upload: (ok) => ok({ ok: false, error: "storage full: the policy needs 300 KB, 100 KB free" }, 507) });
  await assert.rejects(installRlSkill(listingFor(bytes), { fetchImpl: full.fetchImpl, storage: memoryStorage() }),
    (e) => e.code === "no_room" && /300 KB, 100 KB free/.test(e.message));
  const refused = fakeRobot({ bytes, upload: (ok) => ok({ ok: false, error: "self-test failed" }, 422) });
  await assert.rejects(installRlSkill(listingFor(bytes), { fetchImpl: refused.fetchImpl, storage: memoryStorage() }),
    (e) => e.code === "refused" && /self-test failed.*previous skill is still there/.test(e.message));
});

test("the Store refusing the download (not owned) says what to do", async () => {
  const bytes = policyBytes();
  const robot = fakeRobot({ bytes, artifact: (ok) => ok({ error: "unauthorized: no enabled assignment" }, 502) });
  await assert.rejects(installRlSkill(listingFor(bytes), { fetchImpl: robot.fetchImpl, storage: memoryStorage() }),
    (e) => e.code === "not_owned" && /Get it first/.test(e.message));
});

test("an unsupported format or size is caught from the listing", () => {
  assert.equal(rlCompatibility({ policy_format_version: 3 }, "sku1").ok, false);
  assert.equal(rlCompatibility({ artifact_size_bytes: 3 * 1024 * 1024 }, "sku1").ok, false);
  assert.equal(rlCompatibility({ robot: "sku1", policy_format_version: 2 }, "sku1").ok, true);
});

test("installed: the robot's status, with the note when the name is not known yet", () => {
  const l = { id: "a~hop", policy_name: "hop_sku1", policy_kind: "oneshot" };
  const note = { custom: { id: "a~hop" } };
  assert.equal(rlIsInstalled(l, { builtin: "custom", name: "hop_sku1" }, note), true);
  assert.equal(rlIsInstalled(l, { builtin: "custom", name: "" }, note), true);           // after a reboot
  assert.equal(rlIsInstalled(l, { builtin: "custom", name: "other" }, note), false);
  assert.equal(rlIsInstalled(l, { builtin: "walk", name: "hop_sku1" }, note), false);
  const g = { id: "a~up", policy_name: "my_getup", policy_kind: "getup" };
  assert.equal(rlIsInstalled(g, { getup_custom: true, getup_name: "my_getup" }, {}), true);
  assert.equal(rlIsInstalled(g, { getup_custom: false }, {}), false);
});

test("the replacement warning names what goes", () => {
  const walk = { policy_kind: "walk" };
  assert.match(rlReplaces(walk, { builtin: "custom", skill: { title: "My Walk" } }), /current custom RL skill \(My Walk\)/);
  assert.equal(rlReplaces(walk, { builtin: "walk", builtins: ["walk"] }), "");
  assert.match(rlReplaces({ policy_kind: "getup" }, { getup_custom: false }), /built-in get-up/);
});

test("listing asks the Store for this robot's RL skills only", async () => {
  let asked = "";
  const fetchImpl = async (url) => {
    asked = url;
    return { ok: true, json: async () => [{ id: "a~x", skill_type: "RL" }, { id: "b~y", skill_type: "WASM" }] };
  };
  const list = await listRlSkills("sku1", { fetchImpl, currency: "USD" });
  assert.equal(asked, "/v1/marketplace/skills?skill_type=RL&robot=sku1&currency=USD");
  assert.deepEqual(list.map((s) => s.id), ["a~x"]);
  assert.equal(isRlListing({ skill_type: "rl" }), true);
});

/** A robot that installs from the Store itself: POST starts the job, each GET moves it one step on. */
function robotWithStoreInstall({ steps, start = { code: 202 } } = {}) {
  const calls = [];
  let i = -1;
  const reply = (body, code = 200) => ({ ok: code >= 200 && code < 300, status: code, json: async () => body });
  const fetchImpl = async (url, opts = {}) => {
    calls.push({ url, method: opts.method || "GET", body: opts.body });
    if (url === "/v1/policy") return reply({ available: true, active: false, this_robot: "sku1", builtin: "custom", name: "hop_sku1" });
    if (url === "/v1/system/health") return reply({ valid: true, storage_free: 4_000_000 });
    if (url === "/v1/policy/store_install" && opts.method === "POST") {
      return reply(start.body || { ok: true, state: "downloading", received: 0 }, start.code);
    }
    if (url === "/v1/policy/store_install") {
      i = Math.min(i + 1, steps.length - 1);
      return reply({ ok: true, skill_id: "haris_dev~hop-forward", size: 4096, code: "", error: "", ...steps[i] });
    }
    return reply({ error: "not found" }, 404);
  };
  return { fetchImpl, calls };
}

test("the robot downloads and installs it itself; the phone only follows", async () => {
  const listing = listingFor(policyBytes());
  const robot = robotWithStoreInstall({ steps: [
    { state: "downloading", received: 1024 }, { state: "downloading", received: 4096 },
    { state: "verifying", received: 4096 }, { state: "installing", received: 4096 }, { state: "done", received: 4096 },
  ] });
  const storage = memoryStorage();
  const seen = [];
  const st = await installRlSkill(listing, {
    fetchImpl: robot.fetchImpl, storage, sleepImpl: async () => {}, onStage: (s, p) => seen.push([s, p]),
  });
  assert.equal(st.builtin, "custom");
  const post = robot.calls.find((c) => c.method === "POST");
  assert.deepEqual(JSON.parse(post.body), {
    skill_id: listing.id, version: "1.0.0", sha256: listing.artifact_sha256, size: 4096,
  });
  assert.ok(seen.some(([s, p]) => s === "download" && p === 0.25));
  assert.deepEqual([...new Set(seen.map(([s]) => s))], ["check", "download", "verify", "install"]);
  assert.ok(!robot.calls.some((c) => c.url.includes("/artifact") || c.url === "/v1/policy/upload"));
  assert.equal(JSON.parse(storage.getItem("mpx_rl_store_installed")).custom.id, listing.id);
});

test("the robot's failures are explained", async () => {
  const listing = listingFor(policyBytes());
  const cases = [
    ["network", "the download stopped", /lost its connection to the Store/],
    ["not_owned", "", /Get it first/],
    ["bad_file", "the download was damaged (its SHA-256 does not match the Store's); try again", /refused it: the download was damaged \(its SHA-256 does not match the Store's\)\. Try again\.$/],
    ["refused", "self-test failed", /self-test failed.*previous skill is still there/],
  ];
  for (const [code, error, re] of cases) {
    const robot = robotWithStoreInstall({ steps: [{ state: "downloading", received: 100 }, { state: "failed", code, error }] });
    await assert.rejects(installRlSkill(listing, { fetchImpl: robot.fetchImpl, storage: memoryStorage(), sleepImpl: async () => {} }),
      (e) => e.code === code && re.test(e.message));
  }
});

test("a reload during the install follows the same job instead of refusing", async () => {
  const listing = listingFor(policyBytes());
  const robot = robotWithStoreInstall({
    start: { code: 409, body: { ok: false, error: "an install from the Store is on" } },
    steps: [{ state: "downloading", received: 2048 }, { state: "done", received: 4096 }],
  });
  const st = await installRlSkill(listing, { fetchImpl: robot.fetchImpl, storage: memoryStorage(), sleepImpl: async () => {} });
  assert.equal(st.builtin, "custom");
});

test("no room on the robot: refused at the start", async () => {
  const listing = listingFor(policyBytes());
  const robot = robotWithStoreInstall({
    start: { code: 507, body: { ok: false, error: "storage full: the policy needs 36 KB, 20 KB free" } }, steps: [{}],
  });
  await assert.rejects(installRlSkill(listing, { fetchImpl: robot.fetchImpl, storage: memoryStorage(), sleepImpl: async () => {} }),
    (e) => e.code === "no_room" && /36 KB, 20 KB free/.test(e.message));
});
