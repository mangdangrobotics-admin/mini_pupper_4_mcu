/**
 * RL skills from the Store: list the ones for this robot, and install one on the robot.
 *
 * A Store RL skill is a policy file (.mpxp) that someone trained and published with the SDK. Installing it:
 *   1. checks the robot: no RL run on, room on its storage;
 *   2. asks the robot to fetch it from the Store itself (POST /v1/policy/store_install with the listing's size and
 *      SHA-256): the robot downloads it, checks the size and SHA-256, self-tests it and installs it, and the app
 *      only polls GET /v1/policy/store_install for the progress. The file crosses the robot's Wi-Fi once, and a
 *      phone that sleeps or reloads does not stop it;
 *   3. on firmware without that route (404), the older way: the phone downloads the file through the robot's
 *      proxy (/v1/marketplace/skills/{id}/versions/{v}/artifact), checks it, and uploads it (POST /v1/policy/upload),
 *      which self-tests it before it replaces anything.
 * A walk, stairs or a one-shot motion becomes the robot's "custom" RL skill (replacing the previous one); a
 * get-up becomes the robot's get-up. Docs: PWA_STOREFRONT_RL_API.md, firmware docs/RL_SKILL_CONTRACT.md.
 */

import { sha256Hex } from "./sha256.js";

export const RL_FORMATS = [1, 2];                 // the .mpxp versions this firmware runs
export const RL_MAX_BYTES = 2 * 1024 * 1024;      // the firmware's upload limit
export const RL_STORAGE_RESERVE = 32 * 1024;      // the robot keeps this free for its file system

/** How each kind of RL skill is shown, and what installing one replaces. */
export const RL_KINDS = {
  walk: { label: "Walk", how: "Walks until you stop it; steer with the stick", slot: "custom" },
  climb: { label: "Stairs", how: "Climbs until you stop it", slot: "custom" },
  oneshot: { label: "Motion", how: "Plays once: Start and Stop", slot: "custom" },
  getup: { label: "Get-up", how: "Gets the robot back up after a fall", slot: "getup" },
};
export const rlKind = (listing) => RL_KINDS[listing?.policy_kind] || RL_KINDS.walk;

export const isRlListing = (s) => String(s?.skill_type || "").toLowerCase() === "rl";

/** An install that could not finish: `code` for the app's logic, `message` for the person. */
export class RlInstallError extends Error {
  constructor(code, message) {
    super(message);
    this.code = code;
  }
}

/** RL listings for one robot model (sku1 / sku2), newest catalog order. */
export async function listRlSkills(robot, { fetchImpl = globalThis.fetch, currency = "" } = {}) {
  const qs = new URLSearchParams({ skill_type: "RL" });
  if (robot) qs.set("robot", robot);
  if (currency) qs.set("currency", currency);
  const res = await fetchImpl(`/v1/marketplace/skills?${qs}`);
  if (!res.ok) throw new Error(`Failed to list RL skills: ${res.status}`);
  const data = await res.json();
  const list = Array.isArray(data) ? data : (data?.skills || data?.items || []);
  return list.filter(isRlListing);
}

/** Whether this robot can install @p listing: { ok, reason } (reason for the person when not ok). */
export function rlCompatibility(listing, thisRobot) {
  if (!listing) return { ok: false, reason: "Unknown skill" };
  const fmt = Number(listing.policy_format_version);
  if (fmt && !RL_FORMATS.includes(fmt)) {
    return { ok: false, reason: "This skill needs a newer robot firmware." };
  }
  if (Number(listing.artifact_size_bytes) > RL_MAX_BYTES) {
    return { ok: false, reason: "This skill is too big for the robot (over 2 MB)." };
  }
  if (thisRobot && listing.robot && listing.robot !== thisRobot) {
    return {
      ok: false,
      otherRobot: true,
      reason: `Trained for ${listing.robot.toUpperCase()}; your robot is ${thisRobot.toUpperCase()}. ` +
        "On a different robot it can move badly or fall.",
    };
  }
  return { ok: true, reason: "" };
}

// ── What is installed: the robot's status, and a note of the Store skill that put it there ──
const INSTALLED_KEY = "mpx_rl_store_installed";

export function readRlInstalls(storage = globalThis.localStorage) {
  try { return JSON.parse(storage?.getItem(INSTALLED_KEY) || "{}") || {}; } catch { return {}; }
}

export function rememberRlInstall(listing, version, storage = globalThis.localStorage) {
  const all = readRlInstalls(storage);
  all[rlKind(listing).slot] = {
    id: listing.id, version, policy_name: listing.policy_name || "", sha256: listing.artifact_sha256 || "",
  };
  try { storage?.setItem(INSTALLED_KEY, JSON.stringify(all)); } catch { /* private mode: status still works */ }
}

/** Forget the note for a slot ("custom" | "getup"): its skill was removed from the robot. */
export function forgetRlInstall(slot, storage = globalThis.localStorage) {
  const all = readRlInstalls(storage);
  delete all[slot];
  try { storage?.setItem(INSTALLED_KEY, JSON.stringify(all)); } catch { /* private mode */ }
}

/** Whether @p listing is the one on the robot now. @p status: GET /v1/policy. */
export function rlIsInstalled(listing, status, installs = readRlInstalls()) {
  if (!listing || !status) return false;
  const slot = rlKind(listing).slot;
  const note = installs[slot];
  const ours = note?.id === listing.id;
  if (slot === "getup") {
    if (!status.getup_custom) return false;
    return status.getup_name ? status.getup_name === listing.policy_name : ours;
  }
  if (status.builtin !== "custom") return false;
  // After a reboot the robot reads the file only when a run starts: no name yet, so trust the note
  return status.name ? status.name === listing.policy_name && (ours || !note) : ours;
}

/** What installing @p listing replaces, for the confirmation ("" when nothing). */
export function rlReplaces(listing, status) {
  if (!status) return "";
  if (rlKind(listing).slot === "getup") {
    return status.getup_custom
      ? `It replaces the get-up you installed before${status.getup_name ? ` (${status.getup_name})` : ""}.`
      : "It replaces the robot's built-in get-up (you can switch back in the get-up's sheet).";
  }
  if (status.builtin === "custom" || (status.builtins || []).includes("custom")) {
    const was = status.skill?.title || status.name;
    return `It replaces your current custom RL skill${was ? ` (${was})` : ""}.`;
  }
  return "";
}

// ── Install ──
async function json(res) {
  try { return await res.json(); } catch { return null; }
}

async function freeBytes(fetchImpl) {
  try {
    const r = await fetchImpl("/v1/system/health", { cache: "no-store" });
    if (r.ok) {
      const h = await r.json();
      if (h && h.valid !== false && Number.isFinite(h.storage_free)) return h.storage_free;
    }
  } catch { /* older firmware */ }
  try {
    const r = await fetchImpl("/v1/fs/info", { cache: "no-store" });
    if (r.ok) {
      const f = await r.json();
      if (Number.isFinite(f?.total) && Number.isFinite(f?.used)) return Math.max(0, f.total - f.used);
    }
  } catch { /* unknown */ }
  return null;
}

async function download(url, size, fetchImpl, onProgress) {
  let res;
  try {
    res = await fetchImpl(url, { cache: "no-store" });
  } catch {
    throw new RlInstallError("network", "Couldn't reach the robot. Check the connection and try again.");
  }
  if (!res.ok) {
    const body = await json(res);
    const why = String(body?.error || body?.detail || "");
    if (res.status === 401 || res.status === 403 || /401|403|unauthori|forbidden|not owned|assignment/i.test(why)) {
      throw new RlInstallError("not_owned",
        "The Store won't hand this skill to the robot yet. Get it first (or wait a few seconds after paying), then install.");
    }
    if (res.status === 404 || /404|not found/i.test(why)) {
      throw new RlInstallError("gone", "This version of the skill is no longer in the Store.");
    }
    throw new RlInstallError("store",
      "The Store didn't send the skill. The robot needs Wi-Fi with internet; try again in a moment.");
  }
  const total = Number(res.headers?.get?.("content-length")) || size;
  if (!res.body?.getReader) {
    const buf = new Uint8Array(await res.arrayBuffer());
    onProgress?.(1);
    return buf;
  }
  const reader = res.body.getReader();
  const chunks = [];
  let got = 0;
  for (;;) {
    const { done, value } = await reader.read();
    if (done) break;
    chunks.push(value);
    got += value.length;
    if (got > RL_MAX_BYTES + 1024) {
      reader.cancel?.();
      throw new RlInstallError("bad_file", "The download is larger than any RL skill can be.");
    }
    if (total) onProgress?.(Math.min(1, got / total));
  }
  const out = new Uint8Array(got);
  let o = 0;
  for (const c of chunks) { out.set(c, o); o += c.length; }
  return out;
}

/** Check the downloaded bytes against the Store's record: size, SHA-256, a policy for this robot. */
export async function verifyRlFile(bytes, listing) {
  const size = Number(listing.artifact_size_bytes);
  if (size && bytes.length !== size) {
    throw new RlInstallError("bad_file", "The download was incomplete. Try again.");
  }
  const want = String(listing.artifact_sha256 || "").toLowerCase();
  if (!/^[0-9a-f]{64}$/.test(want)) {
    throw new RlInstallError("no_checksum", "The Store didn't give this skill's checksum, so it can't be checked.");
  }
  if ((await sha256Hex(bytes)) !== want) {
    throw new RlInstallError("bad_file", "The download was damaged (its checksum doesn't match). Try again.");
  }
  if (bytes.length < 640 || String.fromCharCode(...bytes.subarray(0, 4)) !== "MPXP") {
    throw new RlInstallError("bad_file", "This isn't an RL policy file.");
  }
  const fmt = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength).getUint32(4, true);
  if (!RL_FORMATS.includes(fmt)) {
    throw new RlInstallError("format", "This skill needs a newer robot firmware.");
  }
  const robot = new TextDecoder().decode(bytes.subarray(64, 80)).replace(/\0.*$/s, "");
  if (listing.robot && robot !== listing.robot) {
    throw new RlInstallError("bad_file", "The file doesn't match its Store listing.");
  }
}

const POLL_MS = 700;
const STALL_MS = 90_000;           // no progress and no answer for this long: give up waiting (the robot may still finish)
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));

/** The robot's refusal codes (GET /v1/policy/store_install "code") as messages for the person. */
function robotFailure(code, error) {
  const why = String(error || "").replace(/;\s*try again\.?$/i, "").replace(/\.?$/, "");
  switch (code) {
    case "not_owned":
      return new RlInstallError("not_owned",
        "The Store won't hand this skill to the robot yet. Get it first (or wait a few seconds after paying), then install.");
    case "gone": return new RlInstallError("gone", "This version of the skill is no longer in the Store.");
    case "store":
      return new RlInstallError("store", "The Store didn't send the skill. Try again in a moment.");
    case "network":
      return new RlInstallError("network",
        "The robot lost its connection to the Store while downloading. Check the robot's Wi-Fi and try again.");
    case "bad_file":
      return new RlInstallError("bad_file", `The robot checked the download and refused it: ${why}. Try again.`);
    case "no_room":
      return new RlInstallError("no_room", `Not enough room on the robot: ${why}. Delete files, then try again.`);
    case "busy": return new RlInstallError("busy", "The robot is busy with a run or a test. Stop it, then install.");
    case "refused":
      return new RlInstallError("refused",
        `The robot checked the skill and refused it: ${why}. Your previous skill is still there.`);
    default: return new RlInstallError("refused", `The robot couldn't install it: ${why || "unknown error"}.`);
  }
}

async function readJob(fetchImpl) {
  const r = await fetchImpl("/v1/policy/store_install", { cache: "no-store" });
  return r.ok ? json(r) : null;
}

/**
 * The robot downloads and installs the skill itself. Returns false when the firmware has no such route (the
 * caller then uses the phone), else the robot's policy status once it is installed. Throws RlInstallError.
 */
async function installOnRobot(listing, ver, size, fetchImpl, onStage, sleepImpl) {
  const req = { skill_id: listing.id, version: ver, sha256: String(listing.artifact_sha256).toLowerCase(), size };
  let res;
  try {
    res = await fetchImpl("/v1/policy/store_install", {
      method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(req),
    });
  } catch {
    throw new RlInstallError("network", "Couldn't reach the robot. Check the connection and try again.");
  }
  if (res.status === 404 || res.status === 405) return false;      // older firmware
  if (!res.ok) {
    const why = (await json(res))?.error || `HTTP ${res.status}`;
    if (res.status === 409) {
      // An install already on: the same skill (the page was reloaded during it) is followed, anything else waits
      const job = await readJob(fetchImpl).catch(() => null);
      if (!(job?.skill_id === listing.id && ["downloading", "verifying", "installing"].includes(job.state))) {
        throw new RlInstallError("busy", /Store/.test(why)
          ? "The robot is already installing a skill from the Store. Wait for it, then try again."
          : "The robot is busy with a run or a test. Stop it, then install.");
      }
    } else if (res.status === 507) {
      throw new RlInstallError("no_room", `Not enough room on the robot: ${why}. Delete files, then try again.`);
    } else {
      throw new RlInstallError("refused", `The robot couldn't start the install: ${why}.`);
    }
  }

  let last = Date.now();
  let lastReceived = -1;
  for (;;) {
    let job = null;
    try { job = await readJob(fetchImpl); } catch { /* a Wi-Fi hiccup on the phone's side: keep asking */ }
    if (job) {
      if (job.skill_id && job.skill_id !== listing.id) {
        throw new RlInstallError("busy", "Another install started on the robot. Try again when it's done.");
      }
      if (job.state === "done") break;
      if (job.state === "failed") throw robotFailure(job.code, job.error);
      if (job.state === "idle") throw new RlInstallError("network", "The robot restarted during the install. Try again.");
      if (job.state === "downloading") {
        const total = Number(job.size) || size;
        onStage?.("download", total ? Math.min(1, Number(job.received) / total) : 0);
      } else {
        onStage?.(job.state === "verifying" ? "verify" : "install", 0);
      }
      if (Number(job.received) !== lastReceived || job.state !== "downloading") {
        lastReceived = Number(job.received);
        last = Date.now();
      }
    }
    if (Date.now() - last > STALL_MS) {
      throw new RlInstallError("network",
        "The download has stopped. Check the robot's Wi-Fi, then try again (the robot keeps your previous skill).");
    }
    await sleepImpl(POLL_MS);
  }
  onStage?.("install", 1);
  try {
    const r = await fetchImpl("/v1/policy", { cache: "no-store" });
    if (r.ok) return (await json(r)) || { ok: true };
  } catch { /* installed; the status is only for the screen */ }
  return { ok: true };
}

/**
 * Install a Store RL skill on the robot. @p onStage(stage, progress): "check", "download" (0..1), "verify",
 * "install"; returns the robot's policy status after the install. Throws RlInstallError.
 * @p allowOtherRobot: the person confirmed installing a skill trained for the other robot model.
 */
export async function installRlSkill(listing, {
  fetchImpl = globalThis.fetch, onStage, allowOtherRobot = false, version = null, storage = globalThis.localStorage,
  sleepImpl = sleep,
} = {}) {
  onStage?.("check", 0);
  let status;
  try {
    const r = await fetchImpl("/v1/policy", { cache: "no-store" });
    status = r.ok ? await r.json() : null;
  } catch { status = null; }
  if (!status || status.available === false) {
    throw new RlInstallError("no_rl", "This robot's firmware has no RL skills. Update the firmware first.");
  }
  if (status.active || status.offline) {
    throw new RlInstallError("busy", "The robot is running an RL skill. Stop it, then install.");
  }
  const compat = rlCompatibility(listing, status.this_robot);
  if (!compat.ok && !(compat.otherRobot && allowOtherRobot)) {
    throw new RlInstallError(compat.otherRobot ? "other_robot" : "unsupported", compat.reason);
  }
  const size = Number(listing.artifact_size_bytes) || 0;
  const free = await freeBytes(fetchImpl);
  if (free !== null && size && free < size + RL_STORAGE_RESERVE) {
    throw new RlInstallError("no_room",
      `Not enough room on the robot: this skill needs ${Math.ceil((size + RL_STORAGE_RESERVE) / 1024)} KB, ` +
      `${Math.floor(free / 1024)} KB is free. Delete skills, GIFs or scripts in Files, then try again.`);
  }

  const ver = version || listing.current_version || listing.version;
  if (!ver) throw new RlInstallError("store", "The Store didn't say which version to install.");
  if (!/^[0-9a-f]{64}$/i.test(String(listing.artifact_sha256 || ""))) {
    throw new RlInstallError("no_checksum", "The Store didn't give this skill's checksum, so it can't be checked.");
  }

  onStage?.("download", 0);
  if (size) {
    const st = await installOnRobot(listing, ver, size, fetchImpl, onStage, sleepImpl);
    if (st) {
      rememberRlInstall(listing, ver, storage);
      return st;
    }
  }

  const url = `/v1/marketplace/skills/${encodeURIComponent(listing.id)}/versions/${encodeURIComponent(ver)}/artifact`;
  const bytes = await download(url, size, fetchImpl, (p) => onStage?.("download", p));

  onStage?.("verify", 0);
  await verifyRlFile(bytes, listing);

  onStage?.("install", 0);
  let res;
  try {
    res = await fetchImpl("/v1/policy/upload", {
      method: "POST",
      headers: { "Content-Type": "application/octet-stream" },
      body: bytes,
    });
  } catch {
    throw new RlInstallError("network", "The robot didn't answer while installing. Check the connection and try again.");
  }
  const body = await json(res);
  if (!res.ok) {
    const why = body?.error || `HTTP ${res.status}`;
    if (res.status === 409) throw new RlInstallError("busy", "The robot is busy with a run or a test. Stop it, then install.");
    if (res.status === 507) throw new RlInstallError("no_room", `Not enough room on the robot: ${why}. Delete files, then try again.`);
    if (res.status === 422) throw new RlInstallError("refused", `The robot checked the skill and refused it: ${why}. Your previous skill is still there.`);
    throw new RlInstallError("refused", `The robot couldn't install it: ${why}.`);
  }
  rememberRlInstall(listing, ver, storage);
  return body;
}
