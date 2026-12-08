<script>
  import { detectCurrency, setPreferredCurrency } from "./currency.js";
  import SkillPreview from "./SkillPreview.svelte";
  import RLSkillSheet from "./RLSkillSheet.svelte";
  import { RL_SKILLS, ROBOT_NAME } from "./rlSkills.js";
  import { installMotionSkill, marketplaceSkillType } from "./skillActions.js";
  import {
    RlInstallError,
    installRlSkill,
    isRlListing,
    listRlSkills,
    rlCompatibility,
    rlIsInstalled,
    rlKind,
    rlReplaces,
  } from "./rlStore.js";
  import {
    listSkills,
    listSkillTags,
    getSkill,
    getSkillManifest,
    listRobotSkills,
    removeSkill,
    deploySkill,
    enqueueLua,
    grantWrites,
    createCheckout,
    getOrder,
  } from "./marketplaceApi.js";
  import {
    normalizeTagFacets,
    skillHasTag,
    skillTags as tagsOf,
    tagFacetsForSkills,
  } from "./marketplaceTags.js";

  /**
   * The Store: Web skills, Move skills and RL skills, App Store style. RL skills are
   * policies built into the firmware (rlSkills.js): their tab lists them and opens
   * RLSkillSheet to run one.
   * Discover: a featured skill, tappable ranked chart, and tag categories.
   * Collections: complete sortable genre listings. Detail: Get / Buy; purchases link out to the
   * gateway's HTTPS checkout and polls the order, as before.
   *
   * @prop onNavigate — ("skills") => void
   * @prop deployedSkills — browser-known Move package files
   * @prop onDeployedChange — persist the complete deployment map
   */
  let { onNavigate, deployedSkills = {}, onDeployedChange } = $props();

  const MINOR_DIGITS = {
    BIF: 0, CLP: 0, DJF: 0, GNF: 0, IDR: 0, ISK: 0, JPY: 0, KMF: 0, KRW: 0,
    LAK: 0, MGA: 0, PYG: 0, RWF: 0, UGX: 0, UYI: 0, VND: 0, VUV: 0, XAF: 0,
    XOF: 0, XPF: 0,
    BHD: 3, IQD: 3, JOD: 3, KWD: 3, LYD: 3, OMR: 3, TND: 3,
    CLF: 4, UYW: 4,
  };
  const DISPLAY_CURRENCIES = ["USD", "HKD", "CNY", "EUR", "GBP", "JPY", "SGD"];

  let skills = $state([]);
  let tagFacets = $state(null);  // null = gateway unavailable, derive from skills
  let robotSkills = $state([]);
  let loading = $state(true);
  let slow = $state(false);   // still loading after 8 s: say why
  let error = $state("");
  let displayCurrency = $state(detectCurrency());

  let kind = $state("awa");         // "awa" (Web) | "wasm" (Move) | "rl" (RL, built into the firmware)
  let rlOpen = $state(null);        // the RL skill whose sheet is open
  let rlBuiltins = $state(null);    // GET /v1/policy "builtins"; [] = no RL walk in this firmware, null = not read
  let rlStatus = $state(null);      // the rest of GET /v1/policy: this robot's model, what is installed
  // RL skills from the Store (rlStore.js): published policies for this robot's model, installed on Install
  let rlStore = $state(null);       // null = not read yet, [] = none for this robot
  let rlStoreError = $state("");
  async function loadRl() {
    try {
      const r = await fetch("/v1/policy", { cache: "no-store" });
      const j = r.ok ? await r.json() : null;
      rlBuiltins = j && j.available !== false && Array.isArray(j.builtins) ? j.builtins : [];
      rlStatus = j && j.available !== false ? j : null;
    } catch { rlBuiltins = null; }
  }
  async function loadRlStore() {
    rlStoreError = "";
    try {
      rlStore = await listRlSkills(rlStatus?.this_robot || "", { currency: displayCurrency });
    } catch (e) {
      rlStore = [];
      rlStoreError = e.message || "The Store isn't reachable";
    }
  }
  $effect(() => { if (kind === "rl") loadRl().then(loadRlStore); });
  const thisRobot = $derived(rlStatus?.this_robot || "");
  const rlInstalled = (s) => rlIsInstalled(s, rlStatus);
  // What the RL sheet runs once a Store skill is installed: the robot's "custom" skill (or its get-up)
  function rlSheetSkill(s) {
    const getup = rlKind(s).slot === "getup";
    return {
      id: getup ? "rl_custom_getup" : "rl_custom",
      ...(getup ? { kind: "getup" } : {}),
      policy: getup ? "getup" : "custom",
      title: s.title,
      tagline: `${rlKind(s).how} · from the Store`,
      description: s.description || rlStatus?.skill?.summary || `${s.title}, installed from the Store.`,
      robot: s.robot || thisRobot,
      modes: getup ? [] : ["omni", "forward"],
      tags: ["store"],
      author: author(s),
      price: priceLabel(s),
    };
  }
  let collection = $state(null);    // null = discovery; { tag } = full listing
  let sortOrder = $state("popular");
  let scrollEl = $state(null);
  let searching = $state(false);
  let query = $state("");
  let searchInput = $state(null);

  let detailSkill = $state(null);
  let detailData = $state(null);
  let detailManifest = $state(null);
  let detailLoading = $state(false);
  let actionInFlight = $state(null);

  // ── Fetch ──
  async function fetchSkills() {
    loading = true;
    error = "";
    const slowTimer = setTimeout(() => { if (loading) slow = true; }, 8000);
    try { skills = await listSkills(); }
    catch (e) { error = e.message || "Failed to load the store"; skills = []; }
    clearTimeout(slowTimer);
    slow = false;
    loading = false;
  }
  async function fetchSkillTags() {
    try {
      const facets = normalizeTagFacets(await listSkillTags());
      if (!facets) throw new Error("Invalid tag facet response");
      tagFacets = facets;
    } catch (e) {
      tagFacets = null;
      console.warn("Store: using locally derived tags", e);
    }
  }
  async function fetchRobotSkills() {
    try { robotSkills = await listRobotSkills(); } catch { /* ignore */ }
  }
  async function refreshAll() { await Promise.all([fetchSkills(), fetchSkillTags(), fetchRobotSkills()]); }
  async function onCurrencyChange(code) {
    setPreferredCurrency(code);
    displayCurrency = code;
    await fetchSkills();
    if (kind === "rl") await loadRlStore();
  }
  $effect(() => { refreshAll(); });

  // ── Helpers ──
  const typeOf = (s) => marketplaceSkillType(s) ?? (isRlListing(s) ? "rl" : null);
  const isOwned = (id) => robotSkills.some((s) => s.skill_id === id);
  function author(skill) {
    if (detailManifest?.author && detailSkill?.id === skill?.id) return detailManifest.author;
    const parts = (skill?.id || "").split("~");
    return parts.length >= 2 && parts[0] ? parts[0].replace(/_/g, " ").replace(/\b\w/g, (c) => c.toUpperCase()) : "MangDang";
  }
  function formatPrice(price) {
    if (!price) return null;
    let amount = typeof price.amount === "string" ? parseFloat(price.amount) : price.amount;
    if (Number.isNaN(amount)) return price.currency || null;
    try {
      return new Intl.NumberFormat(undefined, {
        style: "currency", currency: price.currency,
        minimumFractionDigits: MINOR_DIGITS[price.currency] ?? 2,
        maximumFractionDigits: MINOR_DIGITS[price.currency] ?? 2,
      }).format(amount);
    } catch {
      return `${price.currency === "USD" ? "$" : price.currency + " "}${amount.toFixed(2)}`;
    }
  }
  const skillPrice = (s) => s?.display_price ?? s?.price ?? null;
  function priceLabel(s) {
    const p = skillPrice(s);
    if (!p || p.amount <= 0) return "Free";
    return formatPrice(p);
  }
  const isFree = (s) => priceLabel(s) === "Free";
  const canonicalCurrency = (s) => s?.price?.currency ?? "USD";
  const buttonLabel = (s) => (isOwned(s.id)
    ? (typeOf(s) === "rl" && !rlInstalled(s) ? "Install" : "Open")
    : isFree(s) ? "Get" : priceLabel(s));
  const kindLabel = (s) => (typeOf(s) === "wasm" ? "Move skill" : typeOf(s) === "rl" ? `RL skill · ${rlKind(s).label}` : "Web skill");

  // ── Browse lists ──
  const kindName = $derived(kind === "wasm" ? "Move" : kind === "rl" ? "RL" : "Web");
  const ofKind = $derived(skills.filter((s) => typeOf(s) === kind));
  const featured = $derived(ofKind.find((s) => !isOwned(s.id)) ?? ofKind[0] ?? null);
  const tagLabel = (tag) => tag.replace(/[_-]+/g, " ").replace(/\b\w/g, (c) => c.toUpperCase());
  const rowSubtitle = (s) => {
    if (typeOf(s) === "rl") return `${kindLabel(s)}${rlInstalled(s) ? " · on this robot" : ""}`;
    const label = `${typeOf(s) === "wasm" ? "Move" : "Web"} skill`;
    return tagsOf(s).length ? `${label} · ${tagLabel(tagsOf(s)[0])}` : label;
  };
  const categories = $derived(tagFacetsForSkills(tagFacets, ofKind));
  // The gateway returns discovery order. Keep it for Popular until ranking
  // metrics are supplied; created_at powers the explicit date sorts.
  const ranked = $derived([...ofKind]);
  const topChart = $derived(ranked.slice(0, 5));
  const collectionSkills = $derived.by(() => {
    if (!collection) return [];
    const list = collection.tag
      ? ofKind.filter((s) => skillHasTag(s, collection.tag))
      : [...ofKind];
    if (sortOrder === "latest") list.sort((a, b) => Date.parse(b.created_at || 0) - Date.parse(a.created_at || 0));
    if (sortOrder === "oldest") list.sort((a, b) => Date.parse(a.created_at || 0) - Date.parse(b.created_at || 0));
    return list;
  });
  const collectionTitle = $derived(collection?.tag ? tagLabel(collection.tag) : `All ${kindName} skills`);
  const results = $derived.by(() => {
    const q = query.trim().toLowerCase();
    if (!q) return [];
    return skills.filter((s) => typeOf(s) && [s.title, s.description, s.id, ...tagsOf(s)].filter(Boolean).join(" ").toLowerCase().includes(q));
  });

  function scrollTop() { queueMicrotask(() => scrollEl?.scrollTo({ top: 0, behavior: "smooth" })); }
  function pickKind(k) { kind = k; collection = null; sortOrder = "popular"; scrollTop(); }
  function openCollection(tag = null) {
    collection = { tag };
    sortOrder = "popular";
    searching = false;
    query = "";
    scrollTop();
  }
  function closeCollection() { collection = null; scrollTop(); }
  function openSearch() {
    searching = true;
    queueMicrotask(() => searchInput?.focus());
  }
  function closeSearch() { searching = false; query = ""; }

  function act(s) {
    if (typeOf(s) === "rl") {
      if (!isOwned(s.id)) openCheckout(s);
      else if (rlInstalled(s)) rlOpen = rlSheetSkill(s);
      else openRlInstall(s);
      return;
    }
    if (isOwned(s.id)) onNavigate?.("skills");
    else openCheckout(s);
  }

  // ── Detail ──
  async function openDetail(skill) {
    detailSkill = skill;
    detailData = null;
    detailManifest = null;
    detailLoading = true;
    const [detailResult, manifestResult] = await Promise.allSettled([
      getSkill(skill.id),
      getSkillManifest(skill.id),
    ]);
    if (detailSkill?.id !== skill.id) return;
    detailData = detailResult.status === "fulfilled" ? detailResult.value : null;
    detailManifest = manifestResult.status === "fulfilled" ? manifestResult.value : null;
    detailLoading = false;
  }
  function closeDetail() { detailSkill = null; detailData = null; detailManifest = null; }

  async function handleRefund(id) {
    actionInFlight = id;
    try { await removeSkill(id); await fetchRobotSkills(); } catch (e) { console.error("Refund failed:", e); }
    actionInFlight = null;
  }

  // ── Checkout (link-out: card entry happens on HTTPS) ──
  let checkoutSkill = $state(null);
  let checkoutStage = $state("creating");  // creating | awaiting | fulfilling | owned | installing | install-error | paid | error
  let checkoutUrl = $state("");
  let checkoutError = $state("");
  let checkoutOrderId = $state("");
  let checkoutPollTimer = null;
  let copied = $state(false);
  let checkoutGeneration = 0;
  let purchaseStarted = false;

  function rememberDeployment(skillId, paths) {
    const next = { ...deployedSkills, [skillId]: paths };
    try { localStorage.setItem("mpx_deployed_skills", JSON.stringify(next)); } catch {}
    onDeployedChange?.(next);
  }

  function openCheckout(skill) {
    const generation = ++checkoutGeneration;
    purchaseStarted = false;
    checkoutSkill = skill;
    checkoutStage = "creating";
    checkoutUrl = "";
    checkoutError = "";
    checkoutOrderId = "";
    copied = false;
    handleCheckout(skill, generation);
  }
  function closeCheckout() {
    ++checkoutGeneration;
    purchaseStarted = false;
    stopCheckoutPoll();
    checkoutSkill = null;
    checkoutStage = "creating";
  }
  function stopCheckoutPoll() { if (checkoutPollTimer) { clearInterval(checkoutPollTimer); checkoutPollTimer = null; } }

  async function handleCheckout(skill, generation = checkoutGeneration) {
    checkoutStage = "creating";
    checkoutError = "";
    try {
      const data = await createCheckout(skill.id);
      if (generation !== checkoutGeneration) return;
      checkoutOrderId = data.order_id || "";
      checkoutUrl = data.checkout_url || "";
      if (data.status === "paid" || data.status === "fulfilled") { await finishPurchase(skill, generation); return; }
      try { await navigator.clipboard.writeText(checkoutUrl); copied = true; } catch { /* copy by hand */ }
      checkoutStage = "awaiting";
      startCheckoutPoll(skill, generation);
    } catch (e) {
      if (generation !== checkoutGeneration) return;
      console.error("Checkout failed:", e);
      checkoutStage = "error";
      checkoutError = e.message || "Checkout failed";
    }
  }
  function startCheckoutPoll(skill, generation) {
    stopCheckoutPoll();
    const orderId = checkoutOrderId;
    checkoutPollTimer = setInterval(async () => {
      try {
        const order = await getOrder(orderId);
        if (generation !== checkoutGeneration) return;
        if (order.status === "paid" || order.status === "fulfilled") await finishPurchase(skill, generation);
        else if (order.status === "failed" || order.status === "expired") {
          stopCheckoutPoll();
          checkoutStage = "error";
          checkoutError = `Order ${order.status}. Please try again.`;
        }
      } catch { /* keep polling */ }
    }, 2500);
  }
  async function finishPurchase(skill, generation = checkoutGeneration) {
    // setInterval does not await its previous callback: only one paid response
    // may enter deployment, and it must still belong to the visible checkout.
    if (purchaseStarted || generation !== checkoutGeneration) return;
    purchaseStarted = true;
    stopCheckoutPoll();
    checkoutStage = "fulfilling";
    try {
      await fetchRobotSkills();
      if (generation !== checkoutGeneration) return;
      // Owning a Move skill and installing it are separate choices. Leave the
      // package in the Store until the owner explicitly downloads it.
      checkoutStage = typeOf(skill) === "wasm" || typeOf(skill) === "rl" ? "owned" : "paid";
    } catch (e) {
      if (generation !== checkoutGeneration) return;
      console.error("Fulfillment failed:", e);
      checkoutStage = "install-error";
      checkoutError = e.message || "The skill could not be prepared";
    }
  }
  // ── RL skills from the Store: install = check the robot, download, verify, upload (rlStore.js) ──
  let rlStage = $state("");          // check | download | verify | install
  let rlProgress = $state(0);        // the download, 0..1
  let rlOtherOk = $state(false);     // the person accepted a skill trained for the other robot model
  let rlSlow = $state(false);        // the download has not started after a while: the Store is waking up
  let rlSlowTimer = null;
  function openRlInstall(skill) {
    ++checkoutGeneration;
    purchaseStarted = true;
    stopCheckoutPoll();
    checkoutSkill = skill;
    checkoutOrderId = "";
    checkoutError = "";
    rlOtherOk = false;
    checkoutStage = "owned";
  }
  async function installStoreRl() {
    const skill = checkoutSkill;
    const generation = checkoutGeneration;
    if (!skill || typeOf(skill) !== "rl" || !["owned", "install-error"].includes(checkoutStage)) return;
    checkoutStage = "installing";
    checkoutError = "";
    rlStage = "check";
    rlProgress = 0;
    try {
      await installRlSkill(skill, {
        allowOtherRobot: rlOtherOk,
        onStage: (stage, p) => {
          if (generation !== checkoutGeneration) return;
          if (stage !== rlStage) {
            clearTimeout(rlSlowTimer);
            rlSlow = false;
            if (stage === "download") {
              rlSlowTimer = setTimeout(() => { if (rlStage === "download" && rlProgress < 0.02) rlSlow = true; }, 12000);
            }
          }
          rlStage = stage;
          rlProgress = p || 0;
          if (rlProgress >= 0.02) rlSlow = false;
        },
      });
      if (generation !== checkoutGeneration) return;
      await loadRl();
      checkoutStage = "paid";
    } catch (e) {
      if (generation !== checkoutGeneration) return;
      console.error("RL install failed:", e);
      checkoutStage = "install-error";
      checkoutError = e instanceof RlInstallError ? e.message : (e.message || "The skill could not be installed");
    }
  }
  const rlSteps = [
    { id: "check", label: "Checking the robot" },
    { id: "download", label: "Downloading" },
    { id: "verify", label: "Checking the file" },
    { id: "install", label: "Installing and self-testing" },
  ];

  async function installPurchasedSkill() {
    if (typeOf(checkoutSkill) === "rl") return installStoreRl();
    const skill = checkoutSkill;
    const generation = checkoutGeneration;
    if (!skill || typeOf(skill) !== "wasm" || !["owned", "install-error"].includes(checkoutStage)) return;
    checkoutStage = "installing";
    checkoutError = "";
    try {
      // The gateway returns Lua deployment steps; fetching them alone does
      // not put the Move skill on the robot.
      await installMotionSkill(skill.id, {
        deploySkill,
        enqueueLua,
        grantWrites,
        onPaths: (paths) => rememberDeployment(skill.id, paths),
      });
      if (generation !== checkoutGeneration) return;
      checkoutStage = "paid";
    } catch (e) {
      if (generation !== checkoutGeneration) return;
      console.error("Deploy failed:", e);
      checkoutStage = "install-error";
      checkoutError = e.message || "The skill could not be installed";
    }
  }
  function retryPurchase() {
    if (typeOf(checkoutSkill) === "wasm" || typeOf(checkoutSkill) === "rl") installPurchasedSkill();
    else {
      purchaseStarted = false;
      finishPurchase(checkoutSkill);
    }
  }
  async function copyCheckoutUrl() {
    try { await navigator.clipboard.writeText(checkoutUrl); copied = true; setTimeout(() => (copied = false), 1800); } catch {}
  }
  $effect(() => () => stopCheckoutPoll());
</script>

{#snippet icon(s, size)}
  <span
    class="app-ico"
    class:motion={typeOf(s) === "wasm"}
    class:rl={typeOf(s) === "rl" && !s?.icon_url}
    class:has-image={Boolean(s?.icon_url)}
    style="--s: {size}px"
    aria-hidden="true"
  >
    {#if s?.icon_url}
      <img
        src={s.icon_url}
        alt=""
        loading="lazy"
        referrerpolicy="no-referrer"
        onload={(e) => e.currentTarget.parentElement.classList.remove("broken")}
        onerror={(e) => e.currentTarget.parentElement.classList.add("broken")}
      >
    {/if}
    {#if typeOf(s) === "rl" && !s?.icon_url}
      <svg width={Math.round(size * 0.52)} height={Math.round(size * 0.52)} viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><circle cx="6" cy="6" r="2"/><circle cx="18" cy="6" r="2"/><circle cx="12" cy="18" r="2"/><path d="M7.5 7.5l3.5 8.5M16.5 7.5L13 16M8 6h8"/></svg>
    {:else}
      <i></i><i></i>
    {/if}
  </span>
{/snippet}

{#snippet getBtn(s, big)}
  <button
    type="button"
    class="get"
    class:big
    class:owned={isOwned(s.id)}
    onclick={(e) => { e.stopPropagation(); act(s); }}
    aria-label="{buttonLabel(s)} {s.title}"
  >{buttonLabel(s)}</button>
{/snippet}

{#snippet row(s, rank)}
  <li class="row">
    <button type="button" class="row-main" onclick={() => openDetail(s)}>
      {#if rank}<span class="rank">{rank}</span>{/if}
      {@render icon(s, 58)}
      <span class="row-txt">
        <span class="row-name">{s.title}</span>
        <span class="row-desc">{rowSubtitle(s)}</span>
      </span>
    </button>
    {@render getBtn(s, false)}
  </li>
{/snippet}

<div class="store">
  {#if detailSkill}
    <!-- ═══ Skill page ═══ -->
    <div class="scroll">
      <div class="inner">
        <div class="topbar">
          <button type="button" class="round" onclick={closeDetail} aria-label="Back to the Store">
            <svg width="18" height="18" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.4" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="M15 6l-6 6 6 6"/></svg>
          </button>
        </div>
        <div class="d-hero">
          {@render icon({ ...detailSkill, icon_url: detailSkill.icon_url || detailManifest?.icon_url }, 108)}
          <div class="d-txt">
            <h1>{detailManifest?.name || detailSkill.title}</h1>
            <span class="d-sub">{author(detailSkill)} · v{detailManifest?.version || detailSkill.current_version || "1.0"}</span>
            <div class="d-act">
              {@render getBtn(detailSkill, true)}
              <span class="kind-chip" class:motion={typeOf(detailSkill) === "wasm"} class:rl={typeOf(detailSkill) === "rl"}>{kindLabel(detailSkill)}</span>
            </div>
          </div>
        </div>

        {#if detailLoading}
          <div class="sk-block" aria-hidden="true"></div>
        {:else}
          {#if detailManifest?.description || detailSkill.description}
            <p class="d-desc">{detailManifest?.description || detailSkill.description}</p>
          {/if}
          {#if typeOf(detailSkill) === "rl"}
            {@const compat = rlCompatibility(detailSkill, thisRobot)}
            {#if !compat.ok}
              <p class="rl-warn">{compat.reason}</p>
            {/if}
            <p class="rl-how">{rlKind(detailSkill).how}. It runs on the robot's own chip; the first time, start it with the robot lifted on a stand.</p>
          {:else}
            <SkillPreview
              skillId={detailData?.id || detailSkill.id}
              version={detailManifest?.version || detailData?.current_version || detailSkill.current_version || "1.0"}
              preview={detailData?.preview}
            />
          {/if}
          {#if detailManifest?.capabilities?.length}
            <section class="d-sec">
              <h2>Uses</h2>
              <div class="chips">{#each detailManifest.capabilities as c}<span class="chip">{c}</span>{/each}</div>
            </section>
          {/if}
          {#if detailManifest?.readme}
            <section class="d-sec">
              <h2>About this skill</h2>
              <p class="readme">{detailManifest.readme}</p>
            </section>
          {/if}
          <section class="d-sec facts">
            <div><span>Price</span><b>{priceLabel(detailSkill)}</b></div>
            <div><span>Version</span><b>{detailManifest?.version || detailSkill.current_version || "1.0"}</b></div>
            {#if typeOf(detailSkill) === "rl"}
              <div><span>For</span><b>{(detailSkill.robot || "").toUpperCase() || "?"}</b></div>
              <div><span>Type</span><b>{rlKind(detailSkill).label}</b></div>
              <div><span>Size</span><b>{Math.round((detailSkill.artifact_size_bytes || 0) / 1024)} KB</b></div>
            {:else}
              <div><span>Runs</span><b>{typeOf(detailSkill) === "wasm" ? "On the robot" : "With the AI"}</b></div>
            {/if}
          </section>
          {#if isOwned(detailSkill.id)}
            <button type="button" class="refund" disabled={actionInFlight === detailSkill.id} onclick={() => handleRefund(detailSkill.id)}>
              {actionInFlight === detailSkill.id ? "Processing…" : "Refund and remove"}
            </button>
          {/if}
        {/if}
      </div>
    </div>
  {:else}
    <!-- ═══ Browse ═══ -->
    <div class="scroll" bind:this={scrollEl}>
      <div class="inner">
        <header class="head">
          {#if searching}
            <label class="search">
              <svg width="18" height="18" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.4" stroke-linecap="round" aria-hidden="true"><circle cx="11" cy="11" r="7"/><path d="M20 20l-4-4"/></svg>
              <span class="sr">Search the Store</span>
              <input type="search" bind:this={searchInput} bind:value={query} placeholder="Search skills" />
            </label>
            <button type="button" class="text-btn" onclick={closeSearch}>Cancel</button>
          {:else}
            <h1>Store</h1>
            <div class="head-actions">
              <label class="currency">
                <span>Prices in</span>
                <select aria-label="Display currency" value={displayCurrency} onchange={(e) => onCurrencyChange(e.currentTarget.value)}>
                  {#each DISPLAY_CURRENCIES as c}<option value={c}>{c}</option>{/each}
                </select>
              </label>
              <button type="button" class="round" onclick={openSearch} aria-label="Search the Store">
                <svg width="20" height="20" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.4" stroke-linecap="round" aria-hidden="true"><circle cx="11" cy="11" r="7"/><path d="M20 20l-4-4"/></svg>
              </button>
            </div>
          {/if}
        </header>

        {#if searching}
          {#if query.trim() && results.length === 0}
            <p class="muted">No skills match “{query}”.</p>
          {:else}
            <ul class="rows">{#each results as s (s.id)}{@render row(s, 0)}{/each}</ul>
          {/if}
        {:else}
          <div class="tabs" role="tablist" aria-label="Skill category">
            <button type="button" role="tab" aria-selected={kind === "awa"} class:on={kind === "awa"} onclick={() => pickKind("awa")}>Web skills</button>
            <button type="button" role="tab" aria-selected={kind === "wasm"} class:on={kind === "wasm"} onclick={() => pickKind("wasm")}>Move skills</button>
            <button type="button" role="tab" aria-selected={kind === "rl"} class:on={kind === "rl"} onclick={() => pickKind("rl")}>RL skills</button>
          </div>

          {#if kind === "rl"}
            <section class="collection-hero rl">
              <div>
                <span class="kicker">RL skills</span>
                <h2>Learned on the robot's own chip</h2>
                <p>Walks and moves trained in simulation with reinforcement learning, running on the ESP32-S3 itself. Some come with the firmware; more are in the Store below.</p>
              </div>
              <span class="collection-mark" aria-hidden="true"><i></i><i></i></span>
            </section>
            <h3 class="rl-sec">Built into the firmware</h3>
            <ul class="rows">
              {#each RL_SKILLS as r (r.id)}
                {@const onRobot = rlBuiltins?.includes(r.policy)}
                <li class="row">
                  <button type="button" class="row-main" onclick={() => (rlOpen = r)}>
                    <span class="app-ico rl" style="--s: 58px" aria-hidden="true">
                      <svg width="30" height="30" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"><circle cx="6" cy="6" r="2"/><circle cx="18" cy="6" r="2"/><circle cx="12" cy="18" r="2"/><path d="M7.5 7.5l3.5 8.5M16.5 7.5L13 16M8 6h8"/></svg>
                    </span>
                    <span class="row-txt">
                      <span class="row-name">{r.title}</span>
                      <span class="row-desc">RL skill · {r.tagline}</span>
                      <span class="rl-meta">For {ROBOT_NAME[r.robot] || r.robot} · {r.price} · {rlBuiltins === null ? "checking the robot…" : onRobot ? "on this robot" : "not in this firmware"}</span>
                    </span>
                  </button>
                  <button type="button" class="get" class:owned={onRobot} onclick={() => (rlOpen = r)} aria-label="Open {r.title}">Open</button>
                </li>
              {/each}
            </ul>
            <h3 class="rl-sec">From the Store{thisRobot ? ` · for ${thisRobot.toUpperCase()}` : ""}</h3>
            {#if rlStatus === null && rlBuiltins !== null}
              <p class="muted small">This robot's firmware has no RL skills, so it can't install them. Update the firmware first.</p>
            {:else if rlStore === null}
              {#each [0, 1] as _}<div class="sk-row" aria-hidden="true"></div>{/each}
            {:else if rlStoreError}
              <div class="empty">
                <p class="empty-title">The Store isn't reachable</p>
                <p class="muted">The robot needs to be on Wi‑Fi with internet to show RL skills from the Store.</p>
                <button type="button" class="dark-btn" onclick={loadRlStore}>Try again</button>
              </div>
            {:else if rlStore.length === 0}
              <p class="muted small">No RL skills for {thisRobot ? thisRobot.toUpperCase() : "this robot"} in the Store yet. New ones appear here as they're published.</p>
            {:else}
              <ul class="rows">{#each rlStore as s (s.id)}{@render row(s, 0)}{/each}</ul>
            {/if}
            <p class="muted small">Installing a Store RL skill makes it this robot's custom RL skill (a get-up becomes its get-up). Run it from Skills → RL skills.</p>
          {:else if loading}
            {#if slow}<p class="muted small">The MangDang Store is slow to answer: after a quiet period it can take up to a minute. Your robot is fine, the controller and the other pages keep working.</p>{/if}
            <div class="sk-hero" aria-hidden="true"></div>
            {#each [0, 1, 2] as _}<div class="sk-row" aria-hidden="true"></div>{/each}
          {:else if error}
            <div class="empty">
              <p class="empty-title">The Store isn't reachable</p>
              <p class="muted">The robot needs to be on Wi‑Fi with internet to open the Store.</p>
              <button type="button" class="dark-btn" onclick={refreshAll}>Try again</button>
            </div>
          {:else if collection}
            <button type="button" class="back-link" onclick={closeCollection}>
              <svg width="17" height="17" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.4" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="M15 6l-6 6 6 6"/></svg>
              Store
            </button>
            <section class="collection-hero" class:motion={kind === "wasm"}>
              <div>
                <span class="kicker">{kindName} skills</span>
                <h2>{collectionTitle}</h2>
                <p>{collection.tag ? `Explore every ${tagLabel(collection.tag)} skill.` : `Browse the full ${kindName} skill collection.`}</p>
              </div>
              <span class="collection-mark" aria-hidden="true"><i></i><i></i></span>
            </section>

            {#if categories.length}
              <div class="tag-scroller collection-tags" aria-label="Filter by tag">
                <button type="button" class:on={!collection.tag} onclick={() => openCollection()}>All</button>
                {#each categories as c}
                  <button type="button" class:on={collection.tag?.toLocaleLowerCase() === c.tag.toLocaleLowerCase()} onclick={() => openCollection(c.tag)} aria-label={`${c.promoted ? "Promoted: " : ""}${tagLabel(c.tag)}, ${c.count} ${c.count === 1 ? "skill" : "skills"}`}>
                    {#if c.promoted}<span class="promoted-mark" aria-hidden="true">★</span>{/if}
                    <span>{tagLabel(c.tag)}</span><span class="tag-count">{c.count}</span>
                  </button>
                {/each}
              </div>
            {/if}

            <div class="list-tools">
              <span>{collectionSkills.length} {collectionSkills.length === 1 ? "skill" : "skills"}</span>
              <label>Sort by
                <select bind:value={sortOrder} aria-label="Sort skills">
                  <option value="popular">Popular</option>
                  <option value="latest">Latest</option>
                  <option value="oldest">Oldest</option>
                </select>
              </label>
            </div>
            {#if collectionSkills.length}
              <ul class="rows collection-rows">
                {#each collectionSkills as s, i (s.id)}{@render row(s, sortOrder === "popular" ? i + 1 : 0)}{/each}
              </ul>
            {:else}
              <div class="empty"><p class="empty-title">No skills in this category yet</p><button type="button" class="text-btn" onclick={() => openCollection()}>View all {kindName} skills</button></div>
            {/if}
          {:else if ofKind.length === 0}
            <div class="empty">
              <p class="empty-title">Nothing here yet</p>
              <p class="muted">New {kindName.toLowerCase()} skills appear here as they're published.</p>
            </div>
          {:else}
            <section class="category-section">
              <div class="sec-head">
                <h2>Browse by tag</h2>
                <button type="button" class="text-btn" onclick={() => openCollection()}>See all</button>
              </div>
              {#if categories.length}
                <div class="tag-scroller" aria-label={`${kindName} skill tags`}>
                  {#each categories.slice(0, 8) as c, i}
                    <button type="button" class:accent={i % 3 !== 1} class:motion={kind === "wasm"} onclick={() => openCollection(c.tag)} aria-label={`${c.promoted ? "Promoted: " : ""}${tagLabel(c.tag)}, ${c.count} ${c.count === 1 ? "skill" : "skills"}`}>
                      {#if c.promoted}<span class="promoted-mark" aria-hidden="true">★</span>{/if}
                      <span>{tagLabel(c.tag)}</span><span class="tag-count">{c.count}</span>
                    </button>
                  {/each}
                </div>
              {:else}
                <button type="button" class="all-category" onclick={() => openCollection()}>
                  <span>Explore all {kindName} skills</span>
                  <svg width="18" height="18" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="M9 6l6 6-6 6"/></svg>
                </button>
              {/if}
            </section>

            {#if featured}
              <section class="feat-wrap">
                <div><span class="kicker">MangDang featured</span><p class="feat-intro">Best new highlights this week</p></div>
                <button type="button" class="feat" class:motion={kind === "wasm"} class:has-banner={Boolean(featured.banner_url)} onclick={() => openDetail(featured)}>
                  <span class="feat-label">Feature preview</span>
                  <span class="feat-art" class:has-banner={Boolean(featured.banner_url)}>
                    {@render icon(featured, 96)}
                    {#if featured.banner_url}
                      <img
                        class="feat-banner"
                        src={featured.banner_url}
                        alt=""
                        loading="lazy"
                        referrerpolicy="no-referrer"
                        onload={(e) => e.currentTarget.parentElement.classList.remove("broken")}
                        onerror={(e) => e.currentTarget.parentElement.classList.add("broken")}
                      >
                    {/if}
                  </span>
                  <span class="feat-foot">
                    <span class="feat-txt">
                      <span class="feat-name">{featured.title}</span>
                      <span class="feat-desc">{featured.description || rowSubtitle(featured)}</span>
                    </span>
                  </span>
                </button>
                <div class="feat-btn">{@render getBtn(featured, true)}</div>
              </section>
            {/if}

            <section class="chart">
              <button type="button" class="chart-link" onclick={() => openCollection()} aria-label={`View all popular ${kindName} skills`}>
                <span><span class="kicker">{kindName} skills</span><h2>Most popular</h2></span>
                <span class="chart-arrow" aria-hidden="true"><svg width="20" height="20" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.3" stroke-linecap="round" stroke-linejoin="round"><path d="M9 6l6 6-6 6"/></svg></span>
              </button>
              <ul class="rows">
                {#each topChart as s, i (s.id)}{@render row(s, i + 1)}{/each}
              </ul>
              {#if ofKind.length > topChart.length}<button type="button" class="view-all" onclick={() => openCollection()}>View all {ofKind.length} skills</button>{/if}
            </section>
          {/if}
        {/if}
      </div>
    </div>
  {/if}

  <!-- ═══ Checkout sheet ═══ -->
  {#if checkoutSkill}
    <div class="scrim" onclick={closeCheckout} role="presentation"></div>
    <div class="sheet" role="dialog" aria-modal="true" aria-label="Checkout">
      <span class="grab" aria-hidden="true"></span>
      <div class="pay-item">
        {@render icon(checkoutSkill, 52)}
        <span class="pay-txt"><b>{checkoutSkill.title}</b><span>{kindLabel(checkoutSkill)}</span></span>
        <b class="pay-amt">{priceLabel(checkoutSkill)}</b>
      </div>

      {#if checkoutStage === "owned" && typeOf(checkoutSkill) === "rl"}
        {@const compat = rlCompatibility(checkoutSkill, thisRobot)}
        {@const replaces = rlReplaces(checkoutSkill, rlStatus)}
        <div class="done">
          <span class="tick" aria-hidden="true"><svg width="30" height="30" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="3" stroke-linecap="round" stroke-linejoin="round"><path d="M4 12.5l6 5.5L20 6"/></svg></span>
          <h3>{checkoutOrderId ? "It's yours" : "Install on the robot"}</h3>
          <p class="muted">{rlKind(checkoutSkill).how}. Installing takes about half a minute; keep this page open.</p>
          {#if replaces}<p class="rl-note">{replaces}</p>{/if}
          {#if checkoutOrderId}<p class="order">Order {checkoutOrderId}</p>{/if}
        </div>
        {#if !compat.ok && compat.otherRobot}
          <p class="rl-warn">{compat.reason}</p>
          <label class="rl-ack"><input type="checkbox" bind:checked={rlOtherOk} /> I understand, install it anyway</label>
        {:else if !compat.ok}
          <p class="rl-warn">{compat.reason}</p>
        {/if}
        <button type="button" class="dark-btn wide" disabled={!compat.ok && !(compat.otherRobot && rlOtherOk)} onclick={installPurchasedSkill}>Install on the robot</button>
        <button type="button" class="text-btn wide" onclick={closeCheckout}>{checkoutOrderId ? "Later" : "Cancel"}</button>
      {:else if checkoutStage === "owned"}
        <div class="done">
          <span class="tick" aria-hidden="true"><svg width="30" height="30" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="3" stroke-linecap="round" stroke-linejoin="round"><path d="M4 12.5l6 5.5L20 6"/></svg></span>
          <h3>It's yours</h3>
          <p class="muted">You now own {checkoutSkill.title}. Download it to the robot now, or install it later from Skills.</p>
          {#if checkoutOrderId}<p class="order">Order {checkoutOrderId}</p>{/if}
        </div>
        <button type="button" class="dark-btn wide" onclick={installPurchasedSkill}>Download now</button>
        <button type="button" class="text-btn wide" onclick={closeCheckout}>Dismiss</button>
      {:else if checkoutStage === "paid" && typeOf(checkoutSkill) === "rl"}
        <div class="done">
          <span class="tick" aria-hidden="true"><svg width="30" height="30" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="3" stroke-linecap="round" stroke-linejoin="round"><path d="M4 12.5l6 5.5L20 6"/></svg></span>
          <h3>Installed</h3>
          <p class="muted">{checkoutSkill.title} is on the robot and passed its self-test. Try it lifted on a stand first, then on the floor with space around it.</p>
        </div>
        <button type="button" class="dark-btn wide" onclick={() => { const s = checkoutSkill; closeCheckout(); rlOpen = rlSheetSkill(s); }}>Try it now</button>
        <button type="button" class="text-btn wide" onclick={closeCheckout}>Keep browsing</button>
      {:else if checkoutStage === "paid"}
        <div class="done">
          <span class="tick" aria-hidden="true"><svg width="30" height="30" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="3" stroke-linecap="round" stroke-linejoin="round"><path d="M4 12.5l6 5.5L20 6"/></svg></span>
          <h3>{isFree(checkoutSkill) ? "It's yours" : "Payment done"}</h3>
          <p class="muted">{checkoutSkill.title} {typeOf(checkoutSkill) === "wasm" ? "is installed on the robot" : "is ready in Web skills"}.</p>
          {#if checkoutOrderId}<p class="order">Order {checkoutOrderId}</p>{/if}
        </div>
        <button type="button" class="dark-btn wide" onclick={() => { closeCheckout(); onNavigate?.("skills"); }}>Open Skills</button>
        <button type="button" class="text-btn wide" onclick={closeCheckout}>Keep browsing</button>
      {:else if checkoutStage === "install-error" && typeOf(checkoutSkill) === "rl"}
        <p class="err">Not installed. {checkoutError}</p>
        <button type="button" class="dark-btn wide" onclick={retryPurchase}>Try again</button>
        <button type="button" class="text-btn wide" onclick={closeCheckout}>Close</button>
      {:else if checkoutStage === "install-error"}
        <p class="err">Purchase complete, but the {typeOf(checkoutSkill) === "wasm" ? "Move skill was not installed" : "Web skill could not be refreshed"}: {checkoutError}</p>
        <button type="button" class="dark-btn wide" onclick={retryPurchase}>Retry install</button>
        <button type="button" class="text-btn wide" onclick={closeCheckout}>Close</button>
      {:else if checkoutStage === "error"}
        <p class="err">{checkoutError || "Something went wrong."}</p>
        <button type="button" class="dark-btn wide" onclick={() => handleCheckout(checkoutSkill)}>Try again</button>
        <button type="button" class="text-btn wide" onclick={closeCheckout}>Close</button>
      {:else if checkoutStage === "installing" && typeOf(checkoutSkill) === "rl"}
        {@const at = rlSteps.findIndex((x) => x.id === rlStage)}
        <ol class="rl-steps" aria-live="polite">
          {#each rlSteps as step, i (step.id)}
            <li class:past={i < at} class:now={i === at}>
              <span class="dot" aria-hidden="true">{#if i < at}✓{:else if i === at}<span class="spinner"></span>{/if}</span>
              <span>{step.label}{#if step.id === "download" && i === at && rlProgress > 0}{` · ${Math.round(rlProgress * 100)}%`}{/if}</span>
            </li>
          {/each}
        </ol>
        {#if rlSlow}
          <p class="muted small center">The Store is slow to answer: after a quiet period it can take up to a minute. Your robot is fine.</p>
        {/if}
        <p class="muted small center">The robot downloads it itself, so this carries on if your phone sleeps. It keeps its current skill until the new one passes its self-test.</p>
      {:else if checkoutStage === "installing"}
        <p class="muted center"><span class="spinner" aria-hidden="true"></span>Installing on the robot…</p>
      {:else if checkoutStage === "fulfilling"}
        <p class="muted center"><span class="spinner" aria-hidden="true"></span>{typeOf(checkoutSkill) === "wasm" ? "Confirming your Move skill…" : typeOf(checkoutSkill) === "rl" ? "Confirming your RL skill…" : "Preparing your Web skill…"}</p>
      {:else if checkoutStage === "creating"}
        <p class="muted center"><span class="spinner" aria-hidden="true"></span>Getting checkout ready…</p>
      {:else}
        {#if !isFree(checkoutSkill)}
          <p class="muted small">Charged in {canonicalCurrency(checkoutSkill)}; your bank may show a slightly different amount.</p>
        {/if}
        <p class="muted">Payment happens on a secure page. Open the link in your browser; this sheet updates when it's paid.</p>
        <div class="link-box"><span>{checkoutUrl}</span></div>
        <div class="pay-btns">
          <button type="button" class="ghost-btn" onclick={copyCheckoutUrl}>{copied ? "Copied" : "Copy link"}</button>
          <button type="button" class="dark-btn" onclick={() => window.open(checkoutUrl, "_blank")}>Open checkout</button>
        </div>
        <p class="waiting"><span class="pulse" aria-hidden="true"></span>Waiting for payment…</p>
      {/if}
    </div>
  {/if}

  {#if rlOpen}
    <RLSkillSheet skill={rlOpen} onClose={() => { rlOpen = null; loadRl(); }} />
  {/if}
</div>

<style>
  .store { position: absolute; inset: 0; display: flex; flex-direction: column; background: #fff; color: var(--ink); }
  .scroll { flex: 1; min-height: 0; overflow-y: auto; }
  .inner { max-width: var(--page-max); margin: 0 auto; padding: calc(22px + var(--safe-top)) 20px 28px; display: flex; flex-direction: column; gap: 18px; }

  .head { display: flex; align-items: center; justify-content: space-between; gap: 10px; min-height: 48px; }
  .head h1 { font-size: 34px; font-weight: 800; letter-spacing: -0.035em; }
  .head-actions { display: flex; align-items: center; gap: 8px; }
  .round { width: 44px; height: 44px; border-radius: 22px; border: none; background: var(--ground); color: var(--ink); display: grid; place-items: center; cursor: pointer; flex-shrink: 0; transition: background var(--dur-fast), transform var(--dur-fast); }
  .round:active { transform: scale(0.94); }
  .search { flex: 1; display: flex; align-items: center; gap: 8px; height: 44px; padding: 0 14px; border-radius: 22px; background: var(--ground); color: var(--sub); }
  .search input { flex: 1; min-width: 0; border: none; background: transparent; font-size: 16px; color: var(--ink); outline: none; }
  .search:focus-within { outline: 3px solid var(--ink); outline-offset: 2px; }
  .text-btn { height: 40px; border: none; background: transparent; color: #1F5FBF; font-size: 15px; font-weight: 700; cursor: pointer; padding: 0 6px; }
  .text-btn.wide { width: 100%; }

  .tabs { display: flex; gap: 8px; margin-top: -6px; overflow-x: auto; scrollbar-width: none; }
  .tabs::-webkit-scrollbar { display: none; }
  .tabs button { height: 40px; padding: 0 17px; border-radius: 20px; border: none; background: var(--ground); color: #3F3C37; font-size: 14px; font-weight: 750; cursor: pointer; white-space: nowrap; transition: background var(--dur-fast), color var(--dur-fast); }
  .tabs button.on { background: var(--ink); color: #fff; }

  .kicker { font-size: 11px; font-weight: 800; letter-spacing: 0.12em; text-transform: uppercase; color: var(--sub); }
  .sec-head { display: flex; align-items: center; justify-content: space-between; gap: 12px; margin-bottom: 8px; }
  .sec-head h2 { font-size: 17px; font-weight: 800; letter-spacing: -0.01em; }

  .tag-scroller { display: flex; gap: 8px; overflow-x: auto; margin: 0 -20px; padding: 0 20px 4px; scrollbar-width: none; scroll-padding: 20px; }
  .tag-scroller::-webkit-scrollbar { display: none; }
  .tag-scroller button { flex: 0 0 auto; min-height: 38px; padding: 0 16px; border: none; border-radius: 19px; background: var(--ground); color: var(--ink); font-size: 14px; font-weight: 750; cursor: pointer; display: inline-flex; align-items: center; gap: 6px; }
  .promoted-mark { font-size: 12px; }
  .tag-count { min-width: 18px; padding: 1px 5px; border-radius: 9px; background: rgba(17, 17, 17, 0.08); font-size: 11px; line-height: 16px; text-align: center; }
  .tag-scroller button.on .tag-count { background: rgba(255, 255, 255, 0.18); }
  .tag-scroller button.accent { background: var(--mpx-yellow); }
  .tag-scroller button.accent.motion { background: #CFE3FF; }
  .all-category { width: 100%; min-height: 48px; padding: 0 15px; border: none; border-radius: 14px; background: var(--ground); display: flex; align-items: center; justify-content: space-between; font-size: 14px; font-weight: 700; cursor: pointer; }

  .feat-wrap { position: relative; display: flex; flex-direction: column; gap: 10px; margin-top: 2px; }
  .feat-intro { margin-top: 3px; font-size: 14px; color: var(--sub); }
  .feat {
    --feat-bg: var(--mpx-yellow); --feat-overlay: rgba(255, 223, 0, 0.94);
    position: relative; overflow: hidden; width: 100%; height: 220px; min-height: 220px; border: none; border-radius: 24px; padding: 0; cursor: pointer; text-align: left;
    background: var(--feat-bg); color: var(--ink);
    display: flex; flex-direction: column; justify-content: flex-start; gap: 0;
    box-shadow: 0 8px 26px rgba(139, 124, 0, 0.12);
  }
  .feat::after { content: ""; position: absolute; width: 210px; height: 210px; top: 24px; right: -74px; border: 1px solid rgba(17,17,17,.1); border-radius: 50%; pointer-events: none; }
  .feat.motion { --feat-bg: #CFE3FF; --feat-overlay: rgba(207, 227, 255, 0.94); box-shadow: 0 8px 26px rgba(31, 95, 191, 0.1); }
  .feat.has-banner::before { content: ""; position: absolute; z-index: 1; inset: 30% 0 0; pointer-events: none; background: linear-gradient(to bottom, transparent, var(--feat-overlay) 58%, var(--feat-bg)); }
  .feat.has-banner::after { display: none; }
  .feat-label { position: absolute; z-index: 2; top: 14px; left: 50%; transform: translateX(-50%); padding: 4px 8px; border-radius: 10px; background: rgba(255, 255, 255, 0.82); font-size: 10px; font-weight: 800; letter-spacing: 0.15em; text-transform: uppercase; white-space: nowrap; }
  .feat-art { position: absolute; z-index: 0; inset: 0; display: flex; align-items: center; justify-content: center; width: 100%; height: 100%; }
  .feat-art.has-banner { overflow: hidden; background: var(--ground); }
  .feat-banner { position: absolute; inset: 0; width: 100%; height: 100%; object-fit: cover; }
  .feat-art:global(.broken) .feat-banner { display: none; }
  .feat-art .app-ico i { width: 20px; height: 56px; border-radius: 8px; transform-origin: 50% 60%; animation: blink 4.2s ease-in-out infinite; }
  .feat-art .app-ico i + i { animation-delay: 0.05s; }
  @keyframes blink { 0%, 94%, 100% { transform: scaleY(1); } 97% { transform: scaleY(0.1); } }
  .feat-foot { position: relative; z-index: 2; display: flex; align-items: flex-end; justify-content: space-between; gap: 12px; width: 100%; margin-top: auto; padding: 18px 88px 20px 20px; }
  .feat-txt { min-width: 0; display: flex; flex-direction: column; gap: 4px; }
  .feat-name { font-size: 22px; line-height: 1.12; font-weight: 800; letter-spacing: -0.025em; }
  .feat-desc { font-size: 12px; line-height: 1.35; color: rgba(17, 17, 17, 0.68); white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
  .feat-btn { position: absolute; right: 20px; bottom: 20px; }

  .chart { padding-top: 4px; }
  .chart-link { width: 100%; min-height: 58px; padding: 0; border: none; background: transparent; display: flex; align-items: center; justify-content: space-between; text-align: left; cursor: pointer; }
  .chart-link > span:first-child { display: flex; flex-direction: column; gap: 3px; }
  .chart-link h2 { font-size: 25px; font-weight: 800; letter-spacing: -0.025em; }
  .chart-arrow { width: 34px; height: 34px; border-radius: 17px; background: var(--ground); display: grid; place-items: center; transition: transform var(--dur-fast); }
  .chart-link:active .chart-arrow { transform: translateX(3px); }
  .view-all { width: 100%; height: 44px; margin-top: 8px; border: none; border-radius: 12px; background: var(--ground); color: var(--ink); font-size: 14px; font-weight: 750; cursor: pointer; }

  .back-link { align-self: flex-start; display: flex; align-items: center; gap: 2px; min-height: 36px; margin: -4px 0 -10px -7px; border: none; background: transparent; color: var(--sub); font-size: 14px; font-weight: 700; cursor: pointer; }
  .collection-hero { min-height: 156px; padding: 24px; border-radius: 24px; background: var(--mpx-yellow); display: flex; align-items: center; justify-content: space-between; gap: 16px; overflow: hidden; }
  .collection-hero.motion { background: #CFE3FF; }
  .collection-hero.rl { background: var(--ink); color: #fff; }
  .collection-hero.rl .kicker { color: rgba(255,255,255,.6); }
  .collection-hero.rl p { color: rgba(255,255,255,.75); }
  .collection-hero.rl .collection-mark i { background: var(--mpx-yellow); }
  .app-ico.rl { background: var(--ink); color: var(--mpx-yellow); display: grid; place-items: center; }
  .rl-meta { font-size: 12px; color: var(--sub); }
  .collection-hero > div { min-width: 0; }
  .collection-hero .kicker { color: rgba(17,17,17,.58); }
  .collection-hero h2 { margin-top: 5px; font-size: 30px; line-height: 1.05; letter-spacing: -0.035em; }
  .collection-hero p { max-width: 250px; margin-top: 9px; color: rgba(17,17,17,.65); font-size: 13px; line-height: 1.4; }
  .collection-mark { flex: 0 0 auto; display: flex; align-items: center; gap: 7px; transform: rotate(-8deg); }
  .collection-mark i { width: 20px; height: 54px; border-radius: 8px; background: var(--ink); }
  .collection-tags { margin-top: -4px; }
  .tag-scroller.collection-tags button.on { background: var(--ink); color: #fff; }
  .list-tools { display: flex; align-items: center; justify-content: space-between; gap: 12px; margin-bottom: -8px; color: var(--sub); font-size: 12px; font-weight: 650; }
  .list-tools label { display: flex; align-items: center; gap: 6px; }
  .list-tools select { height: 34px; padding: 0 8px; border: none; border-radius: 10px; background: var(--ground); color: var(--ink); font-size: 12px; font-weight: 750; }
  .collection-rows { margin-top: 4px; }

  .rows { list-style: none; }
  .row { display: flex; align-items: center; gap: 12px; border-bottom: 1px solid var(--hair-2); }
  .row-main { flex: 1; min-width: 0; display: flex; align-items: center; gap: 14px; padding: 12px 0; border: none; background: transparent; text-align: left; cursor: pointer; color: var(--ink); }
  .rank { font-size: 15px; font-weight: 800; color: var(--sub); width: 16px; text-align: center; flex-shrink: 0; }
  .row-txt { flex: 1; min-width: 0; display: flex; flex-direction: column; gap: 2px; }
  .row-name { font-size: 16px; font-weight: 700; }
  .row-desc { font-size: 13px; color: var(--sub); white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }

  .app-ico {
    width: var(--s); height: var(--s); border-radius: calc(var(--s) * 0.27); flex-shrink: 0;
    background: var(--mpx-yellow); display: flex; align-items: center; justify-content: center; gap: calc(var(--s) * 0.07);
    overflow: hidden;
  }
  .app-ico.motion { background: #CFE3FF; }
  .app-ico img { width: 100%; height: 100%; object-fit: contain; }
  .app-ico.has-image:not(.broken) { background: var(--ground); }
  .app-ico.has-image:not(.broken) i { display: none; }
  .app-ico:global(.broken) img { display: none; }
  .app-ico i { width: calc(var(--s) * 0.12); height: calc(var(--s) * 0.28); border-radius: calc(var(--s) * 0.05); background: var(--ink); }

  .get {
    height: 32px; min-width: 72px; padding: 0 14px; border-radius: 16px; border: none; flex-shrink: 0;
    background: #EDEAF8; color: #1F5FBF; font-size: 14px; font-weight: 800; text-transform: uppercase; cursor: pointer;
  }
  .get.big { height: 36px; min-width: 80px; background: var(--ink); color: #fff; font-size: 15px; }
  .get.owned { background: var(--ground); color: #1F5FBF; }
  .get.big.owned { background: var(--ink); color: #fff; }

  .currency { display: flex; align-items: center; gap: 5px; font-size: 11px; color: var(--sub); white-space: nowrap; }
  .currency select { width: 65px; border: none; background: var(--ground); border-radius: 10px; height: 34px; padding: 0 5px; font-size: 12px; font-weight: 750; color: var(--ink); }

  .muted { font-size: 14px; line-height: 1.45; color: var(--sub); }
  .muted.small { font-size: 12px; }
  .muted.center { display: flex; align-items: center; justify-content: center; gap: 10px; padding: 18px 0; }
  .empty { background: var(--ground); border-radius: 22px; padding: 28px 20px; display: flex; flex-direction: column; align-items: center; gap: 8px; text-align: center; }
  .empty-title { font-size: 17px; font-weight: 800; }
  .dark-btn { height: 46px; padding: 0 20px; border-radius: 23px; border: none; background: var(--ink); color: #fff; font-size: 15px; font-weight: 700; cursor: pointer; }
  .dark-btn.wide { width: 100%; }
  .ghost-btn { height: 46px; padding: 0 20px; border-radius: 23px; border: none; background: var(--ground); color: var(--ink); font-size: 15px; font-weight: 700; cursor: pointer; }

  .sk-hero { height: 230px; border-radius: 26px; background: var(--ground); }
  .sk-row { height: 70px; border-radius: 16px; background: var(--ground); }
  .sk-block { height: 120px; border-radius: 18px; background: var(--ground); }

  /* detail */
  .topbar { display: flex; }
  .d-hero { display: flex; gap: 18px; align-items: center; }
  .d-txt { display: flex; flex-direction: column; gap: 4px; min-width: 0; }
  .d-txt h1 { font-size: 24px; font-weight: 800; letter-spacing: -0.01em; }
  .d-sub { font-size: 14px; color: var(--sub); }
  .d-act { display: flex; align-items: center; gap: 10px; margin-top: 8px; flex-wrap: wrap; }
  .kind-chip { font-size: 12px; font-weight: 700; padding: 4px 9px; border-radius: 8px; background: #FFF6B0; color: #5B4E00; }
  .kind-chip.motion { background: #E3EEFF; color: #1F4F99; }
  .kind-chip.rl { background: var(--ink); color: var(--mpx-yellow); }

  /* RL skills from the Store */
  .rl-sec { font-size: 13px; font-weight: 800; letter-spacing: 0.08em; text-transform: uppercase; color: var(--sub); margin: 6px 0 -6px; }
  .rl-warn { font-size: 14px; color: #7A4B00; background: #FFF1D6; border-radius: 12px; padding: 10px 12px; }
  .rl-note { font-size: 14px; color: var(--ink); background: var(--ground); border-radius: 12px; padding: 8px 12px; margin-top: 8px; }
  .rl-how { font-size: 15px; line-height: 1.45; color: #3F3C37; }
  .rl-ack { display: flex; align-items: center; gap: 10px; font-size: 15px; font-weight: 600; padding: 4px 2px; cursor: pointer; }
  .rl-ack input { width: 20px; height: 20px; accent-color: var(--ink); }
  .rl-steps { list-style: none; margin: 4px 0; padding: 0; display: flex; flex-direction: column; gap: 10px; }
  .rl-steps li { display: flex; align-items: center; gap: 12px; font-size: 16px; color: var(--sub); }
  .rl-steps li.now { color: var(--ink); font-weight: 700; }
  .rl-steps li.past { color: var(--ink); }
  .rl-steps .dot { width: 26px; height: 26px; border-radius: 13px; background: var(--ground); display: grid; place-items: center; font-size: 14px; font-weight: 800; flex-shrink: 0; }
  .rl-steps li.past .dot { background: var(--ink); color: var(--mpx-yellow); }
  .rl-steps .spinner { margin: 0; }
  .d-desc { font-size: 16px; line-height: 1.5; }
  .d-sec { display: flex; flex-direction: column; gap: 8px; }
  .d-sec h2 { font-size: 18px; font-weight: 800; }
  .chips { display: flex; flex-wrap: wrap; gap: 6px; }
  .chip { font-size: 13px; font-weight: 600; padding: 6px 10px; border-radius: 10px; background: var(--ground); }
  .readme { font-size: 15px; line-height: 1.55; color: #3F3C37; white-space: pre-wrap; }
  .facts { flex-direction: row; background: var(--ground); border-radius: 18px; padding: 14px; justify-content: space-around; text-align: center; }
  .facts div { display: flex; flex-direction: column; gap: 2px; }
  .facts span { font-size: 11px; font-weight: 700; letter-spacing: 0.08em; text-transform: uppercase; color: var(--sub); }
  .facts b { font-size: 15px; }
  .refund { align-self: center; height: 40px; border: none; background: transparent; color: #9B2C20; font-size: 14px; font-weight: 700; cursor: pointer; }

  /* checkout */
  .scrim { position: fixed; inset: 0; z-index: 60; background: rgba(17, 17, 17, 0.4); }
  .sheet {
    position: fixed; left: 0; right: 0; bottom: 0; z-index: 61; max-width: var(--page-max); margin: 0 auto;
    background: #fff; border-radius: 28px 28px 0 0; padding: 10px 20px calc(20px + var(--safe-bottom));
    display: flex; flex-direction: column; gap: 14px; box-shadow: 0 -12px 40px rgba(0, 0, 0, 0.18);
    animation: up var(--dur-slow) var(--ease-spring);
  }
  @keyframes up { from { transform: translateY(100%); } to { transform: none; } }
  .grab { align-self: center; width: 40px; height: 5px; border-radius: 3px; background: #D9D4C7; }
  .pay-item { display: flex; align-items: center; gap: 12px; }
  .pay-txt { flex: 1; display: flex; flex-direction: column; font-size: 13px; color: var(--sub); }
  .pay-txt b { font-size: 16px; color: var(--ink); }
  .pay-amt { font-size: 17px; }
  .link-box { background: var(--ground); border-radius: 14px; padding: 12px 14px; font-family: var(--mono); font-size: 12px; word-break: break-all; color: #3F3C37; }
  .pay-btns { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; }
  .waiting { display: flex; align-items: center; justify-content: center; gap: 8px; font-size: 13px; color: var(--sub); }
  .pulse { width: 8px; height: 8px; border-radius: 4px; background: #F5B301; animation: pulse 1.2s ease-in-out infinite; }
  @keyframes pulse { 50% { opacity: 0.3; } }
  .done { display: flex; flex-direction: column; align-items: center; gap: 6px; text-align: center; padding: 6px 0; }
  .tick { width: 60px; height: 60px; border-radius: 30px; background: #1E7B34; color: #fff; display: grid; place-items: center; }
  .done h3 { font-size: 20px; font-weight: 800; }
  .order { font-family: var(--mono); font-size: 12px; color: var(--sub); }
  .err { font-size: 14px; color: #9B2C20; background: #FBEAE7; border-radius: 12px; padding: 10px 12px; }
  .spinner { width: 18px; height: 18px; border-radius: 50%; border: 2.4px solid #D9D4C7; border-top-color: var(--ink); animation: spin 0.8s linear infinite; }
  @keyframes spin { to { transform: rotate(360deg); } }

  button:focus-visible, select:focus-visible { outline: 3px solid var(--ink); outline-offset: 2px; }
  .sr { position: absolute; width: 1px; height: 1px; overflow: hidden; clip: rect(0 0 0 0); white-space: nowrap; }
  @media (max-width: 420px) {
    .inner { padding-left: 18px; padding-right: 18px; }
    .currency > span { display: none; }
    .tabs { gap: 6px; }
    .tabs button { padding: 0 14px; }
    .tag-scroller { margin-left: -18px; margin-right: -18px; padding-left: 18px; padding-right: 18px; }
    .collection-hero { padding: 20px; }
    .collection-mark { opacity: 0.75; transform: scale(0.85) rotate(-8deg); }
  }
  @media (max-width: 340px) {
    .collection-mark { display: none; }
    .feat-foot { padding-right: 76px; }
    .get.big { min-width: 70px; padding: 0 11px; }
  }
</style>
