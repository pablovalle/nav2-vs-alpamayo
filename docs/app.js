/* ==========================================================================
   Nav2 vs. Alpamayo · Application layer
   Zero external dependencies. Renders config-driven metadata, tables,
   publication-grade inline SVG charts and interactive galleries.
   ========================================================================== */

(function () {
  "use strict";

  var CONFIG = window.SITE_CONFIG || {};
  var DATA = window.PAPER_DATA || {};
  var SVGNS = "http://www.w3.org/2000/svg";

  function $(sel, root) { return (root || document).querySelector(sel); }
  function $$(sel, root) { return Array.prototype.slice.call((root || document).querySelectorAll(sel)); }

  function trackEvent(name, params) {
    try {
      if (!name) return;
      var payload = { event: name };
      if (params && typeof params === "object") {
        Object.keys(params).forEach(function (k) { payload[k] = params[k]; });
      }
      if (typeof window.gtag === "function") {
        window.gtag("event", name, params || {});
      } else {
        window.dataLayer = window.dataLayer || [];
        window.dataLayer.push(payload);
      }
    } catch (err) {}
  }

  function esc(value) {
    return String(value == null ? "" : value).replace(/[&<>"']/g, function (ch) {
      return { "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" }[ch];
    });
  }

  function svgEl(tag, attrs, text) {
    var node = document.createElementNS(SVGNS, tag);
    if (attrs) {
      Object.keys(attrs).forEach(function (key) {
        if (attrs[key] !== null && attrs[key] !== undefined) {
          node.setAttribute(key, attrs[key]);
        }
      });
    }
    if (text !== null && text !== undefined) {
      node.textContent = text;
    }
    return node;
  }

  function fmtPct(v) {
    return (Math.round(Number(v) * 10) / 10).toFixed(1) + "%";
  }

  function fmt2(v) {
    return Number(v).toFixed(2);
  }

  var SPEED_OPTIONS = [1, 2, 4];
  var speedState = {};

  function normalizeRate(value, fallback) {
    var n = Number(value);
    if (SPEED_OPTIONS.indexOf(n) !== -1) return n;
    var f = Number(fallback);
    return SPEED_OPTIONS.indexOf(f) !== -1 ? f : 2;
  }

  function applyPlaybackRate(video, rate) {
    if (!video || !isFinite(rate) || rate <= 0) return;
    try {
      video.defaultPlaybackRate = rate;
      video.playbackRate = rate;
    } catch (err) {}
  }

  function bindRatePersistence(video, key) {
    if (!video) return;
    if (!video.__speedBindings) video.__speedBindings = {};
    if (video.__speedBindings[key]) return;
    video.__speedBindings[key] = true;
    ["loadedmetadata", "loadeddata", "canplay", "play", "playing"].forEach(function (evt) {
      video.addEventListener(evt, function () {
        applyPlaybackRate(video, speedState[key]);
      });
    });
  }

  function renderSpeedGroup(selector, config, video) {
    var group = $(selector);
    if (!group) return;
    var cfg = config && typeof config === "object" ? config : {};
    var defaultRate = normalizeRate(cfg.defaultRate, 2);
    var selected = normalizeRate(speedState[selector], defaultRate);
    speedState[selector] = selected;

    group.innerHTML = '<span class="speed-label" aria-hidden="true">Speed</span>' +
      SPEED_OPTIONS.map(function (rate) {
        var active = rate === selected;
        var title = "Play at " + rate + "× speed" + (rate === defaultRate ? " (default)" : "");
        return '<button type="button" data-rate="' + rate + '" aria-pressed="' + (active ? "true" : "false") +
          '" title="' + esc(title) + '">' + rate + "×</button>";
      }).join("");

    function setRate(rate) {
      rate = normalizeRate(rate, selected);
      speedState[selector] = rate;
      applyPlaybackRate(video, rate);
      $$("button[data-rate]", group).forEach(function (b) {
        b.setAttribute("aria-pressed", String(parseFloat(b.getAttribute("data-rate")) === rate));
      });
    }

    setRate(selected);
    bindRatePersistence(video, selector);

    group.onclick = function (ev) {
      var btn = ev.target.closest("button[data-rate]");
      if (!btn) return;
      ev.stopPropagation();
      var rate = parseFloat(btn.getAttribute("data-rate"));
      if (!isFinite(rate)) return;
      setRate(rate);
      trackEvent("video_speed_change", {
        player: String(selector || "").replace(/^#/, ""),
        speed: rate
      });
    };
  }

  function composeCaption(captionLead, caption) {
    var lead = captionLead ? "<b>" + esc(captionLead) + "</b>" : "";
    var body = caption ? esc(caption) : "";
    return [lead, body].filter(Boolean).join(" ");
  }

  function dotHtml(color) {
    return '<span class="tt-dot" style="background:' + esc(color) + '"></span>';
  }

  /* ========================================================================
     Tooltip helpers
     ======================================================================== */

  var tooltipEl = $("#chart-tooltip");

  function showTooltip(html, clientX, clientY) {
    if (!tooltipEl) return;
    tooltipEl.innerHTML = html;
    tooltipEl.classList.add("visible");
    var rect = tooltipEl.getBoundingClientRect();
    var half = rect.width / 2 + 10;
    var x = Math.min(Math.max(clientX, half), window.innerWidth - half);
    var y = clientY - 14;
    var transform = "translate(-50%, -100%)";
    if (y - rect.height < 8) {
      y = clientY + 18;
      transform = "translate(-50%, 0)";
    }
    tooltipEl.style.left = x + "px";
    tooltipEl.style.top = y + "px";
    tooltipEl.style.transform = transform;
  }

  function hideTooltip() {
    if (tooltipEl) tooltipEl.classList.remove("visible");
  }

  /* ========================================================================
     Copy helpers
     ======================================================================== */

  function fallbackCopy(text) {
    try {
      var ta = document.createElement("textarea");
      ta.value = text;
      ta.setAttribute("readonly", "");
      ta.style.position = "fixed";
      ta.style.top = "-1000px";
      ta.style.left = "-1000px";
      document.body.appendChild(ta);
      ta.select();
      var ok = document.execCommand("copy");
      document.body.removeChild(ta);
      return ok;
    } catch (err) {
      return false;
    }
  }

  function copyText(text) {
    if (navigator.clipboard && window.isSecureContext) {
      return navigator.clipboard.writeText(text).catch(function () { return fallbackCopy(text); });
    }
    return Promise.resolve(fallbackCopy(text));
  }

  var ICON_COPY =
    '<svg viewBox="0 0 20 20" width="14" height="14" fill="none" stroke="currentColor" stroke-width="1.8" aria-hidden="true"><rect x="7" y="7" width="10" height="10" rx="2"/><path d="M13 7V5a2 2 0 0 0-2-2H5a2 2 0 0 0-2 2v6a2 2 0 0 0 2 2h2"/></svg>';
  var ICON_CHECK =
    '<svg viewBox="0 0 20 20" width="14" height="14" fill="none" stroke="currentColor" stroke-width="2.2" aria-hidden="true"><path d="M4 10.5l4 4 8-9" stroke-linecap="round" stroke-linejoin="round"/></svg>';
  var ICON_PLAY =
    '<svg viewBox="0 0 16 16" width="12" height="12" aria-hidden="true" fill="currentColor"><path d="M4 2.5l9 5.5-9 5.5z"/></svg>';
  var ICON_PAUSE =
    '<svg viewBox="0 0 16 16" width="12" height="12" aria-hidden="true" fill="currentColor"><rect x="3" y="2" width="3.4" height="12" rx="1"/><rect x="9.6" y="2" width="3.4" height="12" rx="1"/></svg>';

  function flashButton(btn, successHtml, originalHtml, ms) {
    btn.classList.add("copied");
    btn.innerHTML = successHtml;
    window.setTimeout(function () {
      btn.classList.remove("copied");
      btn.innerHTML = originalHtml;
    }, ms || 1600);
  }

  function bindCopyButton(btn, getText) {
    if (!btn) return;
    var original = btn.innerHTML;
    btn.addEventListener("click", function () {
      var text = typeof getText === "function" ? getText() : String(getText || "");
      trackEvent("copy_bibtex");
      copyText(text).then(function () {
        flashButton(btn, ICON_CHECK + "<span>Copied!</span>", original, 1700);
      });
    });
  }

  /* ========================================================================
     Video playback helpers
     ======================================================================== */

  function loadVideoClip(video, mp4, poster, label) {
    if (!video) return;
    video.muted = true;
    video.defaultMuted = true;
    video.setAttribute("muted", "");
    video.playsInline = true;
    video.setAttribute("playsinline", "");
    try { video.pause(); } catch (err) {}
    video.removeAttribute("src");
    $$("source", video).forEach(function (sourceEl) {
      if (mp4) sourceEl.setAttribute("src", mp4);
      sourceEl.setAttribute("type", "video/mp4");
    });
    if (poster) video.setAttribute("poster", poster);
    if (label) video.setAttribute("aria-label", label);
    if (mp4) video.src = mp4;
    video.muted = true;
    try { video.load(); } catch (err) {}
  }

  function safePlay(video) {
    if (!video) return;
    video.muted = true;
    try {
      var p = video.play();
      if (p && typeof p.catch === "function") p.catch(function () {});
    } catch (err) {}
  }

  /* ========================================================================
     Config-driven hero, authors, actions, citation
     ======================================================================== */

  function renderConfig() {
    var paper = CONFIG.paper || {};
    var links = CONFIG.links || {};

    var pageTitle = paper.fullTitle || paper.title || "";
    if (pageTitle) {
      document.title = pageTitle;
      var ogTitle = $("#meta-og-title");
      if (ogTitle) ogTitle.setAttribute("content", pageTitle);
    }

    var heroTitle = $("#hero-title");
    if (heroTitle && paper.title) heroTitle.textContent = paper.title;
    var heroSub = $("#hero-sub");
    if (heroSub) {
      heroSub.textContent = paper.subtitle || paper.title || "";
    }

    var metaDesc = $("#meta-description");
    if (metaDesc && paper.fullTitle) {
      metaDesc.setAttribute("content", "Empirical comparison of zero-shot NVIDIA Alpamayo2-Edge-Robotics, Alpamayo with a reactive LiDAR safety shield, and modular ROS 2 Nav2 across 540 closed-loop indoor navigation simulations.");
    }

    // Hero media metadata from data.js
    var hero = DATA.hero || {};
    var heroVideo = $("#hero-video");
    if (heroVideo && hero.mp4) {
      loadVideoClip(heroVideo, hero.mp4, hero.poster, hero.tag);
    }
    var heroTag = $("#hero-video-tag");
    if (heroTag && hero.tag) heroTag.textContent = hero.tag;
    renderSpeedGroup("#hero-speed", { baseSpeed: hero.baseSpeed, defaultRate: hero.defaultRate }, heroVideo);
    var heroCap = $("#hero-caption");
    if (heroCap && hero.caption) {
      heroCap.innerHTML = composeCaption(hero.captionLead, hero.caption);
    }

    // GitHub nav link and replication CTA
    var gh = $("#nav-github");
    if (gh) {
      if (links.code) {
        gh.setAttribute("href", links.code);
        gh.style.display = "";
      } else {
        gh.style.display = "none";
      }
    }
    var repoLink = $("#replication-repo-link");
    if (repoLink) {
      repoLink.setAttribute("href", links.code || (DATA.replication && DATA.replication.repo) || "#replicate");
    }

    // Overview badge
    var overviewMeta = $("#overview-meta");
    if (overviewMeta) {
      var bits = [];
      if (paper.venue) bits.push(paper.venue);
      if (paper.pages) bits.push(paper.pages + " pages");
      if (paper.version) bits.push(paper.version);
      overviewMeta.textContent = bits.join(" · ");
    }

    // Footer meta
    var footerMeta = $("#footer-meta");
    if (footerMeta) {
      var yearBit = paper.year ? "© " + paper.year + " · " : "";
      footerMeta.textContent = yearBit + "Mondragon University · Simula Research Laboratory";
    }
  }

  function renderAuthors() {
    var block = $("#authors-block");
    if (!block) return;
    var rawAuthors = Array.isArray(CONFIG.authors) ? CONFIG.authors : [];
    var rawAffs = Array.isArray(CONFIG.affiliations) ? CONFIG.affiliations : [];

    if (!rawAuthors.length) {
      block.innerHTML = "";
      return;
    }

    var authors = rawAuthors.map(function (a) {
      return typeof a === "string" ? { name: a } : a;
    });

    var namesHtml = authors.map(function (a) {
      var ids = Array.isArray(a.affiliationIds) ? a.affiliationIds : [];
      var sup = ids.length
        ? '<sup class="author-sup">' + ids.map(function (i) { return esc(i); }).join(",") + "</sup>"
        : "";
      var inner = esc(a.name || "Author") + sup;
      var email = a.email ? String(a.email).trim() : "";
      if (email) {
        return '<span class="author-entry"><a class="author-link" href="mailto:' + esc(email) +
          '" data-email="' + esc(email) + '" title="' + esc(email) + '">' + inner + "</a></span>";
      }
      if (a.url) {
        return '<span class="author-entry"><a href="' + esc(a.url) + '" target="_blank" rel="noopener">' + inner + "</a></span>";
      }
      return '<span class="author-entry">' + inner + "</span>";
    }).join("");

    var affHtml = "";
    if (rawAffs.length) {
      affHtml = '<div class="affiliations-line">' + rawAffs.map(function (aff, idx) {
        if (typeof aff === "string") return "<span>" + esc(aff) + "</span>";
        var id = aff.id != null ? aff.id : idx + 1;
        var label = esc(aff.name || "");
        var body = aff.url
          ? '<a href="' + esc(aff.url) + '" target="_blank" rel="noopener">' + label + "</a>"
          : label;
        return '<span><sup class="aff-sup">' + esc(id) + "</sup>" + body + "</span>";
      }).join("") + "</div>";
    }

    block.innerHTML = '<div class="authors-line">' + namesHtml + "</div>" + affHtml;
  }

  function renderHeroActions() {
    var wrap = $("#hero-actions");
    if (!wrap) return;
    var links = CONFIG.links || {};
    var iconPdf =
      '<svg viewBox="0 0 20 20" width="14" height="14" fill="none" stroke="currentColor" stroke-width="1.7" aria-hidden="true"><path d="M6 2.5h5l3.5 3.5v11.5H6z" stroke-linejoin="round"/><path d="M11 2.5V6h3.5M8 10.5h4M8 13.5h3" stroke-linecap="round"/></svg>';
    var iconArxiv =
      '<svg viewBox="0 0 20 20" width="14" height="14" fill="none" stroke="currentColor" stroke-width="1.7" aria-hidden="true"><path d="M4 4.5h12M4 8h12M4 11.5h8M4 15h6" stroke-linecap="round"/></svg>';
    var iconCode =
      '<svg viewBox="0 0 20 20" width="14" height="14" fill="none" stroke="currentColor" stroke-width="1.8" aria-hidden="true"><path d="M7 5L2.5 10 7 15M13 5l4.5 5L13 15" stroke-linecap="round" stroke-linejoin="round"/></svg>';
    var iconData =
      '<svg viewBox="0 0 20 20" width="14" height="14" fill="none" stroke="currentColor" stroke-width="1.7" aria-hidden="true"><ellipse cx="10" cy="5" rx="6" ry="2.4"/><path d="M4 5v5c0 1.3 2.7 2.4 6 2.4s6-1.1 6-2.4V5M4 10v5c0 1.3 2.7 2.4 6 2.4s6-1.1 6-2.4v-5"/></svg>';
    var iconQuote =
      '<svg viewBox="0 0 20 20" width="14" height="14" fill="none" stroke="currentColor" stroke-width="1.7" aria-hidden="true"><path d="M4 12h4V6H4v6zm0 0c0 2-1 3-2 3M12 12h4V6h-4v6zm0 0c0 2-1 3-2 3" stroke-linecap="round" stroke-linejoin="round"/></svg>';

    var items = [];

    if (links.paperPdf) {
      items.push('<a class="btn btn-hero" href="' + esc(links.paperPdf) + '" target="_blank" rel="noopener">' + iconPdf + "<span>Paper</span></a>");
    } else {
      items.push('<span class="btn btn-disabled" aria-disabled="true">' + iconPdf + "<span>Paper · Coming soon</span></span>");
    }

    if (links.arxiv) {
      items.push('<a class="btn btn-hero" href="' + esc(links.arxiv) + '" target="_blank" rel="noopener">' + iconArxiv + "<span>arXiv</span></a>");
    } else {
      items.push('<span class="btn btn-disabled" aria-disabled="true">' + iconArxiv + "<span>arXiv · Coming soon</span></span>");
    }

    if (links.code) {
      items.push('<a class="btn btn-hero" href="' + esc(links.code) + '" target="_blank" rel="noopener">' + iconCode + "<span>Code &amp; Replication</span></a>");
    } else {
      items.push('<a class="btn btn-hero" href="#replicate">' + iconCode + "<span>Code &amp; Replication</span></a>");
    }

    var datasetHref = links.dataset || (links.code ? links.code.replace(/\/+$/, "") + "/tree/main/data/paper_540" : "#replicate");
    var datasetExternal = datasetHref === "#replicate" ? "" : ' target="_blank" rel="noopener"';
    items.push('<a class="btn btn-hero" href="' + esc(datasetHref) + '"' + datasetExternal + ">" + iconData + "<span>Dataset · 540 Runs</span></a>");

    items.push('<a class="btn btn-hero" href="#cite">' + iconQuote + "<span>BibTeX</span></a>");

    wrap.innerHTML = items.join("");
  }

  function buildBibtex() {
    var custom = CONFIG.bibtex;
    if (custom && String(custom).trim()) return String(custom).trim();

    var paper = CONFIG.paper || {};
    var links = CONFIG.links || {};
    var key = CONFIG.citationKey || "valle2026alpamayo";
    var title = paper.fullTitle || paper.title || "";
    var authors = (Array.isArray(CONFIG.authors) ? CONFIG.authors : [])
      .map(function (a) { return typeof a === "string" ? a : a && a.name; })
      .filter(Boolean);

    var fields = [];
    fields.push("  title = {{" + title.replace(/[{}]/g, "") + "}}");
    if (authors.length) fields.push("  author = {" + authors.join(" and ") + "}");
    if (paper.venue) fields.push("  howpublished = {" + paper.venue + "}");
    if (paper.year) fields.push("  year = {" + paper.year + "}");
    var noteBits = [];
    if (paper.version) noteBits.push(paper.version);
    if (paper.pages) noteBits.push(paper.pages + " pages");
    if (noteBits.length) fields.push("  note = {" + noteBits.join(", ") + "}");
    var url = links.arxiv || links.paperPdf || links.code;
    if (url) fields.push("  url = {" + url + "}");

    return "@misc{" + key + ",\n" + fields.join(",\n") + "\n}";
  }

  function renderCitation() {
    var bibtex = buildBibtex();
    var codeEl = $("#bibtex-code");
    if (codeEl) codeEl.textContent = bibtex;
    var keyLabel = $("#citation-key-label");
    if (keyLabel) {
      var firstLine = bibtex.split("\n")[0].replace(/,$/, "");
      keyLabel.textContent = firstLine + " …";
    }
    bindCopyButton($("#copy-bibtex"), buildBibtex);
  }

  /* ========================================================================
     KPI strip
     ======================================================================== */

  function renderKpiStrip() {
    var wrap = $("#kpi-strip");
    if (!wrap) return;
    var colors = { dual: "#0071e3", slate: "#6e6e73", emerald: "#16894b", violet: "#6e44ff" };
    wrap.innerHTML = (DATA.atAGlance || []).map(function (item) {
      var dots = "";
      if (item.accent === "dual") {
        dots = '<span class="kpi-dot" style="background:#0071e3"></span><span class="kpi-dot" style="background:#d93829"></span>';
      } else {
        dots = '<span class="kpi-dot" style="background:' + (colors[item.accent] || "#0071e3") + '"></span>';
      }
      return '<article class="kpi-card">' +
        '<span class="kpi-tag">' + dots + esc(item.label) + "</span>" +
        '<div class="kpi-value">' + esc(item.value) + "</div>" +
        '<p class="kpi-detail">' + esc(item.detail) + "</p>" +
        "</article>";
    }).join("");
  }

  /* ========================================================================
     Dark Showcase band
     ======================================================================== */

  var showcaseState = { id: "", userPaused: false };
  var heroState = { userPaused: false };

  function setVideoToggle(btn, playing) {
    if (!btn) return;
    btn.innerHTML = (playing ? ICON_PAUSE : ICON_PLAY) + "<span>" + (playing ? "Pause" : "Play") + "</span>";
    btn.setAttribute("aria-label", playing ? "Pause video" : "Play video");
    btn.setAttribute("aria-pressed", playing ? "true" : "false");
  }

  function setShowcaseToggle(playing) {
    setVideoToggle($("#showcase-toggle"), playing);
  }

  function updateShowcaseClip(id, autoplay) {
    var showcase = DATA.showcase || {};
    var clips = showcase.clips || [];
    if (!clips.length) return;
    var clip = clips.filter(function (c) { return c.id === id; })[0] || clips[0];
    showcaseState.id = clip.id;

    $$("#showcase-tabs button").forEach(function (btn) {
      var selected = btn.getAttribute("data-clip") === clip.id;
      btn.setAttribute("aria-selected", selected ? "true" : "false");
    });

    var video = $("#showcase-video");
    if (video) {
      video.setAttribute("data-current", clip.id);
      loadVideoClip(video, clip.mp4, clip.poster, clip.label + ", " + clip.caption);
    }
    var tag = $("#showcase-tag");
    if (tag) tag.textContent = clip.tag || "";
    renderSpeedGroup("#showcase-speed", { baseSpeed: clip.baseSpeed, defaultRate: clip.defaultRate }, video);
    var cap = $("#showcase-caption");
    if (cap) cap.innerHTML = composeCaption(clip.captionLead, clip.caption);

    var reduced = window.matchMedia && window.matchMedia("(prefers-reduced-motion: reduce)").matches;
    if (autoplay !== false && !reduced && !showcaseState.userPaused && video) {
      safePlay(video);
    }
    if (video) setShowcaseToggle(!video.paused);
  }

  function renderShowcase() {
    var tabs = $("#showcase-tabs");
    var cards = $("#controller-cards");
    var showcase = DATA.showcase || {};
    if (tabs) {
      tabs.innerHTML = (showcase.clips || []).map(function (clip) {
        return '<button type="button" role="tab" data-clip="' + esc(clip.id) + '" aria-selected="false">' + esc(clip.label) + "</button>";
      }).join("");
      tabs.addEventListener("click", function (ev) {
        var btn = ev.target.closest("button[data-clip]");
        if (!btn) return;
        showcaseState.userPaused = false;
        var clipId = btn.getAttribute("data-clip");
        trackEvent("showcase_clip_select", { clip_id: clipId });
        updateShowcaseClip(clipId, true);
      });
    }

    if (cards) {
      cards.innerHTML = (showcase.controllers || []).map(function (c) {
        var features = (c.features || []).map(function (f) {
          return '<li class="' + (f.ok ? "ok" : "no") + '"><span class="mark ' + (f.ok ? "ok" : "no") + '">' +
            (f.ok ? "✓" : "✕") + "</span>" + esc(f.label) + "</li>";
        }).join("");
        return '<article class="controller-card' + (c.win ? " win" : "") + '">' +
          '<div class="cc-head"><div><h3 class="cc-name">' + esc(c.name) + '</h3><p class="cc-sub">' + esc(c.subtitle) + "</p></div>" +
          (c.win ? '<span class="cc-win">Highest PASS</span>' : "") + "</div>" +
          '<div class="cc-metrics">' +
            '<div><div class="cc-metric-label">PASS</div><div class="cc-metric-val">' + esc(c.pass) + '</div><div class="cc-metric-detail">' + esc(c.passDetail) + "</div></div>" +
            '<div><div class="cc-metric-label">COLL</div><div class="cc-metric-val">' + esc(c.coll) + '</div><div class="cc-metric-detail">≥1 contact</div></div>' +
            '<div><div class="cc-metric-label">Falls</div><div class="cc-metric-val">' + esc(c.falls) + '</div><div class="cc-metric-detail">runs</div></div>' +
          "</div>" +
          '<ul class="cc-list">' + features + "</ul>" +
          '<div class="cc-extra"><span>' + esc(c.extraLabel) + "</span><b>" + esc(c.extra) + "</b></div>" +
          "</article>";
      }).join("");
    }

    var video = $("#showcase-video");
    var toggle = $("#showcase-toggle");
    function toggleShowcasePlayback() {
      if (!video) return;
      if (video.paused) {
        showcaseState.userPaused = false;
        safePlay(video);
      } else {
        showcaseState.userPaused = true;
        video.pause();
      }
    }
    if (toggle) toggle.addEventListener("click", toggleShowcasePlayback);
    if (video) {
      video.addEventListener("click", toggleShowcasePlayback);
      video.addEventListener("play", function () { setShowcaseToggle(true); });
      video.addEventListener("playing", function () { setShowcaseToggle(true); });
      video.addEventListener("pause", function () { setShowcaseToggle(false); });
    }

    if ((showcase.clips || []).length) {
      updateShowcaseClip(showcase.clips[0].id, true);
    }
  }

  /* ========================================================================
     Overview, method, gallery
     ======================================================================== */

  function renderOverview() {
    var kf = $("#key-findings");
    if (kf) {
      kf.innerHTML = (DATA.keyFindings || []).map(function (item) {
        return '<article class="kf-card kf-' + esc(item.accent || "blue") + '">' +
          '<div class="kf-value">' + esc(item.value) + "</div>" +
          '<div class="kf-label">' + esc(item.label) + "</div>" +
          '<p class="kf-detail">' + esc(item.detail) + "</p>" +
          "</article>";
      }).join("");
    }
    var abs = $("#abstract-text");
    if (abs) abs.textContent = DATA.abstract || "";
  }

  function renderMethod() {
    var protocolEl = $("#protocol-strip");
    if (protocolEl && DATA.setup) {
      protocolEl.innerHTML = (DATA.setup.protocol || []).map(function (step) {
        return '<div class="protocol-tile"><span class="protocol-big">' + esc(step.big) +
          '</span><span class="protocol-small">' + esc(step.small) + "</span></div>";
      }).join("");
    }
  }

  var envTabState = "robots";

  function renderEnvViewer() {
    var tabsEl = $("#env-tabs");
    var panelEl = $("#env-panel");
    if (!tabsEl || !panelEl || !DATA.setup) return;
    var tabs = DATA.setup.envTabs || [];
    var active = tabs.filter(function (t) { return t.id === envTabState; })[0] || tabs[0];
    if (!active) return;

    tabsEl.innerHTML = tabs.map(function (t) {
      return '<button type="button" role="tab" data-env-tab="' + esc(t.id) + '" aria-selected="' +
        (t.id === active.id ? "true" : "false") + '">' + esc(t.label) + "</button>";
    }).join("");

    var gridClass = active.layout === "grid4" ? "grid4" : active.layout === "two-uneven" ? "two-uneven" : "two";
    var figuresHtml = (active.items || []).map(function (item) {
      var caption = item.caption || active.caption || "";
      return '<figure class="env-figure zoomable" tabindex="0" role="button" aria-label="Open ' + esc(item.label) + ' in full resolution" ' +
        'data-zoom-src="' + esc(item.src) + '" data-zoom-title="' + esc(item.label) + '" data-zoom-caption="' + esc(caption) + '">' +
        '<div class="media-frame"><img src="' + esc(item.src) + '" alt="' + esc(item.alt || item.label) + '" loading="lazy" /></div>' +
        '<div class="env-label"><span>' + esc(item.label) + '</span><span class="zoom-inline">Zoom</span></div>' +
        "</figure>";
    }).join("");

    panelEl.innerHTML = '<div class="env-grid ' + gridClass + '">' + figuresHtml + "</div>" +
      '<div class="env-caption"><b>' + esc(active.label) + ".</b> " + esc(active.caption) + "</div>";

    $$("[data-env-tab]", tabsEl).forEach(function (btn) {
      btn.addEventListener("click", function () {
        envTabState = btn.getAttribute("data-env-tab");
        renderEnvViewer();
      });
    });
  }

  /* ========================================================================
     Tables & inline SVG charts
     ======================================================================== */

  function roleClass(role) {
    if (role === "nav2") return "role-nav2";
    if (role === "alpamayo") return "role-alpamayo";
    if (role === "shield") return "role-shield";
    if (role === "benchmark") return "role-benchmark";
    return "role-nav2";
  }

  function approachCell(role, name) {
    return '<span class="approach-cell"><span class="role-dot ' + roleClass(role) + '"></span>' + esc(name) + "</span>";
  }

  function buildTable(columns, rowsHtml) {
    return "<table><thead><tr>" +
      columns.map(function (c) { return "<th>" + esc(c) + "</th>"; }).join("") +
      "</tr></thead><tbody>" + rowsHtml + "</tbody></table>";
  }

  function renderFactList(el, facts) {
    if (!el) return;
    el.innerHTML = (facts || []).map(function (f) {
      return "<li>" + esc(f) + "</li>";
    }).join("");
  }

  function keyedChartToGrouped(chart) {
    var rawSeries = chart.series || [];
    var series = rawSeries.map(function (s, i) {
      return { key: s.key != null ? String(s.key) : String(i), name: s.name, color: s.color };
    });
    var categories = (chart.categories || []).map(function (cat) {
      if (typeof cat === "string") {
        return {
          label: cat,
          sub: "",
          items: rawSeries.map(function (s, i) {
            var val = Array.isArray(s.values) ? s.values[i] : 0;
            var disp = Array.isArray(s.display) ? s.display[i] : fmtPct(val);
            return { name: s.name, color: s.color, value: val, display: disp };
          })
        };
      }
      return {
        label: cat.label || "",
        sub: cat.sub || "",
        items: series.map(function (s) {
          var val = 0;
          var disp = "";
          if (cat.values && typeof cat.values === "object" && !Array.isArray(cat.values)) {
            val = cat.values[s.key] != null ? cat.values[s.key] : 0;
          }
          if (cat.display && typeof cat.display === "object" && !Array.isArray(cat.display)) {
            disp = cat.display[s.key] != null ? cat.display[s.key] : fmtPct(val);
          } else {
            disp = fmtPct(val);
          }
          return { name: s.name, color: s.color, value: val, display: disp };
        })
      };
    });
    return { series: series, categories: categories };
  }

  function renderLegend(container, items) {
    if (!container) return;
    container.innerHTML = items.map(function (item) {
      var swatchClass = "legend-swatch";
      if (item.dashed) swatchClass += " dashed";
      else if (item.line) swatchClass += " line";
      var style = item.dashed ? "" : ' style="background:' + esc(item.color) + '"';
      return '<span class="legend-item"><span class="' + swatchClass + '"' + style + "></span>" + esc(item.name) + "</span>";
    }).join("");
  }

  function renderGroupedVertical(container, cfg) {
    if (!container) return;
    container.innerHTML = "";

    var W = 760;
    var H = cfg.height || 360;
    var M = { top: 44, right: 18, bottom: 68, left: 54 };
    var plotW = W - M.left - M.right;
    var plotH = H - M.top - M.bottom;
    var yMax = cfg.yMax || 100;
    var yStep = cfg.yStep || 20;
    var plotBottom = M.top + plotH;
    var yScale = function (v) {
      var clamped = Math.max(0, Math.min(Number(v), yMax));
      return M.top + plotH - (clamped / yMax) * plotH;
    };

    var svg = svgEl("svg", {
      viewBox: "0 0 " + W + " " + H,
      role: "img",
      "aria-label": cfg.ariaLabel || "Grouped bar chart"
    });
    svg.classList.add("svg-root");

    for (var v = 0; v <= yMax; v += yStep) {
      var y = yScale(v);
      svg.appendChild(svgEl("line", {
        x1: M.left, x2: W - M.right, y1: y, y2: y,
        class: v === 0 ? "svg-axis-line" : "svg-grid-line"
      }));
      svg.appendChild(svgEl("text", {
        x: M.left - 11, y: y + 4, "text-anchor": "end", class: "svg-axis-label"
      }, String(v)));
    }
    svg.appendChild(svgEl("text", { x: M.left, y: 18, class: "svg-axis-title" }, cfg.yLabel || "PERCENT (%)"));

    var cats = cfg.categories || [];
    var groupW = plotW / Math.max(cats.length, 1);

    cats.forEach(function (cat, ci) {
      var gx = M.left + ci * groupW;
      var center = gx + groupW / 2;
      var items = cat.items || [];
      var barGap = 9;
      var innerPad = Math.min(30, groupW * 0.14);
      var available = groupW - 2 * innerPad - Math.max(items.length - 1, 0) * barGap;
      var barW = Math.min(48, available / Math.max(items.length, 1));
      var totalW = items.length * barW + Math.max(items.length - 1, 0) * barGap;
      var startX = center - totalW / 2;

      var group = svgEl("g", { class: "bar-group" });
      var tooltipHtml = '<div class="tt-title">' + esc(cat.label) + (cat.sub ? " · " + esc(cat.sub) : "") + "</div>" +
        items.map(function (it) {
          return '<div class="tt-row">' + dotHtml(it.color) + "<span>" + esc(it.name) +
            '</span><span class="tt-val">' + esc(it.display) + "</span></div>";
        }).join("");

      items.forEach(function (it, ii) {
        var x = startX + ii * (barW + barGap);
        var barY = yScale(it.value);
        var barH = Math.max(plotBottom - barY, 1);
        var rect = svgEl("rect", {
          x: x, y: barY, width: barW, height: barH, rx: 4, fill: it.color, class: "bar-rect"
        });
        rect.appendChild(svgEl("title", {}, cat.label + ", " + it.name + ": " + it.display));
        group.appendChild(rect);

        var labelY = Math.max(M.top + 12, barY - 8);
        group.appendChild(svgEl("text", {
          x: x + barW / 2, y: labelY, "text-anchor": "middle", class: "svg-bar-value"
        }, it.display));
      });

      group.appendChild(svgEl("text", {
        x: center, y: plotBottom + 27, "text-anchor": "middle", class: "svg-cat-label"
      }, cat.label));
      if (cat.sub) {
        group.appendChild(svgEl("text", {
          x: center, y: plotBottom + 44, "text-anchor": "middle", class: "svg-cat-sub"
        }, cat.sub));
      }

      var hit = svgEl("rect", {
        x: gx, y: M.top, width: groupW, height: plotH, fill: "transparent", class: "svg-hit"
      });
      hit.addEventListener("pointermove", function (ev) { showTooltip(tooltipHtml, ev.clientX, ev.clientY); });
      hit.addEventListener("pointerleave", hideTooltip);
      group.appendChild(hit);
      svg.appendChild(group);
    });

    container.appendChild(svg);
  }

  function renderRQ11() {
    var d = DATA.overall;
    if (!d) return;
    var grouped = keyedChartToGrouped(d.chart);
    renderLegend($("#rq11-legend"), grouped.series.map(function (s) { return { name: s.name, color: s.color }; }));
    renderGroupedVertical($("#rq11-chart"), {
      categories: grouped.categories,
      yMax: 100,
      yStep: 20,
      yLabel: "PERCENT (%) · SPL × 100",
      ariaLabel: "Overall comparison of Nav2 and Alpamayo on PASS, ARR, COLL and SPL"
    });
    renderFactList($("#rq11-facts"), d.facts);

    var rows = d.rows.map(function (r) {
      return "<tr>" +
        "<td>" + approachCell(r.role, r.approach) + "</td>" +
        "<td>" + esc(r.runs) + "</td>" +
        "<td>" + esc(r.pass) + "</td>" +
        "<td>" + esc(r.arr) + "</td>" +
        "<td>" + esc(r.coll) + "</td>" +
        "<td>" + esc(r.falls) + "</td>" +
        "<td>" + fmt2(r.spl) + "</td>" +
        "<td>" + esc(r.err) + "</td>" +
        "<td>" + esc(r.timePace) + "</td>" +
        "<td>" + fmt2(r.jerk) + "</td>" +
        "<td>" + fmt2(r.osc) + "</td>" +
        "</tr>";
    }).join("");
    var wrap = $("#rq11-table-wrap");
    if (wrap) wrap.innerHTML = buildTable(d.columns, rows);
  }

  function renderRQ12() {
    var d = DATA.byRobot;
    if (!d) return;
    var grouped = keyedChartToGrouped(d.chart);
    renderLegend($("#rq12-legend"), grouped.series.map(function (s) { return { name: s.name, color: s.color }; }));
    renderGroupedVertical($("#rq12-chart"), {
      categories: grouped.categories,
      yMax: 100,
      yStep: 20,
      yLabel: "PERCENT (%)",
      ariaLabel: "PASS and collision rate by embodiment for Nav2 and Alpamayo"
    });
    renderFactList($("#rq12-facts"), d.facts);

    var rows = d.rows.map(function (r) {
      return "<tr>" +
        "<td>" + approachCell(r.role, r.approach) + "</td>" +
        "<td>" + esc(r.robot) + "</td>" +
        "<td>" + esc(r.pass) + "</td>" +
        "<td>" + esc(r.arr) + "</td>" +
        "<td>" + esc(r.coll) + "</td>" +
        "<td>" + esc(r.falls) + "</td>" +
        "<td>" + fmt2(r.spl) + "</td>" +
        "<td>" + esc(r.err) + "</td>" +
        "<td>" + esc(r.timePace) + "</td>" +
        "<td>" + fmt2(r.jerk) + "</td>" +
        "<td>" + fmt2(r.osc) + "</td>" +
        "</tr>";
    }).join("");
    var wrap = $("#rq12-table-wrap");
    if (wrap) wrap.innerHTML = buildTable(d.columns, rows);
  }

  function renderRQ13() {
    var d = DATA.bySimulator;
    if (!d) return;

    var passGrouped = keyedChartToGrouped(d.chartPass);
    renderLegend($("#rq13-pass-legend"), passGrouped.series.map(function (s) { return { name: s.name, color: s.color }; }));
    renderGroupedVertical($("#rq13-pass-chart"), {
      categories: passGrouped.categories,
      yMax: 100,
      yStep: 20,
      yLabel: "PASS (%)",
      ariaLabel: "PASS by simulator for Nav2 and Alpamayo"
    });

    var collGrouped = keyedChartToGrouped(d.chartColl);
    renderLegend($("#rq13-coll-legend"), collGrouped.series.map(function (s) { return { name: s.name, color: s.color }; }));
    renderGroupedVertical($("#rq13-coll-chart"), {
      categories: collGrouped.categories,
      yMax: 100,
      yStep: 20,
      yLabel: "COLL (%)",
      ariaLabel: "Collision rate by simulator for Nav2 and Alpamayo"
    });

    renderFactList($("#rq13-facts"), d.facts);

    var rows = d.rows.map(function (r) {
      return "<tr>" +
        "<td>" + approachCell(r.role, r.approach) + "</td>" +
        "<td>" + esc(r.simulator) + "</td>" +
        "<td>" + esc(r.pass) + "</td>" +
        "<td>" + esc(r.arr) + "</td>" +
        "<td>" + esc(r.coll) + "</td>" +
        "<td>" + esc(r.falls) + "</td>" +
        "<td>" + fmt2(r.spl) + "</td>" +
        "<td>" + esc(r.err) + "</td>" +
        "<td>" + esc(r.timePace) + "</td>" +
        "<td>" + fmt2(r.jerk) + "</td>" +
        "<td>" + fmt2(r.osc) + "</td>" +
        "</tr>";
    }).join("");
    var wrap = $("#rq13-table-wrap");
    if (wrap) wrap.innerHTML = buildTable(d.columns, rows);
  }

  function renderRQ2() {
    var d = DATA.shield;
    if (!d) return;
    if (d.chart) {
      var grouped = keyedChartToGrouped(d.chart);
      renderLegend($("#rq2-legend"), grouped.series.map(function (s) { return { name: s.name, color: s.color }; }));
      renderGroupedVertical($("#rq2-chart"), {
        categories: grouped.categories,
        yMax: 100,
        yStep: 20,
        yLabel: "PERCENT (%)",
        ariaLabel: "Effect of reactive LiDAR shield on Alpamayo PASS, ARR and COLL"
      });
    }

    var deltasEl = $("#rq2-deltas");
    if (deltasEl) {
      deltasEl.innerHTML = (d.deltas || []).map(function (delta) {
        return '<div class="delta-card ' + (delta.direction === "worse" ? "worse" : "") + '">' +
          '<div class="delta-metric">' + esc(delta.metric) + "</div>" +
          '<div class="delta-values">' + esc(delta.before) + " → " + esc(delta.after) + "</div>" +
          '<div class="delta-note">' + esc(delta.note) + "</div></div>";
      }).join("");
    }

    renderFactList($("#rq2-facts"), d.facts);

    var rows = d.rows.map(function (r) {
      return "<tr>" +
        "<td>" + approachCell(r.role, r.approach) + "</td>" +
        "<td>" + esc(r.runs) + "</td>" +
        "<td>" + esc(r.pass) + "</td>" +
        "<td>" + esc(r.arr) + "</td>" +
        "<td>" + esc(r.coll) + "</td>" +
        "<td>" + esc(r.falls) + "</td>" +
        "<td>" + fmt2(r.spl) + "</td>" +
        "<td>" + esc(r.err) + "</td>" +
        "<td>" + esc(r.stuck) + "</td>" +
        "<td>" + fmt2(r.contact) + "</td>" +
        "<td>" + fmt2(r.jerk) + "</td>" +
        "<td>" + fmt2(r.osc) + "</td>" +
        "</tr>";
    }).join("");
    var wrap = $("#rq2-table-wrap");
    if (wrap) wrap.innerHTML = buildTable(d.columns, rows);
  }

  function initRQTabs() {
    var tabsEl = $("#rq-tabs");
    if (!tabsEl) return;
    var buttons = $$("button[data-rq]", tabsEl);
    function activate(id) {
      buttons.forEach(function (btn) {
        var selected = btn.getAttribute("data-rq") === id;
        btn.setAttribute("aria-selected", selected ? "true" : "false");
      });
      $$("[data-rq-panel]").forEach(function (panel) {
        panel.hidden = panel.getAttribute("data-rq-panel") !== id;
      });
      hideTooltip();
    }
    buttons.forEach(function (btn) {
      btn.addEventListener("click", function () {
        var tabId = btn.getAttribute("data-rq");
        trackEvent("rq_tab_select", { tab_id: tabId });
        activate(tabId);
      });
    });
    activate("rq11");
  }

  /* ========================================================================
     RQ3 Cameras
     ======================================================================== */

  var cameraState = { activeId: "benchmark" };

  function renderCameraChart(container, presets, ref, activeId, onSelect) {
    if (!container) return;
    container.innerHTML = "";
    var W = 760;
    var H = 310;
    var left = 190;
    var right = 62;
    var top = 44;
    var rowH = 58;
    var plotW = W - left - right;
    var plotBottom = top + presets.length * rowH;
    var xScale = function (v) { return left + (Math.max(0, Math.min(Number(v), 100)) / 100) * plotW; };

    var svg = svgEl("svg", {
      viewBox: "0 0 " + W + " " + H,
      role: "img",
      "aria-label": "Zero-shot Alpamayo PASS rate by G1 camera preset compared with Nav2 G1 70 percent reference"
    });

    // Horizontal gridlines & ticks.
    [0, 20, 40, 60, 80, 100].forEach(function (tick) {
      var x = xScale(tick);
      svg.appendChild(svgEl("line", {
        x1: x, x2: x, y1: top - 6, y2: plotBottom,
        class: tick === 0 ? "svg-axis-line" : "svg-grid-line"
      }));
      svg.appendChild(svgEl("text", {
        x: x, y: plotBottom + 22, "text-anchor": "middle", class: "svg-radius-label"
      }, String(tick)));
    });

    // Nav2 reference line.
    var refX = xScale(ref.passPct);
    svg.appendChild(svgEl("line", {
      x1: refX, x2: refX, y1: top - 12, y2: plotBottom, class: "svg-ref-line"
    }));
    svg.appendChild(svgEl("text", {
      x: refX, y: 20, "text-anchor": "middle", class: "svg-ref-label"
    }, ref.label + " · " + fmtPct(ref.passPct)));

    presets.forEach(function (p, i) {
      var yCenter = top + i * rowH + rowH / 2;
      var isActive = p.id === activeId;
      var barColor = p.id === "benchmark" ? "#16894b" : "#d93829";
      var barX = xScale(p.passPct);
      var barW = Math.max(barX - left, 2);

      if (isActive) {
        svg.appendChild(svgEl("rect", {
          x: 2, y: top + i * rowH + 4, width: W - 4, height: rowH - 8,
          rx: 10, fill: "rgba(0, 113, 227, .07)"
        }));
      }

      svg.appendChild(svgEl("text", {
        x: 6, y: yCenter - 2, class: "svg-row-label"
      }, p.short));
      svg.appendChild(svgEl("text", {
        x: 6, y: yCenter + 14, class: "svg-row-sub"
      }, p.name));

      svg.appendChild(svgEl("rect", {
        x: left, y: yCenter - 11, width: barW, height: 22, rx: 6, fill: barColor,
        stroke: isActive ? "#1d1d1f" : "none", "stroke-width": isActive ? 1.5 : 0
      }));
      svg.appendChild(svgEl("text", {
        x: barX + 8, y: yCenter + 4, class: "svg-bar-value"
      }, fmtPct(p.passPct)));

      var tooltipHtml = '<div class="tt-title">' + esc(p.name) + "</div>" +
        '<div class="tt-row"><span>PASS</span><span class="tt-val">' + esc(p.pass) + "</span></div>" +
        '<div class="tt-row"><span>COLL</span><span class="tt-val">' + esc(p.coll) + "</span></div>" +
        '<div class="tt-row"><span>Arrival</span><span class="tt-val">' + esc(p.arr) + "</span></div>";

      var hit = svgEl("rect", {
        x: 0, y: top + i * rowH, width: W, height: rowH, fill: "transparent", class: "svg-hit"
      });
      hit.style.cursor = "pointer";
      hit.addEventListener("pointermove", function (ev) { showTooltip(tooltipHtml, ev.clientX, ev.clientY); });
      hit.addEventListener("pointerleave", hideTooltip);
      hit.addEventListener("click", function () { if (onSelect) onSelect(p.id); });
      svg.appendChild(hit);
    });

    container.appendChild(svg);
  }

  function renderCameraSpec(p) {
    var el = $("#camera-spec");
    if (!el || !p) return;
    el.innerHTML =
      '<span class="spec-kicker">' + esc(p.figureRef) + " · Active preset</span>" +
      '<h3 class="spec-title">' + esc(p.name) + "</h3>" +
      '<div class="spec-geo">' + esc(p.geometry) + "</div>" +
      '<div class="spec-grid">' +
        '<div><div class="spec-item-label">PASS</div><div class="spec-item-value">' + esc(p.pass) + "</div></div>" +
        '<div><div class="spec-item-label">COLL</div><div class="spec-item-value">' + esc(p.coll) + "</div></div>" +
        '<div><div class="spec-item-label">ARR</div><div class="spec-item-value">' + esc(p.arr) + "</div></div>" +
        '<div><div class="spec-item-label">SPL</div><div class="spec-item-value">' + fmt2(p.spl) + "</div></div>" +
        '<div><div class="spec-item-label">Falls</div><div class="spec-item-value">' + esc(p.falls) + "</div></div>" +
        '<div><div class="spec-item-label">Contact</div><div class="spec-item-value">' + fmt2(p.contact) + " s</div></div>" +
      "</div>" +
      '<p class="spec-note">' + esc(p.note) + "</p>";
  }

  function updateCameraTableHighlight(activeId) {
    $$("#camera-table-wrap tbody tr").forEach(function (tr) {
      tr.classList.toggle("row-active", tr.getAttribute("data-cam") === activeId);
    });
  }

  function renderCameras() {
    var d = DATA.cameras;
    if (!d) return;
    var presets = d.presets || [];
    var active = presets.filter(function (p) { return p.id === cameraState.activeId; })[0] || presets[0];
    cameraState.activeId = active.id;

    var cardsEl = $("#camera-cards");
    if (cardsEl) {
      cardsEl.innerHTML = presets.map(function (p) {
        var activeClass = p.id === active.id ? " active" : "";
        return '<button type="button" class="camera-card' + activeClass + '" data-cam="' + esc(p.id) + '" aria-pressed="' + (p.id === active.id ? "true" : "false") + '">' +
          '<div class="camera-thumb"><img src="' + esc(p.image) + '" alt="' + esc(p.figureRef + ", " + p.name + " mounting geometry") + '" loading="lazy" /></div>' +
          '<div class="camera-card-body">' +
            '<div class="camera-card-title">' + esc(p.short) + "</div>" +
            '<div class="camera-card-sub">' + esc(p.name) + "</div>" +
            '<div class="camera-card-pass' + (p.id === "benchmark" ? " bench" : "") + '">' + fmtPct(p.passPct) + " PASS</div>" +
            '<div class="camera-card-geo">' + esc(p.geometryShort) + "</div>" +
          "</div></button>";
      }).join("");
      cardsEl.addEventListener("click", function (ev) {
        var card = ev.target.closest("button[data-cam]");
        if (!card) return;
        selectCamera(card.getAttribute("data-cam"));
      });
    }

    var tableWrap = $("#camera-table-wrap");
    if (tableWrap) {
      var rows = presets.map(function (p) {
        return '<tr data-cam="' + esc(p.id) + '">' +
          '<td>' + approachCell(p.id === "benchmark" ? "benchmark" : "alpamayo", p.name) + "</td>" +
          "<td>" + esc(p.pass) + "</td>" +
          "<td>" + esc(p.arr) + "</td>" +
          "<td>" + esc(p.coll) + "</td>" +
          "<td>" + esc(p.falls) + "</td>" +
          "<td>" + fmt2(p.spl) + "</td>" +
          "<td>" + esc(p.err) + "</td>" +
          "<td>" + esc(p.stuck) + "</td>" +
          "<td>" + fmt2(p.contact) + "</td>" +
          "<td>" + fmt2(p.jerk) + "</td>" +
          "<td>" + fmt2(p.osc) + "</td>" +
          "</tr>";
      }).join("");
      tableWrap.innerHTML = buildTable(d.columns, rows);
    }

    var figCap = $("#camera-figcaption");
    if (figCap) {
      figCap.innerHTML = "<b>Fig. 4 · Camera mounting geometry.</b> " + esc(d.captionFig4);
    }

    function selectCamera(id) {
      var p = presets.filter(function (x) { return x.id === id; })[0];
      if (!p) return;
      cameraState.activeId = p.id;
      $$("#camera-cards .camera-card").forEach(function (card) {
        var isActive = card.getAttribute("data-cam") === p.id;
        card.classList.toggle("active", isActive);
        card.setAttribute("aria-pressed", isActive ? "true" : "false");
      });
      renderCameraChart($("#camera-chart"), presets, d.nav2Reference, p.id, selectCamera);
      renderCameraSpec(p);
      updateCameraTableHighlight(p.id);
    }

    renderCameraChart($("#camera-chart"), presets, d.nav2Reference, active.id, selectCamera);
    renderCameraSpec(active);
    updateCameraTableHighlight(active.id);
  }

  /* ========================================================================
     RQ4 Oracle explorer
     ======================================================================== */

  var oracleState = { metric: "PASS", radiusIndex: 6 };

  function renderOracleChart(container, metric, radiusIndex, onRadiusPick) {
    if (!container) return;
    container.innerHTML = "";
    var d = DATA.oracle;
    if (!d) return;
    var radii = d.radii;
    var approaches = d.approaches;

    var W = 760;
    var H = 340;
    var M = { top: 28, right: 104, bottom: 54, left: 54 };
    var plotW = W - M.left - M.right;
    var plotH = H - M.top - M.bottom;
    var plotBottom = M.top + plotH;
    var xScale = function (i) { return M.left + (i / Math.max(radii.length - 1, 1)) * plotW; };
    var yScale = function (v) { return M.top + plotH - (Math.max(0, Math.min(Number(v), 100)) / 100) * plotH; };

    var svg = svgEl("svg", {
      viewBox: "0 0 " + W + " " + H,
      role: "img",
      "aria-label": d.metricLabels[metric] + " versus arrival radius for Nav2, Alpamayo and Alpamayo with shield"
    });

    for (var tick = 0; tick <= 100; tick += 20) {
      var y = yScale(tick);
      svg.appendChild(svgEl("line", {
        x1: M.left, x2: W - M.right, y1: y, y2: y,
        class: tick === 0 ? "svg-axis-line" : "svg-grid-line"
      }));
      svg.appendChild(svgEl("text", {
        x: M.left - 11, y: y + 4, "text-anchor": "end", class: "svg-axis-label"
      }, String(tick)));
    }
    svg.appendChild(svgEl("text", { x: M.left, y: 14, class: "svg-axis-title" }, "PERCENT (%)"));
    svg.appendChild(svgEl("text", {
      x: M.left + plotW / 2, y: H - 8, "text-anchor": "middle", class: "svg-radius-label"
    }, "Arrival radius R (m)"));

    radii.forEach(function (r, i) {
      var x = xScale(i);
      svg.appendChild(svgEl("text", {
        x: x, y: plotBottom + 23, "text-anchor": "middle", class: "svg-radius-label"
      }, r.toFixed(1)));
    });

    // Active radius vertical guide.
    var activeX = xScale(radiusIndex);
    svg.appendChild(svgEl("line", {
      x1: activeX, x2: activeX, y1: M.top, y2: plotBottom, class: "svg-active-radius"
    }));

    // Lines and points.
    approaches.forEach(function (a) {
      var vals = d.data[a.key][metric];
      var pts = vals.map(function (v, i) { return [xScale(i), yScale(v)]; });
      var pathD = pts.map(function (pt, i) { return (i === 0 ? "M" : "L") + pt[0].toFixed(2) + " " + pt[1].toFixed(2); }).join(" ");
      svg.appendChild(svgEl("path", {
        d: pathD, stroke: a.color, class: "svg-line"
      }));
      pts.forEach(function (pt, i) {
        var isActive = i === radiusIndex;
        svg.appendChild(svgEl("circle", {
          cx: pt[0], cy: pt[1], r: isActive ? 5 : 3.4, fill: a.color, class: "svg-point"
        }));
      });
    });

    // Endpoint labels with simple collision avoidance.
    var labels = approaches.map(function (a) {
      var vals = d.data[a.key][metric];
      return { a: a, value: vals[vals.length - 1], y: yScale(vals[vals.length - 1]) };
    }).sort(function (p, q) { return p.y - q.y; });
    for (var li = 1; li < labels.length; li++) {
      if (labels[li].y - labels[li - 1].y < 14) {
        labels[li].y = labels[li - 1].y + 14;
      }
    }
    labels.forEach(function (lab) {
      var ly = Math.min(Math.max(lab.y + 4, M.top + 10), plotBottom - 2);
      svg.appendChild(svgEl("text", {
        x: W - M.right + 10, y: ly, fill: lab.a.color, class: "svg-end-label"
      }, fmtPct(lab.value)));
    });

    // Hover/click hit columns per radius.
    var colW = plotW / Math.max(radii.length - 1, 1);
    radii.forEach(function (r, i) {
      var x = xScale(i);
      var tooltipHtml = '<div class="tt-title">R = ' + r.toFixed(1) + " m · " + esc(metric) + "</div>" +
        approaches.map(function (a) {
          return '<div class="tt-row">' + dotHtml(a.color) + "<span>" + esc(a.name) +
            '</span><span class="tt-val">' + fmtPct(d.data[a.key][metric][i]) + "</span></div>";
        }).join("");
      var hit = svgEl("rect", {
        x: Math.max(M.left, x - colW / 2), y: M.top, width: colW, height: plotH, fill: "transparent", class: "svg-hit"
      });
      hit.style.cursor = "pointer";
      hit.addEventListener("pointermove", function (ev) { showTooltip(tooltipHtml, ev.clientX, ev.clientY); });
      hit.addEventListener("pointerleave", hideTooltip);
      hit.addEventListener("click", function () { if (onRadiusPick) onRadiusPick(i); });
      svg.appendChild(hit);
    });

    container.appendChild(svg);
  }

  function renderOracleReadout() {
    var d = DATA.oracle;
    var el = $("#oracle-readout");
    if (!d || !el) return;
    var idx = oracleState.radiusIndex;
    var metric = oracleState.metric;
    var radius = d.radii[idx];
    el.innerHTML = d.approaches.map(function (a) {
      var series = d.data[a.key][metric];
      var value = series[idx];
      var base = series[0];
      var delta = value - base;
      var deltaText = idx === 0
        ? "At strict 0.6 m radius"
        : (delta >= 0 ? "+" : "") + delta.toFixed(1) + " pp vs. 0.6 m";
      return '<div class="readout-card">' +
        '<div class="readout-name"><span class="readout-dot" style="background:' + esc(a.color) + '"></span>' + esc(a.name) + " · " + esc(metric) + " at " + radius.toFixed(1) + " m</div>" +
        '<div class="readout-val">' + fmtPct(value) + "</div>" +
        '<div class="readout-delta">' + esc(deltaText) + "</div></div>";
    }).join("");
  }

  function updateOracleTableHighlight() {
    $$("#oracle-table-wrap tbody tr").forEach(function (tr) {
      tr.classList.toggle("row-active", Number(tr.getAttribute("data-radius-index")) === oracleState.radiusIndex);
    });
  }

  function renderOracle() {
    var d = DATA.oracle;
    if (!d) return;
    var metricsEl = $("#oracle-metrics");
    if (metricsEl) {
      metricsEl.innerHTML = d.metrics.map(function (m) {
        return '<button type="button" role="tab" data-metric="' + esc(m) + '" aria-selected="' + (m === oracleState.metric ? "true" : "false") + '">' + esc(m) + "</button>";
      }).join("");
    }
    renderLegend($("#oracle-legend"), d.approaches.map(function (a) { return { name: a.name, color: a.color, line: true }; }));
    renderFactList($("#oracle-facts"), d.facts);

    var tableWrap = $("#oracle-table-wrap");
    if (tableWrap) {
      var groupClass = function (key) {
        var k = String(key || "").toLowerCase();
        if (k.indexOf("shield") !== -1) return "shield";
        if (k.indexOf("nav2") !== -1) return "nav2";
        return "alpamayo";
      };
      var headTop = '<tr class="oracle-head-top"><th rowspan="2" class="oracle-radius-head">Radius R</th>' +
        d.approaches.map(function (a, aIdx) {
          var cls = "oracle-group-head oracle-group-" + groupClass(a.key) +
            (aIdx > 0 ? " oracle-group-divider" : "");
          return '<th colspan="3" class="' + cls + '">' + esc(a.name) +
            ' <span class="oracle-runs">(120 runs)</span></th>';
        }).join("") + "</tr>";
      var headSub = '<tr class="oracle-head-sub">' +
        d.approaches.map(function (a, aIdx) {
          return d.metrics.map(function (m, mIdx) {
            var cls = [];
            if (mIdx === 0 && aIdx > 0) cls.push("oracle-group-divider");
            var clsAttr = cls.length ? ' class="' + cls.join(" ") + '"' : "";
            return "<th" + clsAttr + ">" + esc(m) + " %</th>";
          }).join("");
        }).join("") + "</tr>";
      var rows = d.radii.map(function (r, i) {
        var cells = '<td class="oracle-radius-cell">' + r.toFixed(1) + " m" +
          (i === 0 ? ' <span class="oracle-primary-note">(primary)</span>' : "") + "</td>";
        d.approaches.forEach(function (a, aIdx) {
          d.metrics.forEach(function (m, mIdx) {
            var cls = "oracle-val";
            if (mIdx === 0 && aIdx > 0) cls += " oracle-group-divider";
            cells += '<td class="' + cls + '">' + fmtPct(d.data[a.key][m][i]) + "</td>";
          });
        });
        return '<tr data-radius-index="' + i + '"' + (i === 0 ? ' class="row-primary"' : "") + ">" + cells + "</tr>";
      }).join("");
      tableWrap.innerHTML = '<table class="oracle-table"><thead>' + headTop + headSub +
        "</thead><tbody>" + rows + "</tbody></table>";
    }

    var slider = $("#oracle-radius");
    var label = $("#oracle-radius-label");
    function syncOracle() {
      var radius = d.radii[oracleState.radiusIndex];
      if (slider) slider.value = String(oracleState.radiusIndex);
      if (label) label.textContent = radius.toFixed(1) + " m";
      $$("#oracle-metrics button").forEach(function (btn) {
        btn.setAttribute("aria-selected", btn.getAttribute("data-metric") === oracleState.metric ? "true" : "false");
      });
      renderOracleChart($("#oracle-chart"), oracleState.metric, oracleState.radiusIndex, function (idx) {
        oracleState.radiusIndex = idx;
        syncOracle();
      });
      renderOracleReadout();
      updateOracleTableHighlight();
    }

    if (metricsEl) {
      metricsEl.addEventListener("click", function (ev) {
        var btn = ev.target.closest("button[data-metric]");
        if (!btn) return;
        oracleState.metric = btn.getAttribute("data-metric");
        syncOracle();
      });
    }
    if (slider) {
      slider.addEventListener("input", function () {
        oracleState.radiusIndex = Number(slider.value);
        syncOracle();
      });
    }
    syncOracle();
  }

  /* ========================================================================
     Scenario gallery S0–S4
     ======================================================================== */

  var scenarioState = { building: "uni_mainfloor", scenarioId: "S1" };

  function scenarioDiagram(scenarioId) {
    var defs = '<defs><marker id="sd-arrow" viewBox="0 0 10 10" refX="8.5" refY="5" markerWidth="6.5" markerHeight="6.5" orient="auto-start-reverse">' +
      '<path d="M0 0 L10 5 L0 10 z" class="sd-arrow-head"/></marker></defs>';
    var startDot = '<circle cx="24" cy="60" r="3.6" class="sd-start"/>';
    var body = "";
    var label = "";
    if (scenarioId === "S0") {
      body = '<path d="M 24 60 L 270 60" class="sd-path" marker-end="url(#sd-arrow)"/>';
      label = '<text x="150" y="16" text-anchor="middle" class="sd-caption">No added obstacles</text>';
    } else if (scenarioId === "S1") {
      body = '<rect x="132" y="24" width="46" height="16" rx="3" class="sd-obstacle" transform="rotate(18 155 32)"/>' +
        '<path d="M 24 60 C 76 60, 94 75, 132 75 C 170 75, 188 60, 224 60 L 270 60" class="sd-path" marker-end="url(#sd-arrow)"/>';
      label = '<text x="155" y="16" text-anchor="middle" class="sd-caption">Rotated seat</text>';
    } else if (scenarioId === "S2") {
      body = '<rect x="96" y="25" width="24" height="28" rx="3" class="sd-obstacle"/>' +
        '<rect x="174" y="67" width="24" height="28" rx="3" class="sd-obstacle"/>' +
        '<text x="108" y="43" text-anchor="middle" class="sd-obstacle-letter">A</text>' +
        '<text x="186" y="85" text-anchor="middle" class="sd-obstacle-letter">B</text>' +
        '<path d="M 24 60 C 56 60, 62 78, 96 78 C 130 78, 140 42, 174 42 C 208 42, 218 60, 270 60" class="sd-path" marker-end="url(#sd-arrow)"/>';
      label = '<text x="108" y="16" text-anchor="middle" class="sd-caption">Obstacle A</text>' +
        '<text x="186" y="112" text-anchor="middle" class="sd-caption">Obstacle B</text>';
    } else if (scenarioId === "S3") {
      body = '<rect x="136" y="48" width="32" height="12" rx="3" class="sd-obstacle sd-obstacle-low"/>' +
        '<path d="M 24 60 C 68 60, 98 74, 152 74 C 206 74, 230 60, 270 60" class="sd-path" marker-end="url(#sd-arrow)"/>';
      label = '<text x="152" y="16" text-anchor="middle" class="sd-caption">Low / slim obstacle</text>';
    } else {
      body = '<rect x="132" y="40" width="23" height="23" rx="3" class="sd-obstacle"/>' +
        '<rect x="155" y="46" width="23" height="23" rx="3" class="sd-obstacle"/>' +
        '<text x="143" y="56" text-anchor="middle" class="sd-obstacle-letter">A</text>' +
        '<text x="166" y="62" text-anchor="middle" class="sd-obstacle-letter">B</text>' +
        '<path d="M 24 60 C 58 60, 74 81, 112 81 C 150 81, 182 81, 206 73 C 226 66, 244 60, 270 60" class="sd-path" marker-end="url(#sd-arrow)"/>';
      label = '<text x="155" y="16" text-anchor="middle" class="sd-caption">Two obstacles, wider detour</text>';
    }
    var aria = {
      S0: "Corridor diagram for S0 Clean: a straight baseline path with no added obstacles.",
      S1: "Corridor diagram for S1 Rotated seating: one angled obstacle protrudes from one side and the path curves around it.",
      S2: "Corridor diagram for S2 Chicane: Obstacle A protrudes from the left wall and Obstacle B protrudes from the right wall further ahead; a dashed blue S-curve path weaves around both.",
      S3: "Corridor diagram for S3 Low/slim profile: one low or slim obstacle sits near the route and the path makes a modest detour.",
      S4: "Corridor diagram for S4 Partial blockage: two obstacles cluster near the centerline and the path makes a wider detour around them."
    };
    return '<svg class="scenario-diagram" viewBox="0 0 300 120" role="img" aria-label="' +
      esc(aria[scenarioId] || aria.S0) + '">' + defs +
      '<rect x="18" y="26" width="264" height="68" rx="6" class="sd-floor"/>' +
      '<line x1="14" y1="26" x2="286" y2="26" class="sd-wall"/>' +
      '<line x1="14" y1="94" x2="286" y2="94" class="sd-wall"/>' +
      '<line x1="28" y1="60" x2="268" y2="60" class="sd-centerline"/>' +
      startDot + body + label + "</svg>";
  }

  function renderScenarioStage() {
    var d = DATA.scenarios || [];
    var envs = DATA.environments || {};
    var stage = $("#scenario-stage");
    if (!stage) return;
    var scenario = d.filter(function (s) { return s.id === scenarioState.scenarioId; })[0] || d[0];
    var env = envs[scenarioState.building] || {};
    var imgs = scenario.images[scenarioState.building] || {};

    var geometryCard = '<article class="scenario-geometry">' +
      '<div class="scenario-geometry-copy">' +
        '<div class="scenario-card-kicker">Scenario geometry · ' + esc(env.label || "") + "</div>" +
        '<h3 class="scenario-geometry-title">' + esc(scenario.id) + " · " + esc(scenario.name) + "</h3>" +
        '<p class="scenario-geometry-text">' + esc(scenario.configuration) + "</p>" +
        '<p class="scenario-diagram-note">' + esc(scenario.diagramNote || "") + "</p>" +
      "</div>" +
      '<div class="scenario-diagram-wrap">' + scenarioDiagram(scenario.id) + "</div>" +
    "</article>";

    var topdownCaption = imgs.topdownCaption || scenario.configuration;
    var topdownCard = '<article class="scenario-card zoomable" tabindex="0" role="button" ' +
      'aria-label="Open top-down map for ' + esc(scenario.id + " " + scenario.name) + ' in ' + esc(env.label) + '" ' +
      'data-zoom-src="' + esc(imgs.topdown) + '" ' +
      'data-zoom-title="' + esc(scenario.id + " · " + scenario.name + ", top-down map (" + env.label + ")") + '" ' +
      'data-zoom-caption="' + esc(topdownCaption) + '">' +
      '<div class="scenario-media"><img src="' + esc(imgs.topdown) + '" alt="' + esc("Top-down map for " + scenario.id + " " + scenario.name + " in " + env.label) + '" loading="lazy" /></div>' +
      '<div class="scenario-card-body">' +
        '<div class="scenario-card-kicker">Top-down route map · ' + esc(env.label) + "</div>" +
        '<h3 class="scenario-card-title">' + esc(scenario.id) + " · " + esc(scenario.name) + "</h3>" +
        '<p class="scenario-card-text">' + esc(topdownCaption) + "</p>" +
      "</div></article>";

    var assetCard;
    if (imgs.asset) {
      var assetCaption = imgs.assetCaption || ((env.short || env.label) + ": obstacle placement in " + env.label + ".");
      assetCard = '<article class="scenario-card zoomable" tabindex="0" role="button" ' +
        'aria-label="Open 3D obstacle asset for ' + esc(scenario.id + " " + scenario.name) + ' in ' + esc(env.label) + '" ' +
        'data-zoom-src="' + esc(imgs.asset) + '" ' +
        'data-zoom-title="' + esc(scenario.id + " · " + scenario.name + ", 3D obstacle asset (" + env.label + ")") + '" ' +
        'data-zoom-caption="' + esc(assetCaption) + '">' +
        '<div class="scenario-media scenario-asset"><img src="' + esc(imgs.asset) + '" alt="' + esc("3D obstacle asset for " + scenario.id + " " + scenario.name + " in " + env.label) + '" loading="lazy" /></div>' +
        '<div class="scenario-card-body">' +
          '<div class="scenario-card-kicker">3D obstacle asset · ' + esc(env.label) + "</div>" +
          '<h3 class="scenario-card-title">' + esc(scenario.id) + " · " + esc(scenario.name) + "</h3>" +
          '<p class="scenario-card-text">' + esc(assetCaption) + "</p>" +
        "</div></article>";
    } else {
      assetCard = '<article class="scenario-card">' +
        '<div class="scenario-media"><div class="scenario-placeholder">' +
          '<strong>No added movable obstacle</strong>' +
          "<span>" + esc(scenario.configuration) + "</span>" +
        "</div></div>" +
        '<div class="scenario-card-body">' +
          '<div class="scenario-card-kicker">3D obstacle asset · ' + esc(env.label) + "</div>" +
          '<h3 class="scenario-card-title">S0 · Clean baseline</h3>' +
          '<p class="scenario-card-text">' + esc(imgs.assetCaption || scenario.configuration) + "</p>" +
        "</div></article>";
    }

    stage.innerHTML = geometryCard + topdownCard + assetCard;
  }

  function renderScenarios() {
    var d = DATA.scenarios || [];
    var envs = DATA.environments || {};
    var buildingToggle = $("#building-toggle");
    var pills = $("#scenario-pills");
    var routesGrid = $("#routes-grid");

    if (buildingToggle) {
      buildingToggle.innerHTML = Object.keys(envs).map(function (id) {
        return '<button type="button" role="tab" data-building="' + esc(id) + '" aria-selected="' + (id === scenarioState.building ? "true" : "false") + '">' + esc(envs[id].label) + "</button>";
      }).join("");
      buildingToggle.addEventListener("click", function (ev) {
        var btn = ev.target.closest("button[data-building]");
        if (!btn) return;
        scenarioState.building = btn.getAttribute("data-building");
        $$("#building-toggle button").forEach(function (b) {
          b.setAttribute("aria-selected", b.getAttribute("data-building") === scenarioState.building ? "true" : "false");
        });
        renderScenarioStage();
      });
    }

    if (pills) {
      pills.innerHTML = d.map(function (scenario) {
        return '<button type="button" role="tab" data-scenario="' + esc(scenario.id) + '" aria-selected="' + (scenario.id === scenarioState.scenarioId ? "true" : "false") + '">' + esc(scenario.id) + " · " + esc(scenario.name) + "</button>";
      }).join("");
      pills.addEventListener("click", function (ev) {
        var btn = ev.target.closest("button[data-scenario]");
        if (!btn) return;
        scenarioState.scenarioId = btn.getAttribute("data-scenario");
        $$("#scenario-pills button").forEach(function (b) {
          b.setAttribute("aria-selected", b.getAttribute("data-scenario") === scenarioState.scenarioId ? "true" : "false");
        });
        renderScenarioStage();
      });
    }

    if (routesGrid) {
      routesGrid.innerHTML = (DATA.routes || []).map(function (r) {
        return '<div class="route-card">' +
          '<div class="route-id">' + esc(r.id) + " · " + esc(r.env) + "</div>" +
          '<div class="route-path">' + esc(r.start) + " → " + esc(r.goal) + "</div>" +
          '<div class="route-meta">' + Number(r.length_m).toFixed(1) + " m</div>" +
          "</div>";
      }).join("");
    }

    renderScenarioStage();
  }

  /* ========================================================================
     Replication
     ======================================================================== */

  function renderReplication() {
    var d = DATA.replication;
    if (!d) return;
    var grid = $("#replication-steps");
    if (grid) {
      grid.innerHTML = d.steps.map(function (step) {
        return '<article class="rep-card">' +
          '<div class="rep-num">' + esc(step.number) + "</div>" +
          '<h3 class="rep-title">' + esc(step.title) + "</h3>" +
          '<p class="rep-desc">' + esc(step.description) + "</p>" +
          '<div class="cmd-wrap"><pre class="cmd"><code>' + esc(step.command) + "</code></pre>" +
          '<button class="copy-icon" type="button" aria-label="Copy command" title="Copy command">' + ICON_COPY + "</button></div>" +
          "</article>";
      }).join("");
      $$(".copy-icon", grid).forEach(function (btn, idx) {
        var original = btn.innerHTML;
        btn.addEventListener("click", function () {
          var cmd = d.steps[idx] ? d.steps[idx].command : "";
          copyText(cmd).then(function () {
            flashButton(btn, ICON_CHECK, original, 1500);
          });
        });
      });
    }
    var facts = $("#replication-facts");
    if (facts) {
      facts.innerHTML = (d.facts || []).map(function (f) { return "<li>" + esc(f) + "</li>"; }).join("");
    }
    var artifactsWrap = $("#artifact-cards");
    if (artifactsWrap && Array.isArray(d.artifacts)) {
      var links = CONFIG.links || {};
      var codeBase = String(links.code || d.repo || "").replace(/\/$/, "");
      var zenodoHref = links.zenodoUrl || (codeBase ? codeBase + "/blob/main/data/ZENODO_ARCHIVE.md" : "#replicate");
      var zenodoPublished = Boolean(links.zenodoUrl);
      artifactsWrap.innerHTML = d.artifacts.map(function (card) {
        var href = card.id === "zenodo" ? zenodoHref : (card.href || "");
        var label = card.id === "zenodo"
          ? (zenodoPublished ? (card.linkLabel || "Open Zenodo archive") : (card.linkLabelFallback || card.linkLabel || "Archive notes"))
          : (card.linkLabel || "Learn more");
        var bullets = (card.bullets || []).map(function (b) { return "<li>" + esc(b) + "</li>"; }).join("");
        var desc = card.body ? '<p class="artifact-desc">' + esc(card.body) + "</p>" : "";
        var link = href
          ? '<a class="btn btn-outline btn-sm artifact-link" href="' + esc(href) + '" target="_blank" rel="noopener">' + esc(label) + "</a>"
          : "";
        return '<article class="artifact-card" id="artifact-' + esc(card.id || "") + '">' +
          '<div class="artifact-head"><p class="artifact-eyebrow">' + esc(card.eyebrow || "") + "</p>" +
          '<span class="artifact-stat">' + esc(card.stat || "") + "</span></div>" +
          '<h3 class="artifact-title">' + esc(card.title || "") + "</h3>" + desc +
          (bullets ? '<ul class="artifact-list">' + bullets + "</ul>" : "") +
          '<div class="artifact-foot">' + link + "</div></article>";
      }).join("");
    }
  }

  /* ========================================================================
     Lightbox
     ======================================================================== */

  var lastFocused = null;

  function openLightbox(src, title, caption, alt) {
    var box = $("#lightbox");
    if (!box) return;
    lastFocused = document.activeElement;
    var img = $("#lightbox-img");
    if (img) {
      img.setAttribute("src", src || "");
      img.setAttribute("alt", alt || title || "");
    }
    var titleEl = $("#lightbox-title");
    if (titleEl) titleEl.textContent = title || "";
    var capEl = $("#lightbox-caption");
    if (capEl) capEl.textContent = caption || "";
    box.hidden = false;
    hideTooltip();
    var closeBtn = $("#lightbox-close");
    if (closeBtn) closeBtn.focus();
  }

  function closeLightbox() {
    var box = $("#lightbox");
    if (!box || box.hidden) return;
    box.hidden = true;
    var img = $("#lightbox-img");
    if (img) img.setAttribute("src", "");
    if (lastFocused && typeof lastFocused.focus === "function") {
      lastFocused.focus();
    }
    lastFocused = null;
  }

  function openFromZoomable(el) {
    if (!el) return;
    var img = el.querySelector("img");
    var src = el.getAttribute("data-zoom-src") || (img && img.getAttribute("src")) || "";
    var title = el.getAttribute("data-zoom-title") || (img && img.getAttribute("alt")) || "Figure";
    var caption = el.getAttribute("data-zoom-caption") || "";
    var alt = (img && img.getAttribute("alt")) || title;
    if (src) openLightbox(src, title, caption, alt);
  }

  function initLightbox() {
    document.addEventListener("click", function (ev) {
      if (ev.target.closest("[data-lightbox-close]") || ev.target.closest("#lightbox-close")) {
        closeLightbox();
        return;
      }
      var zoomable = ev.target.closest(".zoomable");
      if (zoomable) {
        ev.preventDefault();
        openFromZoomable(zoomable);
      }
    });
    document.addEventListener("keydown", function (ev) {
      var box = $("#lightbox");
      if (ev.key === "Escape" && box && !box.hidden) {
        closeLightbox();
        return;
      }
      if ((ev.key === "Enter" || ev.key === " ") && document.activeElement && document.activeElement.classList &&
          document.activeElement.classList.contains("zoomable")) {
        ev.preventDefault();
        openFromZoomable(document.activeElement);
      }
    });
  }

  /* ========================================================================
     Navigation & video initialization
     ======================================================================== */

  function initNavigation() {
    var nav = $("#site-nav");
    var toggle = $("#nav-toggle");
    if (toggle && nav) {
      toggle.addEventListener("click", function () {
        var open = nav.classList.toggle("open");
        toggle.setAttribute("aria-expanded", open ? "true" : "false");
      });
      $$(".nav-links a", nav).forEach(function (a) {
        a.addEventListener("click", function () {
          nav.classList.remove("open");
          toggle.setAttribute("aria-expanded", "false");
        });
      });
    }

    var sectionIds = ["showcase", "overview", "method", "results", "cameras", "oracle", "scenarios", "replicate", "cite"];
    var links = $$("[data-spy-link]");
    function mapSpy(id) {
      return id === "oracle" ? "cameras" : id;
    }
    function onScroll() {
      var current = "";
      sectionIds.forEach(function (id) {
        var section = document.getElementById(id);
        if (!section) return;
        var rect = section.getBoundingClientRect();
        if (rect.top <= 140) current = id;
      });
      var mapped = mapSpy(current);
      links.forEach(function (a) {
        if (a.getAttribute("data-spy-link") === mapped) a.setAttribute("aria-current", "true");
        else a.removeAttribute("aria-current");
      });
    }
    window.addEventListener("scroll", onScroll, { passive: true });
    window.addEventListener("resize", onScroll);
    onScroll();
  }

  function initVideos() {
    var reduced = !!(window.matchMedia && window.matchMedia("(prefers-reduced-motion: reduce)").matches);
    var hero = $("#hero-video");
    var heroToggle = $("#hero-toggle");
    var showcase = $("#showcase-video");

    function toggleHeroPlayback() {
      if (!hero) return;
      if (hero.paused) {
        heroState.userPaused = false;
        safePlay(hero);
      } else {
        heroState.userPaused = true;
        hero.pause();
      }
    }

    if (hero) {
      hero.muted = true;
      hero.defaultMuted = true;
      hero.setAttribute("muted", "");
      hero.playsInline = true;
      hero.setAttribute("playsinline", "");

      function retryHero() {
        if (!reduced && !heroState.userPaused && hero.paused) safePlay(hero);
      }
      hero.addEventListener("loadeddata", retryHero);
      hero.addEventListener("canplay", retryHero);
      hero.addEventListener("play", function () { setVideoToggle(heroToggle, true); });
      hero.addEventListener("playing", function () { setVideoToggle(heroToggle, true); });
      hero.addEventListener("pause", function () { setVideoToggle(heroToggle, false); });
      hero.addEventListener("click", toggleHeroPlayback);
      if (heroToggle) heroToggle.addEventListener("click", toggleHeroPlayback);

      if (reduced) {
        hero.pause();
        setVideoToggle(heroToggle, false);
      } else {
        safePlay(hero);
      }
    }

    if (showcase) {
      showcase.muted = true;
      showcase.defaultMuted = true;
      showcase.setAttribute("muted", "");
      showcase.playsInline = true;
      showcase.setAttribute("playsinline", "");

      function retryShowcase() {
        if (!reduced && !showcaseState.userPaused && showcase.paused) safePlay(showcase);
      }
      showcase.addEventListener("loadeddata", retryShowcase);
      showcase.addEventListener("canplay", retryShowcase);

      if (reduced) {
        showcaseState.userPaused = true;
        showcase.pause();
        setShowcaseToggle(false);
      } else if ("IntersectionObserver" in window) {
        var observer = new IntersectionObserver(function (entries) {
          entries.forEach(function (entry) {
            if (entry.isIntersecting) {
              if (!showcaseState.userPaused) safePlay(showcase);
            } else {
              showcase.pause();
            }
          });
        }, { rootMargin: "160px 0px" });
        observer.observe(showcase);
      } else {
        safePlay(showcase);
      }
    }
  }

  /* ========================================================================
     Init
     ======================================================================== */

  function init() {
    renderConfig();
    renderAuthors();
    renderHeroActions();
    renderCitation();
    renderKpiStrip();
    renderShowcase();
    renderOverview();
    renderMethod();
    renderEnvViewer();
    renderRQ11();
    renderRQ12();
    renderRQ13();
    renderRQ2();
    initRQTabs();
    renderCameras();
    renderOracle();
    renderScenarios();
    renderReplication();
    initLightbox();
    initNavigation();
    initVideos();
  }

  if (document.readyState === "loading") {
    document.addEventListener("DOMContentLoaded", init);
  } else {
    init();
  }
})();
