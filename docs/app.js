/* ==========================================================================
   Nav2 vs. Alpamayo — Application layer
   Zero external dependencies. Renders config-driven metadata, tables,
   publication-grade inline SVG charts and interactive galleries.
   ========================================================================== */

(function () {
  "use strict";

  const CONFIG = window.SITE_CONFIG || {};
  const DATA = window.PAPER_DATA || {};
  const SVGNS = "http://www.w3.org/2000/svg";

  const $ = (sel, root) => (root || document).querySelector(sel);
  const $$ = (sel, root) => Array.from((root || document).querySelectorAll(sel));

  function esc(value) {
    return String(value == null ? "" : value).replace(/[&<>"']/g, (ch) => ({
      "&": "&amp;",
      "<": "&lt;",
      ">": "&gt;",
      '"': "&quot;",
      "'": "&#39;"
    }[ch]));
  }

  function svgEl(tag, attrs, text) {
    const node = document.createElementNS(SVGNS, tag);
    if (attrs) {
      Object.keys(attrs).forEach((key) => {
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
    return (Math.round(v * 10) / 10).toFixed(1) + "%";
  }

  function dot(color) {
    return '<span class="tt-dot" style="background:' + esc(color) + '"></span>';
  }

  /* ==========================================================================
     Tooltip helpers
     ========================================================================== */

  const tooltipEl = $("#chart-tooltip");

  function showTooltip(html, clientX, clientY) {
    if (!tooltipEl) return;
    tooltipEl.innerHTML = html;
    tooltipEl.classList.add("visible");
    const rect = tooltipEl.getBoundingClientRect();
    let x = clientX;
    const half = rect.width / 2 + 10;
    x = Math.min(Math.max(x, half), window.innerWidth - half);
    let y = clientY - 14;
    let transform = "translate(-50%, -100%)";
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

  /* ==========================================================================
     Copy helpers
     ========================================================================== */

  function fallbackCopy(text) {
    try {
      const ta = document.createElement("textarea");
      ta.value = text;
      ta.setAttribute("readonly", "");
      ta.style.position = "fixed";
      ta.style.top = "-1000px";
      ta.style.left = "-1000px";
      document.body.appendChild(ta);
      ta.select();
      const ok = document.execCommand("copy");
      document.body.removeChild(ta);
      return ok;
    } catch (err) {
      return false;
    }
  }

  function copyText(text) {
    if (navigator.clipboard && window.isSecureContext) {
      return navigator.clipboard.writeText(text).catch(() => fallbackCopy(text));
    }
    return Promise.resolve(fallbackCopy(text));
  }

  const ICON_COPY =
    '<svg viewBox="0 0 20 20" width="14" height="14" fill="none" stroke="currentColor" stroke-width="1.8" aria-hidden="true"><rect x="7" y="7" width="10" height="10" rx="2"/><path d="M13 7V5a2 2 0 0 0-2-2H5a2 2 0 0 0-2 2v6a2 2 0 0 0 2 2h2"/></svg>';
  const ICON_CHECK =
    '<svg viewBox="0 0 20 20" width="14" height="14" fill="none" stroke="currentColor" stroke-width="2.2" aria-hidden="true"><path d="M4 10.5l4 4 8-9" stroke-linecap="round" stroke-linejoin="round"/></svg>';

  function flashIconButton(btn) {
    const original = btn.innerHTML;
    btn.classList.add("copied");
    btn.innerHTML = ICON_CHECK;
    btn.setAttribute("aria-label", "Copied");
    window.setTimeout(() => {
      btn.classList.remove("copied");
      btn.innerHTML = original;
    }, 1700);
  }

  function bindCopyButton(btn, getText, textTarget) {
    if (!btn) return;
    btn.addEventListener("click", () => {
      const text = typeof getText === "function" ? getText() : String(getText || "");
      copyText(text).then(() => {
        if (btn.classList.contains("copy-icon-btn")) {
          flashIconButton(btn);
        } else if (btn.classList.contains("copy-btn")) {
          const original = btn.innerHTML;
          btn.classList.add("copied");
          btn.innerHTML = ICON_CHECK + "<span>Copied!</span>";
          window.setTimeout(() => {
            btn.classList.remove("copied");
            btn.innerHTML = original;
          }, 1700);
        } else if (textTarget) {
          const original = textTarget.textContent;
          textTarget.textContent = "Copied!";
          window.setTimeout(() => {
            textTarget.textContent = original;
          }, 1700);
        }
      });
    });
  }

  /* ==========================================================================
     Legacy-free, crisp inline SVG charts
     ========================================================================== */

  function renderLegend(container, items) {
    if (!container) return;
    container.innerHTML = items
      .map((item) => {
        let swatchClass = "legend-swatch";
        if (item.dashed) swatchClass += " dashed";
        else if (item.line) swatchClass += " line";
        const style = item.dashed ? "" : ' style="background:' + esc(item.color) + '"';
        return '<span class="legend-item"><span class="' + swatchClass + '"' + style + '></span>' + esc(item.name) + "</span>";
      })
      .join("");
  }

  /**
   * Grouped vertical bar chart.
   * cfg = {
   *   categories: [{ label, sub, items: [{ name, color, value, display }] }],
   *   yMax, yStep, yLabel, height, ariaLabel
   * }
   */
  function renderGroupedVertical(container, cfg) {
    if (!container) return;
    container.innerHTML = "";

    const W = 760;
    const H = cfg.height || 372;
    const M = { top: 40, right: 18, bottom: 68, left: 54 };
    const plotW = W - M.left - M.right;
    const plotH = H - M.top - M.bottom;
    const yMax = cfg.yMax || 100;
    const yStep = cfg.yStep || 20;
    const plotBottom = M.top + plotH;

    const yScale = (v) => M.top + plotH - (Math.max(0, Math.min(v, yMax)) / yMax) * plotH;

    const svg = svgEl("svg", {
      viewBox: "0 0 " + W + " " + H,
      role: "img",
      "aria-label": cfg.ariaLabel || "Grouped bar chart"
    });
    svg.classList.add("svg-root");

    // Y grid + tick labels
    for (let v = 0; v <= yMax; v += yStep) {
      const y = yScale(v);
      svg.appendChild(
        svgEl("line", {
          x1: M.left,
          x2: W - M.right,
          y1: y,
          y2: y,
          class: v === 0 ? "svg-axis-line" : "svg-grid-line"
        })
      );
      svg.appendChild(
        svgEl("text", { x: M.left - 11, y: y + 4, "text-anchor": "end", class: "svg-axis-label" }, String(v))
      );
    }

    svg.appendChild(
      svgEl("text", { x: M.left, y: 18, class: "svg-axis-title" }, cfg.yLabel || "PERCENT (%)")
    );

    const cats = cfg.categories || [];
    const groupW = plotW / cats.length;

    cats.forEach((cat, ci) => {
      const gx = M.left + ci * groupW;
      const center = gx + groupW / 2;
      const items = cat.items || [];
      const barGap = 10;
      const innerPad = Math.min(34, groupW * 0.14);
      const available = groupW - 2 * innerPad - (items.length - 1) * barGap;
      const barW = Math.min(50, available / Math.max(items.length, 1));
      const totalW = items.length * barW + (items.length - 1) * barGap;
      const startX = center - totalW / 2;

      const group = svgEl("g", { class: "bar-group" });

      const tooltipHtml =
        '<div class="tt-title">' + esc(cat.label) + (cat.sub ? " · " + esc(cat.sub) : "") + "</div>" +
        items
          .map(
            (it) =>
              '<div class="tt-row">' + dot(it.color) + "<span>" + esc(it.name) + '</span><span class="tt-val">' +
              esc(it.display) + "</span></div>"
          )
          .join("");

      items.forEach((it, ii) => {
        const x = startX + ii * (barW + barGap);
        const y = yScale(it.value);
        const barH = Math.max(plotBottom - y, 1);
        const rect = svgEl("rect", {
          x: x,
          y: y,
          width: barW,
          height: barH,
          rx: 4,
          fill: it.color,
          class: "bar-rect"
        });
        rect.style.animationDelay = (ci * items.length + ii) * 45 + "ms";
        rect.appendChild(svgEl("title", {}, cat.label + " — " + it.name + ": " + it.display));
        group.appendChild(rect);

        const labelY = Math.max(M.top + 11, y - 8);
        const label = svgEl(
          "text",
          {
            x: x + barW / 2,
            y: labelY,
            "text-anchor": "middle",
            class: "svg-bar-value"
          },
          it.display
        );
        group.appendChild(label);
      });

      // X labels
      group.appendChild(
        svgEl(
          "text",
          {
            x: center,
            y: plotBottom + 27,
            "text-anchor": "middle",
            class: "svg-cat-label"
          },
          cat.label
        )
      );
      if (cat.sub) {
        group.appendChild(
          svgEl(
            "text",
            {
              x: center,
              y: plotBottom + 44,
              "text-anchor": "middle",
              class: "svg-cat-sub"
            },
            cat.sub
          )
        );
      }

      // Hit area
      const hit = svgEl("rect", {
        x: gx,
        y: M.top,
        width: groupW,
        height: plotH,
        fill: "transparent",
        class: "svg-hit"
      });
      hit.addEventListener("pointermove", (ev) => showTooltip(tooltipHtml, ev.clientX, ev.clientY));
      hit.addEventListener("pointerleave", hideTooltip);
      group.appendChild(hit);

      svg.appendChild(group);
    });

    container.appendChild(svg);
  }

  /* ==========================================================================
     Config-driven hero, authors, actions, citation
     ========================================================================== */

  function renderMeta() {
    const paper = CONFIG.paper || {};
    const links = CONFIG.links || {};

    // Title tag & hero pill
    if (paper.fullTitle) {
      document.title = paper.fullTitle + " · Empirical Robotics Study";
    }
    const pill = $("#hero-pill");
    if (pill && paper.dedication) {
      pill.innerHTML = '<span class="pill-dot"></span><span>' + esc(paper.dedication) + "</span>";
    }

    // GitHub nav link
    const gh = $("#nav-github-link");
    if (gh) {
      if (links.code) {
        gh.href = links.code;
        gh.style.display = "";
      } else {
        gh.style.display = "none";
      }
    }

    // Hero meta line
    const meta = $("#hero-meta");
    if (meta) {
      const bits = [];
      if (paper.venue) bits.push('<span><span class="meta-dot"></span>' + esc(paper.venue) + "</span>");
      if (paper.year) bits.push("<span>" + esc(paper.year) + "</span>");
      if (paper.version) bits.push("<span>" + esc(paper.version) + "</span>");
      if (paper.pages) bits.push("<span>" + esc(paper.pages) + " pages</span>");
      bits.push("<span>540 closed-loop simulations</span>");
      meta.innerHTML = bits.join("");
    }
  }

  function renderAuthors() {
    const block = $("#authors-block");
    if (!block) return;
    const rawAuthors = Array.isArray(CONFIG.authors) ? CONFIG.authors : [];
    const rawAffs = Array.isArray(CONFIG.affiliations) ? CONFIG.affiliations : [];

    if (!rawAuthors.length) {
      block.innerHTML =
        '<span class="authors-empty">Authors &amp; Affiliations — configurable in docs/site-config.js</span>';
      return;
    }

    const authors = rawAuthors.map((a) => (typeof a === "string" ? { name: a } : a));
    const affById = {};
    rawAffs.forEach((aff, idx) => {
      if (aff && typeof aff === "object") {
        const id = aff.id != null ? aff.id : idx + 1;
        affById[id] = aff;
      }
    });

    const namesHtml = authors
      .map((a) => {
        const ids = Array.isArray(a.affiliationIds) ? a.affiliationIds : [];
        const sup = ids.length
          ? '<sup class="author-sup">' + ids.map((i) => esc(i)).join(",") + "</sup>"
          : "";
        const inner = esc(a.name || "Author") + sup;
        if (a.url) {
          return '<span class="author-entry"><a href="' + esc(a.url) + '" target="_blank" rel="noopener">' + inner + "</a></span>";
        }
        return '<span class="author-entry">' + inner + "</span>";
      })
      .join("");

    let affHtml = "";
    if (rawAffs.length) {
      affHtml =
        '<div class="affiliations-line">' +
        rawAffs
          .map((aff, idx) => {
            if (typeof aff === "string") {
              return "<span>" + esc(aff) + "</span>";
            }
            const id = aff.id != null ? aff.id : idx + 1;
            const label = esc(aff.name || "");
            const body = aff.url
              ? '<a href="' + esc(aff.url) + '" target="_blank" rel="noopener">' + label + "</a>"
              : label;
            return '<span><sup class="aff-sup">' + esc(id) + "</sup>" + body + "</span>";
          })
          .join("") +
        "</div>";
    }

    block.innerHTML = '<div class="authors-line">' + namesHtml + "</div>" + affHtml;

    // Suppress unused warning; affById kept for potential future use.
    void affById;
  }

  function renderHeroActions() {
    const wrap = $("#hero-actions");
    if (!wrap) return;
    const links = CONFIG.links || {};
    const iconPdf =
      '<svg viewBox="0 0 20 20" width="15" height="15" fill="none" stroke="currentColor" stroke-width="1.7" aria-hidden="true"><path d="M6 2.5h5l3.5 3.5v11.5H6z" stroke-linejoin="round"/><path d="M11 2.5V6h3.5M8 10.5h4M8 13.5h3" stroke-linecap="round"/></svg>';
    const iconCode =
      '<svg viewBox="0 0 20 20" width="15" height="15" fill="none" stroke="currentColor" stroke-width="1.8" aria-hidden="true"><path d="M7 5L2.5 10 7 15M13 5l4.5 5L13 15" stroke-linecap="round" stroke-linejoin="round"/></svg>';
    const iconData =
      '<svg viewBox="0 0 20 20" width="15" height="15" fill="none" stroke="currentColor" stroke-width="1.7" aria-hidden="true"><ellipse cx="10" cy="5" rx="6" ry="2.4"/><path d="M4 5v5c0 1.3 2.7 2.4 6 2.4s6-1.1 6-2.4V5M4 10v5c0 1.3 2.7 2.4 6 2.4s6-1.1 6-2.4v-5"/></svg>';
    const iconQuote =
      '<svg viewBox="0 0 20 20" width="15" height="15" fill="none" stroke="currentColor" stroke-width="1.7" aria-hidden="true"><path d="M4 12h4V6H4v6zm0 0c0 2-1 3-2 3M12 12h4V6h-4v6zm0 0c0 2-1 3-2 3" stroke-linecap="round" stroke-linejoin="round"/></svg>';

    const items = [];

    if (links.paperPdf) {
      items.push(
        '<a class="btn btn-primary" href="' + esc(links.paperPdf) + '" target="_blank" rel="noopener">' +
          iconPdf + "<span>Paper PDF</span></a>"
      );
    } else {
      items.push(
        '<span class="btn btn-disabled" aria-disabled="true" title="Add links.paperPdf in docs/site-config.js">' +
          iconPdf + '<span>Paper PDF</span><span class="btn-mini">Coming Soon</span></span>'
      );
    }

    if (links.arxiv) {
      items.push(
        '<a class="btn btn-outline" href="' + esc(links.arxiv) + '" target="_blank" rel="noopener">' +
          '<span>arXiv</span></a>'
      );
    }

    if (links.code) {
      items.push(
        '<a class="btn ' + (links.paperPdf ? "btn-outline" : "btn-primary") +
          '" href="' + esc(links.code) + '" target="_blank" rel="noopener">' +
          iconCode + "<span>Replication Package</span></a>"
      );
    } else {
      items.push(
        '<a class="btn ' + (links.paperPdf ? "btn-outline" : "btn-primary") +
          '" href="#replicate">' + iconCode + "<span>Replication Package</span></a>"
      );
    }

    const datasetHref = links.dataset || links.code || "#replicate";
    const datasetTitle = links.dataset ? "" : ' title="Add links.dataset in docs/site-config.js to point to a dedicated archive"';
    const datasetTarget = datasetHref === "#replicate" ? "" : ' target="_blank" rel="noopener"';
    items.push(
      '<a class="btn btn-outline" href="' + esc(datasetHref) + '"' + datasetTarget + datasetTitle + ">" +
        iconData + "<span>Dataset (540 Runs)</span></a>"
    );

    items.push(
      '<a class="btn btn-soft" href="#cite">' + iconQuote + "<span>BibTeX</span></a>"
    );

    wrap.innerHTML = items.join("");
  }

  function buildBibtex() {
    const custom = CONFIG.bibtex;
    if (custom && String(custom).trim()) return String(custom).trim();

    const paper = CONFIG.paper || {};
    const links = CONFIG.links || {};
    const key = CONFIG.citationKey || "alpamayo_nav2_2026";
    const title = paper.fullTitle || paper.title || "";
    const authors = (Array.isArray(CONFIG.authors) ? CONFIG.authors : [])
      .map((a) => (typeof a === "string" ? a : a && a.name))
      .filter(Boolean);

    const fields = [];
    fields.push("  title = {{" + title.replace(/[{}]/g, "") + "}}");
    if (authors.length) {
      fields.push("  author = {" + authors.join(" and ") + "}");
    }
    if (paper.year) fields.push("  year = {" + paper.year + "}");
    const noteBits = [];
    if (paper.venue) noteBits.push(paper.venue);
    if (paper.version || paper.pages) {
      const a = paper.version ? "Preprint " + paper.version : "";
      const b = paper.pages ? paper.pages + " pages" : "";
      noteBits.push([a, b].filter(Boolean).join(", "));
    }
    if (noteBits.length) fields.push("  note = {" + noteBits.join("; ") + "}");
    const url = links.paperPdf || links.arxiv || links.code;
    if (url) fields.push("  url = {" + url + "}");

    return "@misc{" + key + ",\n" + fields.join(",\n") + "\n}";
  }

  function renderCitation() {
    const codeEl = $("#bibtex-code");
    const keyLabel = $("#citation-key-label");
    const bibtex = buildBibtex();
    if (codeEl) codeEl.textContent = bibtex;
    if (keyLabel) {
      const firstLine = bibtex.split("\n")[0].replace(/,$/, "");
      keyLabel.textContent = firstLine + " …";
    }
    const copyBtn = $("#copy-bibtex");
    bindCopyButton(copyBtn, () => buildBibtex());
  }

  /* ==========================================================================
     TL;DR & setup
     ========================================================================== */

  function renderTakeaways() {
    const list = $("#takeaways-list");
    if (list) {
      list.innerHTML = (DATA.takeaways || [])
        .map(
          (item) =>
            '<li><span class="tk-label">' + esc(item.label) + "</span><p>" + esc(item.text) + "</p></li>"
        )
        .join("");
    }
    const abs = $("#abstract-text");
    if (abs) abs.textContent = DATA.abstract || "";
  }

  function renderSetup() {
    const axesWrap = $("#setup-axes");
    if (axesWrap) {
      const axes = (DATA.setup && DATA.setup.axes) || [];
      axesWrap.innerHTML = axes
        .map((axis) => {
          const chips = (axis.chips || [])
            .map((chip, ci) => {
              let cls = "chip";
              if (axis.index === "01") {
                cls += [" chip-blue", " chip-red", " chip-violet"][ci] || "";
              }
              return '<span class="' + cls + '">' + esc(chip) + "</span>";
            })
            .join("");
          return (
            '<article class="axis-card">' +
            '<span class="axis-index">AXIS ' + esc(axis.index) + "</span>" +
            '<h3 class="axis-title">' + esc(axis.title) + "</h3>" +
            '<p class="axis-subtitle">' + esc(axis.subtitle) + "</p>" +
            '<div class="axis-chips">' + chips + "</div>" +
            '<p class="axis-note">' + esc(axis.note) + "</p>" +
            "</article>"
          );
        })
        .join("");
    }

    const protocol = $("#protocol-strip");
    if (protocol && DATA.setup) {
      protocol.innerHTML = (DATA.setup.protocol || [])
        .map(
          (step) =>
            '<div class="protocol-step"><span class="protocol-big">' + esc(step.big) +
            '</span><span class="protocol-small">' + esc(step.small) + "</span></div>"
        )
        .join("");
    }
  }

  let envTabState = "robots";

  function renderEnvViewer() {
    const tabsEl = $("#env-tabs");
    const panelEl = $("#env-panel");
    if (!tabsEl || !panelEl || !DATA.setup) return;
    const tabs = DATA.setup.envTabs || [];
    const active = tabs.find((t) => t.id === envTabState) || tabs[0];
    if (!active) return;

    tabsEl.innerHTML = tabs
      .map(
        (t) =>
          '<button type="button" role="tab" aria-selected="' + (t.id === active.id) +
          '" data-env-tab="' + esc(t.id) + '" class="' + (t.id === active.id ? "active" : "") + '">' +
          esc(t.label) + "</button>"
      )
      .join("");

    const gridClass =
      active.layout === "grid4" ? "grid4" :
      active.layout === "two-uneven" ? "two-uneven" : "two";

    const figuresHtml = (active.items || [])
      .map(
        (item) =>
          '<figure class="env-figure" tabindex="0" role="button" ' +
          'data-zoom-src="' + esc(item.src) + '" ' +
          'data-zoom-title="' + esc(item.label) + '" ' +
          'data-zoom-caption="' + esc(item.caption || active.caption || "") + '">' +
          '<div class="env-figure-media"><img src="' + esc(item.src) + '" alt="' + esc(item.alt || item.label) +
          '" loading="lazy" /></div>' +
          '<div class="env-figure-label"><span>' + esc(item.label) +
          '</span><span class="zoom-inline">Zoom</span></div>' +
          "</figure>"
      )
      .join("");

    panelEl.innerHTML =
      '<div class="env-grid ' + gridClass + '">' + figuresHtml + "</div>" +
      '<div class="env-caption"><strong>' + esc(active.label) + ".</strong> " + esc(active.caption) + "</div>";

    $$("[data-env-tab]", tabsEl).forEach((btn) => {
      btn.addEventListener("click", () => {
        envTabState = btn.getAttribute("data-env-tab");
        renderEnvViewer();
      });
    });
  }

  /* ==========================================================================
     Tables
     ========================================================================== */

  function approachCell(role, name) {
    return (
      '<span class="approach-cell"><span class="role-dot role-' + esc(role) + '"></span>' +
      esc(name) + "</span>"
    );
  }

  function tableHTML(columns, bodyRowsHtml) {
    return (
      '<table><thead><tr>' +
      columns.map((c) => "<th>" + esc(c) + "</th>").join("") +
      "</tr></thead><tbody>" + bodyRowsHtml + "</tbody></table>"
    );
  }

  function metricsRow(role, label, cells) {
    return "<tr>" + ((role !== null) ? "<td>" + label + "</td>" : "<td>" + label + "</td>") + cells.map((c) => "<td>" + c + "</td>").join("") + "</tr>";
  }

  function renderFactList(el, facts) {
    if (!el) return;
    el.innerHTML = (facts || []).map((f) => "<li>" + esc(f) + "</li>").join("");
  }

  /* ==========================================================================
     RQ1.1 / RQ1.2 / RQ1.3 / RQ2
     ========================================================================== */

  function renderRQ11() {
    const d = DATA.overall;
    if (!d) return;

    const series = d.chart.series;
    renderLegend($("#rq11-legend"), series.map((sr) => ({ name: sr.name, color: sr.color })));

    const categories = d.chart.categories.map((cat) => ({
      label: cat.label,
      sub: cat.sub,
      items: series.map((sr) => ({
        name: sr.name,
        color: sr.color,
        value: cat.values[sr.key],
        display: cat.display[sr.key]
      }))
    }));

    renderGroupedVertical($("#rq11-chart"), {
      categories,
      yMax: 100,
      yStep: 20,
      yLabel: "PERCENT (%) · SPL × 100",
      ariaLabel: "Overall comparison of Nav2 and Alpamayo on PASS, ARR, COLL and SPL"
    });

    renderFactList($("#rq11-facts"), d.facts);

    const rows = d.rows
      .map(
        (r) =>
          "<tr><td>" + approachCell(r.role, r.approach) + "</td>" +
          "<td>" + esc(r.runs) + "</td>" +
          '<td class="cell-strong">' + esc(r.pass) + "</td>" +
          "<td>" + esc(r.arr) + "</td>" +
          "<td>" + esc(r.coll) + "</td>" +
          "<td>" + esc(r.falls) + "</td>" +
          "<td>" + esc(r.spl.toFixed(2)) + "</td>" +
          "<td>" + esc(r.err) + "</td>" +
          "<td>" + esc(r.timePace) + "</td>" +
          "<td>" + esc(r.jerk.toFixed(2)) + "</td>" +
          "<td>" + esc(r.osc.toFixed(2)) + "</td></tr>"
      )
      .join("");
    $("#rq11-table").innerHTML = tableHTML(d.columns, rows);
  }

  function renderRQ12() {
    const d = DATA.byRobot;
    if (!d) return;

    renderLegend($("#rq12-legend"), d.chart.series.map((sr) => ({ name: sr.name, color: sr.color })));

    const categories = d.chart.categories.map((label, ci) => ({
      label,
      sub: "60 cases · PASS %",
      items: d.chart.series.map((sr) => ({
        name: sr.name,
        color: sr.color,
        value: sr.values[ci],
        display: sr.display[ci]
      }))
    }));

    renderGroupedVertical($("#rq12-chart"), {
      categories,
      yMax: 100,
      yStep: 20,
      yLabel: "PASS RATE (%)",
      ariaLabel: "PASS rate by embodiment for Nav2 and Alpamayo"
    });

    renderFactList($("#rq12-facts"), d.facts);

    const rows = d.rows
      .map(
        (r) =>
          "<tr><td>" + approachCell(r.role, r.approach) + "</td>" +
          "<td>" + esc(r.robot) + "</td>" +
          '<td class="cell-strong">' + esc(r.pass) + "</td>" +
          "<td>" + esc(r.arr) + "</td>" +
          "<td>" + esc(r.coll) + "</td>" +
          "<td>" + esc(r.falls) + "</td>" +
          "<td>" + esc(r.spl.toFixed(2)) + "</td>" +
          "<td>" + esc(r.err) + "</td>" +
          "<td>" + esc(r.timePace) + "</td>" +
          "<td>" + esc(r.jerk.toFixed(1)) + "</td>" +
          "<td>" + esc(r.osc.toFixed(2)) + "</td></tr>"
      )
      .join("");
    $("#rq12-table").innerHTML = tableHTML(d.columns, rows);
  }

  function renderRQ13() {
    const d = DATA.bySimulator;
    if (!d) return;

    renderLegend($("#rq13-pass-legend"), d.chartPass.series.map((sr) => ({ name: sr.name, color: sr.color })));
    renderLegend($("#rq13-coll-legend"), d.chartColl.series.map((sr) => ({ name: sr.name, color: sr.color })));

    function adapt(chart) {
      return chart.categories.map((label, ci) => ({
        label,
        sub: "60 cases",
        items: chart.series.map((sr) => ({
          name: sr.name,
          color: sr.color,
          value: sr.values[ci],
          display: sr.display[ci]
        }))
      }));
    }

    renderGroupedVertical($("#rq13-pass-chart"), {
      categories: adapt(d.chartPass),
      yMax: 100,
      yStep: 20,
      yLabel: "PASS RATE (%)",
      height: 330,
      ariaLabel: "PASS rate by simulator for Nav2 and Alpamayo"
    });

    renderGroupedVertical($("#rq13-coll-chart"), {
      categories: adapt(d.chartColl),
      yMax: 100,
      yStep: 20,
      yLabel: "COLLISION RATE (%)",
      height: 330,
      ariaLabel: "Collision rate by simulator for Nav2 and Alpamayo"
    });

    renderFactList($("#rq13-facts"), d.facts);

    const rows = d.rows
      .map(
        (r) =>
          "<tr><td>" + approachCell(r.role, r.approach) + "</td>" +
          "<td>" + esc(r.simulator) + "</td>" +
          '<td class="cell-strong">' + esc(r.pass) + "</td>" +
          "<td>" + esc(r.arr) + "</td>" +
          "<td>" + esc(r.coll) + "</td>" +
          "<td>" + esc(r.falls) + "</td>" +
          "<td>" + esc(r.spl.toFixed(2)) + "</td>" +
          "<td>" + esc(r.err) + "</td>" +
          "<td>" + esc(r.timePace) + "</td>" +
          "<td>" + esc(r.jerk.toFixed(2)) + "</td>" +
          "<td>" + esc(r.osc.toFixed(2)) + "</td></tr>"
      )
      .join("");
    $("#rq13-table").innerHTML = tableHTML(d.columns, rows);
  }

  function renderRQ2() {
    const d = DATA.shield;
    if (!d) return;

    const deltas = $("#rq2-deltas");
    if (deltas) {
      deltas.innerHTML = (d.deltas || [])
        .map(
          (item) =>
            '<div class="delta-card">' +
            '<span class="delta-metric">' + esc(item.metric) + "</span>" +
            '<div class="delta-values"><span class="delta-before">' + esc(item.before) +
            '</span><span class="delta-arrow">→</span><span class="delta-after ' +
            esc(item.direction) + '">' + esc(item.after) + "</span></div>" +
            '<span class="delta-note">' + esc(item.note) + "</span>" +
            "</div>"
        )
        .join("");
    }

    renderFactList($("#rq2-facts"), d.facts);

    const rows = d.rows
      .map(
        (r) =>
          "<tr><td>" + approachCell(r.role, r.approach) + "</td>" +
          "<td>" + esc(r.runs) + "</td>" +
          '<td class="cell-strong">' + esc(r.pass) + "</td>" +
          "<td>" + esc(r.arr) + "</td>" +
          "<td>" + esc(r.coll) + "</td>" +
          "<td>" + esc(r.falls) + "</td>" +
          "<td>" + esc(r.spl.toFixed(2)) + "</td>" +
          "<td>" + esc(r.err) + "</td>" +
          "<td>" + esc(r.stuck) + "</td>" +
          "<td>" + esc(r.contact.toFixed(2)) + "</td>" +
          "<td>" + esc(r.jerk.toFixed(2)) + "</td>" +
          "<td>" + esc(r.osc.toFixed(2)) + "</td></tr>"
      )
      .join("");
    $("#rq2-table").innerHTML = tableHTML(d.columns, rows);
  }

  function initRQTabs() {
    const tabs = $$(".rq-tab");
    const panels = {
      rq11: $("#panel-rq11"),
      rq12: $("#panel-rq12"),
      rq13: $("#panel-rq13"),
      rq2: $("#panel-rq2")
    };
    tabs.forEach((tab) => {
      tab.addEventListener("click", () => {
        const key = tab.getAttribute("data-rq-tab");
        tabs.forEach((t) => {
          const active = t === tab;
          t.classList.toggle("active", active);
          t.setAttribute("aria-selected", active ? "true" : "false");
        });
        Object.keys(panels).forEach((k) => {
          const panel = panels[k];
          if (!panel) return;
          const active = k === key;
          panel.classList.toggle("active", active);
          if (active) panel.removeAttribute("hidden");
          else panel.setAttribute("hidden", "");
        });
        hideTooltip();
      });
    });
  }

  /* ==========================================================================
     RQ3 — Camera interaction
     ========================================================================== */

  const cameraState = { active: "normal", chartUpdate: null };

  function cameraTableHTML(d) {
    const rows = d.presets
      .map(
        (p) =>
          '<tr data-cam="' + esc(p.id) + '">' +
          '<td><span class="approach-cell"><span class="role-dot" style="background:' + esc(p.color) +
          '"></span><span title="' + esc(p.name) + '">' + esc(p.short) + "</span></span></td>" +
          '<td class="cell-strong">' + esc(p.pass) + "</td>" +
          "<td>" + esc(p.arr) + "</td>" +
          "<td>" + esc(p.coll) + "</td>" +
          "<td>" + esc(p.falls) + "</td>" +
          "<td>" + esc(p.spl.toFixed(2)) + "</td>" +
          "<td>" + esc(p.err) + "</td>" +
          "<td>" + esc(p.stuck) + "</td>" +
          "<td>" + esc(p.contact.toFixed(2)) + "</td>" +
          "<td>" + esc(p.jerk.toFixed(2)) + "</td>" +
          "<td>" + esc(p.osc.toFixed(2)) + "</td></tr>"
      )
      .join("");
    return (
      tableHTML(d.columns, rows) +
      '<p class="table-note">Reference: Nav2 G1 on the same 60 cases — PASS 70.0% (42), ARR 78.3% (47), COLL 6.7% (4), SPL 0.69 (Table 4).</p>'
    );
  }

  function renderCameraDetail(preset) {
    const el = $("#camera-detail");
    if (!el) return;
    const d = DATA.cameras;
    const ref = d.nav2Reference;

    const geoParts = preset.geometry.split(" · ");
    const geo = [
      ["Mount height", geoParts[0] || ""],
      ["Pitch", (geoParts[1] || "").replace(" pitch", "")],
      ["HFOV", (geoParts[2] || "").replace("HFOV ", "")],
      ["VFOV", (geoParts[3] || "").replace("VFOV ", "")],
      ["Resolution", geoParts[4] || ""],
      ["Runs", "60 G1 cases"]
    ];
    const medianErr = preset.err.split("/")[1].trim() + " m";

    el.innerHTML =
      '<div class="camera-detail-head">' +
      '<div><div class="camera-detail-name">' + esc(preset.name) + "</div>" +
      '<div class="camera-detail-ref">' + esc(preset.figureRef) + " · zero-shot Alpamayo on Unitree G1</div></div>" +
      '<span class="badge ' + (preset.id === "benchmark" ? "badge-emerald" : "badge-red") + '">' +
      esc(preset.passPct.toFixed(1) + "% PASS") + "</span></div>" +
      '<div class="camera-big-metric"><span class="big">' + esc(preset.passPct.toFixed(1)) +
      '%</span><span class="lbl">PASS vs. Nav2 ' + esc(ref.passPct.toFixed(1)) + "%</span></div>" +
      '<div class="camera-geo-list">' +
      geo
        .map(
          (pair) =>
            '<div class="geo-pill"><span class="geo-k">' + esc(pair[0]) +
            '</span><span class="geo-v">' + esc(pair[1]) + "</span></div>"
        )
        .join("") +
      "</div>" +
      '<div class="metric-mini-grid">' +
      '<div class="metric-mini"><span class="mm-k">Arrival % (n)</span><span class="mm-v">' + esc(preset.arr) + "</span></div>" +
      '<div class="metric-mini"><span class="mm-k">Collision % (n)</span><span class="mm-v">' + esc(preset.coll) + "</span></div>" +
      '<div class="metric-mini"><span class="mm-k">SPL mean</span><span class="mm-v">' + esc(preset.spl.toFixed(2)) + "</span></div>" +
      '<div class="metric-mini"><span class="mm-k">Median error</span><span class="mm-v">' + esc(medianErr) + "</span></div>" +
      '<div class="metric-mini"><span class="mm-k">Falls n (%)</span><span class="mm-v">' + esc(preset.falls) + "</span></div>" +
      '<div class="metric-mini"><span class="mm-k">Stuck %</span><span class="mm-v">' + esc(preset.stuck) + "%</span></div>" +
      '<div class="metric-mini"><span class="mm-k">Contact (s)</span><span class="mm-v">' + esc(preset.contact.toFixed(2)) + "</span></div>" +
      '<div class="metric-mini"><span class="mm-k">Jerk / Osc.</span><span class="mm-v">' + esc(preset.jerk.toFixed(2)) + " / " + esc(preset.osc.toFixed(2)) + "</span></div>" +
      "</div>" +
      '<p class="camera-detail-note">' + esc(preset.note) + "</p>";
  }

  function cameraChart(container, presets, ref, onSelect) {
    container.innerHTML = "";
    const W = 760;
    const H = 336;
    const M = { top: 36, right: 62, bottom: 44, left: 166 };
    const plotW = W - M.left - M.right;
    const plotH = H - M.top - M.bottom;
    const xMax = 80;
    const xStep = 20;
    const plotRight = M.left + plotW;
    const plotBottom = M.top + plotH;
    const xScale = (v) => M.left + (Math.max(0, Math.min(v, xMax)) / xMax) * plotW;

    const svg = svgEl("svg", {
      viewBox: "0 0 " + W + " " + H,
      role: "img",
      "aria-label": "Horizontal bar chart of PASS rate by G1 camera preset versus Nav2 G1 reference"
    });
    svg.classList.add("svg-root");

    // vertical grid + x ticks
    for (let v = 0; v <= xMax; v += xStep) {
      const x = xScale(v);
      svg.appendChild(
        svgEl("line", {
          x1: x, x2: x, y1: M.top, y2: plotBottom,
          class: v === 0 ? "svg-axis-line" : "svg-grid-line"
        })
      );
      svg.appendChild(
        svgEl("text", { x: x, y: plotBottom + 24, "text-anchor": "middle", class: "svg-axis-label" }, v + "%")
      );
    }
    svg.appendChild(
      svgEl("text", { x: M.left, y: 17, class: "svg-axis-title" }, "COLLISION-FREE SUCCESS · PASS RATE (%)")
    );

    const rowH = plotH / presets.length;
    const barH = 24;

    presets.forEach((p, i) => {
      const cy = M.top + i * rowH + rowH / 2;
      const y = cy - barH / 2;
      const row = svgEl("g", { class: "bar-group bar-row", "data-key": p.id });
      row.style.transition = "opacity .22s ease";
      row.style.cursor = "pointer";

      // label
      row.appendChild(
        svgEl("text", { x: M.left - 14, y: cy - 1, "text-anchor": "end", class: "svg-cat-label" }, p.short)
      );
      row.appendChild(
        svgEl(
          "text",
          { x: M.left - 14, y: cy + 14, "text-anchor": "end", class: "svg-cat-sub" },
          p.figureRef
        )
      );

      // track
      row.appendChild(
        svgEl("rect", {
          x: M.left, y: y, width: plotW, height: barH, rx: 5, fill: "#f1f5f9"
        })
      );

      // bar
      const barW = Math.max(xScale(p.passPct) - M.left, 2);
      const bar = svgEl("rect", {
        x: M.left, y: y, width: barW, height: barH, rx: 5,
        fill: p.color, class: "bar-rect-x"
      });
      bar.style.transformOrigin = "left";
      bar.style.animationDelay = i * 75 + "ms";
      row.appendChild(bar);

      // direct label
      const valueLabel = svgEl(
        "text",
        {
          x: Math.min(xScale(p.passPct) + 9, plotRight - 38),
          y: cy + 4,
          class: "svg-bar-value"
        },
        fmtPct(p.passPct)
      );
      row.appendChild(valueLabel);

      const tooltipHtml =
        '<div class="tt-title">' + esc(p.name) + "</div>" +
        '<div class="tt-row">' + dot(p.color) + "<span>PASS</span><span class=\"tt-val\">" + esc(p.passPct.toFixed(1) + "%") + "</span></div>" +
        '<div class="tt-row">' + dot(p.color) + "<span>ARR</span><span class=\"tt-val\">" + esc(p.arr) + "</span></div>" +
        '<div class="tt-row">' + dot(p.color) + "<span>COLL</span><span class=\"tt-val\">" + esc(p.coll) + "</span></div>" +
        '<div class="tt-row">' + dot(p.color) + "<span>Median err</span><span class=\"tt-val\">" + esc(p.err.split("/")[1].trim() + " m") + "</span></div>";

      const hit = svgEl("rect", {
        x: 0, y: M.top + i * rowH, width: W, height: rowH, fill: "transparent"
      });
      hit.addEventListener("pointermove", (ev) => showTooltip(tooltipHtml, ev.clientX, ev.clientY));
      hit.addEventListener("pointerleave", hideTooltip);
      hit.addEventListener("click", () => {
        hideTooltip();
        if (typeof onSelect === "function") onSelect(p.id);
      });
      row.appendChild(hit);

      svg.appendChild(row);
    });

    // Nav2 reference line across full plot + label
    const refX = xScale(ref.passPct);
    svg.appendChild(
      svgEl("line", {
        x1: refX, x2: refX, y1: M.top - 3, y2: plotBottom,
        class: "svg-ref-line",
        "pointer-events": "none"
      })
    );
    svg.appendChild(
      svgEl(
        "text",
        {
          x: Math.min(refX, plotRight - 8),
          y: M.top - 12,
          "text-anchor": "middle",
          class: "svg-ref-label"
        },
        "Nav2 G1 · " + ref.passPct.toFixed(1) + "%"
      )
    );

    container.appendChild(svg);

    function update(activeId) {
      $$(".bar-row", svg).forEach((row) => {
        const active = row.getAttribute("data-key") === activeId;
        row.style.opacity = active ? "1" : "0.62";
        const bar = $("rect.bar-rect-x", row);
        if (bar) {
          bar.setAttribute("stroke", active ? "#0f172a" : "none");
          bar.setAttribute("stroke-width", active ? "1.5" : "0");
        }
      });
    }

    return update;
  }

  function renderCameras() {
    const d = DATA.cameras;
    if (!d) return;

    // Cards
    const cardsEl = $("#camera-cards");
    if (cardsEl) {
      cardsEl.innerHTML = d.presets
        .map(
          (p) =>
            '<button type="button" class="camera-card" data-cam="' + esc(p.id) + '" aria-pressed="' +
            (p.id === cameraState.active ? "true" : "false") + '">' +
            '<div class="camera-card-img"><img src="' + esc(p.image) + '" width="1278" height="642" alt="' +
            esc(p.figureRef + " camera mounting geometry: " + p.name) + '" loading="lazy" /></div>' +
            '<div class="camera-card-body">' +
            '<div class="camera-card-top"><span class="camera-card-name">' + esc(p.short) + "</span>" +
            '<span class="camera-card-pass">' + esc(p.passPct.toFixed(1) + "%") + "</span></div>" +
            '<span class="camera-card-geo">' + esc(p.geometryShort) + "</span>" +
            '<span class="camera-card-ref">' + esc(p.figureRef) + " · click to inspect</span>" +
            "</div></button>"
        )
        .join("");
    }

    // Chart legend
    const legendEl = $("#camera-legend");
    if (legendEl) {
      legendEl.innerHTML =
        '<span class="legend-item"><span class="legend-swatch" style="background:var(--alpamayo)"></span>Alpamayo presets</span>' +
        '<span class="legend-item"><span class="legend-swatch" style="background:var(--emerald)"></span>Benchmark camera</span>' +
        '<span class="legend-item"><span class="legend-swatch dashed"></span>Nav2 G1 · 70.0%</span>';
    }
    const tableLegend = $("#camera-table-legend");
    if (tableLegend) {
      renderLegend(tableLegend, [
        { name: "Alpamayo presets", color: "#DC2626" },
        { name: "Benchmark camera", color: "#059669" }
      ]);
    }

    // Table
    const tableWrap = $("#camera-table");
    if (tableWrap) tableWrap.innerHTML = cameraTableHTML(d);

    const captionEl = $("#fig4-caption");
    if (captionEl) captionEl.textContent = d.captionFig4;

    renderFactList($("#camera-facts"), d.facts);

    const updateChart = cameraChart($("#camera-chart"), d.presets, d.nav2Reference, (id) => {
      selectCamera(id);
    });
    cameraState.chartUpdate = updateChart;

    function selectCamera(id) {
      cameraState.active = id;
      const preset = d.presets.find((p) => p.id === id) || d.presets[0];

      $$(".camera-card", cardsEl).forEach((card) => {
        const active = card.getAttribute("data-cam") === id;
        card.classList.toggle("active", active);
        card.setAttribute("aria-pressed", active ? "true" : "false");
      });

      if (cameraState.chartUpdate) cameraState.chartUpdate(id);

      $$("tbody tr", tableWrap).forEach((tr) => {
        tr.classList.toggle("row-active", tr.getAttribute("data-cam") === id);
      });

      renderCameraDetail(preset);
    }

    if (cardsEl) {
      $$(".camera-card", cardsEl).forEach((card) => {
        card.addEventListener("click", () => selectCamera(card.getAttribute("data-cam")));
      });
    }

    selectCamera(cameraState.active);
  }

  /* ==========================================================================
     RQ4 — Oracle sensitivity
     ========================================================================== */

  const oracleState = { metric: "PASS" };

  function renderOracleChart(container, metric) {
    const d = DATA.oracle;
    if (!container || !d) return;
    container.innerHTML = "";

    const W = 760;
    const H = 372;
    const M = { top: 34, right: 118, bottom: 52, left: 48 };
    const plotW = W - M.left - M.right;
    const plotH = H - M.top - M.bottom;
    const plotRight = M.left + plotW;
    const plotBottom = M.top + plotH;

    const radii = d.radii;
    const rMin = radii[0];
    const rMax = radii[radii.length - 1];
    const xScale = (r) => M.left + ((r - rMin) / (rMax - rMin)) * plotW;
    const yScale = (v) => M.top + plotH - (Math.max(0, Math.min(v, 100)) / 100) * plotH;

    const svg = svgEl("svg", {
      viewBox: "0 0 " + W + " " + H,
      role: "img",
      "aria-label": "Line chart of " + metric + " versus arrival radius from 0.6 to 5.0 metres"
    });
    svg.classList.add("svg-root");

    // Grid + y ticks
    for (let v = 0; v <= 100; v += 20) {
      const y = yScale(v);
      svg.appendChild(
        svgEl("line", {
          x1: M.left, x2: plotRight, y1: y, y2: y,
          class: v === 0 ? "svg-axis-line" : "svg-grid-line"
        })
      );
      svg.appendChild(
        svgEl("text", { x: M.left - 10, y: y + 4, "text-anchor": "end", class: "svg-axis-label" }, String(v))
      );
    }

    // X ticks and grid
    radii.forEach((r) => {
      const x = xScale(r);
      svg.appendChild(
        svgEl("line", {
          x1: x, x2: x, y1: M.top, y2: plotBottom,
          class: "svg-grid-line",
          stroke: "#f4f6fa"
        })
      );
      svg.appendChild(
        svgEl("text", { x: x, y: plotBottom + 23, "text-anchor": "middle", class: "svg-axis-label" }, r.toFixed(1))
      );
    });

    svg.appendChild(svgEl("text", { x: M.left, y: 16, class: "svg-axis-title" }, "PERCENT (%)"));
    svg.appendChild(
      svgEl(
        "text",
        { x: plotRight, y: plotBottom + 42, "text-anchor": "end", class: "svg-axis-title" },
        "ARRIVAL RADIUS R (m)"
      )
    );

    // Hover guide (behind points, above grid)
    const guide = svgEl("line", {
      x1: 0, x2: 0, y1: M.top, y2: plotBottom,
      class: "svg-hover-line",
      visibility: "hidden"
    });
    svg.appendChild(guide);

    const hoverDots = [];

    // Series lines + points
    d.approaches.forEach((app) => {
      const values = d.data[app.key][metric];
      const pts = radii.map((r, i) => ({ x: xScale(r), y: yScale(values[i]), v: values[i] }));
      const pathD = pts.map((p, i) => (i === 0 ? "M" : "L") + p.x.toFixed(1) + "," + p.y.toFixed(1)).join(" ");

      const g = svgEl("g", { class: "svg-line-group" });
      g.appendChild(
        svgEl("path", {
          d: pathD,
          fill: "none",
          stroke: app.color,
          "stroke-width": "2.6",
          "stroke-linecap": "round",
          "stroke-linejoin": "round"
        })
      );
      pts.forEach((p, i) => {
        const c = svgEl("circle", {
          cx: p.x.toFixed(1),
          cy: p.y.toFixed(1),
          r: 4,
          fill: "#ffffff",
          stroke: app.color,
          "stroke-width": 2.2
        });
        c.appendChild(svgEl("title", {}, app.name + " · R=" + radii[i].toFixed(1) + " m: " + p.v.toFixed(1) + "%"));
        g.appendChild(c);
      });
      svg.appendChild(g);

      // end label anchor
      const last = pts[pts.length - 1];
      const label = svgEl(
        "text",
        {
          x: plotRight + 10,
          y: last.y + 4,
          class: "svg-line-value",
          fill: app.color
        },
        (app.key === "Alpamayo + shield" ? "Shield" : app.name) + " " + last.v.toFixed(1) + "%"
      );
      label.dataset.endY = String(last.y);
      label.dataset.index = String(d.approaches.indexOf(app));
      svg.appendChild(label);
    });

    // Resolve direct end-label collisions
    const labels = $$("text.svg-line-value", svg);
    const labelObjs = labels
      .map((el) => ({ el, y: parseFloat(el.dataset.endY) }))
      .sort((a, b) => a.y - b.y);
    const minGap = 18;
    for (let pass = 0; pass < 5; pass++) {
      for (let i = 1; i < labelObjs.length; i++) {
        const diff = labelObjs[i].y - labelObjs[i - 1].y;
        if (diff < minGap) {
          const push = (minGap - diff) / 2;
          labelObjs[i - 1].y -= push;
          labelObjs[i].y += push;
        }
      }
    }
    labelObjs.forEach((obj) => {
      const clamped = Math.min(Math.max(obj.y, M.top + 8), plotBottom - 2);
      obj.el.setAttribute("y", (clamped + 4).toFixed(1));
    });

    // Hover highlight dots
    d.approaches.forEach((app) => {
      const c = svgEl("circle", {
        cx: 0, cy: 0, r: 6.5,
        fill: "none",
        stroke: app.color,
        "stroke-width": 2.4,
        visibility: "hidden",
        "pointer-events": "none"
      });
      hoverDots.push({ app, circle: c });
      svg.appendChild(c);
    });

    const overlay = svgEl("rect", {
      x: M.left, y: M.top, width: plotW, height: plotH, fill: "transparent", class: "svg-hit"
    });

    overlay.addEventListener("pointermove", (ev) => {
      const rect = svg.getBoundingClientRect();
      const svgX = ((ev.clientX - rect.left) / rect.width) * W;
      let nearest = 0;
      let best = Infinity;
      radii.forEach((r, i) => {
        const diff = Math.abs(xScale(r) - svgX);
        if (diff < best) { best = diff; nearest = i; }
      });
      const r = radii[nearest];
      const gx = xScale(r);
      guide.setAttribute("x1", gx.toFixed(1));
      guide.setAttribute("x2", gx.toFixed(1));
      guide.setAttribute("visibility", "visible");

      const rowsHtml = d.approaches
        .map((app) => {
          const v = d.data[app.key][metric][nearest];
          return (
            '<div class="tt-row">' + dot(app.color) + "<span>" + esc(app.name) +
            '</span><span class="tt-val">' + v.toFixed(1) + "%</span></div>"
          );
        })
        .join("");

      hoverDots.forEach(({ app, circle }) => {
        const v = d.data[app.key][metric][nearest];
        circle.setAttribute("cx", gx.toFixed(1));
        circle.setAttribute("cy", yScale(v).toFixed(1));
        circle.setAttribute("visibility", "visible");
      });

      showTooltip('<div class="tt-title">R = ' + r.toFixed(1) + " m · " + esc(metric) + "</div>" + rowsHtml, ev.clientX, ev.clientY);
    });

    overlay.addEventListener("pointerleave", () => {
      guide.setAttribute("visibility", "hidden");
      hoverDots.forEach(({ circle }) => circle.setAttribute("visibility", "hidden"));
      hideTooltip();
    });

    svg.appendChild(overlay);
    container.appendChild(svg);
  }

  function renderOracleTable(metric) {
    const wrap = $("#oracle-table");
    const d = DATA.oracle;
    if (!wrap || !d) return;

    const head =
      "<thead><tr><th>R (m)</th>" +
      d.approaches
        .map(
          (a) =>
            '<th><span class="th-dot" style="background:' + esc(a.color) + '"></span>' + esc(a.name) + "</th>"
        )
        .join("") +
      "</tr></thead>";

    const rows = d.radii
      .map((r, i) => {
        const cells = d.approaches
          .map((a) => "<td>" + d.data[a.key][metric][i].toFixed(1) + "</td>")
          .join("");
        return (
          '<tr class="' + (r === 5 ? "row-emph" : "") + '"><td>' + r.toFixed(1) + " m</td>" + cells + "</tr>"
        );
      })
      .join("");

    wrap.innerHTML = "<table>" + head + "<tbody>" + rows + "</tbody></table>";
  }

  function renderOracle() {
    const d = DATA.oracle;
    if (!d) return;

    const tabsEl = $("#oracle-metric-tabs");
    if (tabsEl) {
      tabsEl.innerHTML = d.metrics
        .map(
          (m) =>
            '<button type="button" role="tab" aria-selected="' + (m === oracleState.metric) +
            '" data-oracle-metric="' + m + '" class="' + (m === oracleState.metric ? "active" : "") + '">' +
            esc(m) + "</button>"
        )
        .join("");
      $$("[data-oracle-metric]", tabsEl).forEach((btn) => {
        btn.addEventListener("click", () => {
          oracleState.metric = btn.getAttribute("data-oracle-metric");
          $$("[data-oracle-metric]", tabsEl).forEach((b) => {
            const active = b === btn;
            b.classList.toggle("active", active);
            b.setAttribute("aria-selected", active ? "true" : "false");
          });
          renderOracleChart($("#oracle-chart"), oracleState.metric);
          renderOracleTable(oracleState.metric);
          updateOraclePills();
        });
      });
    }

    renderFactList($("#oracle-facts"), d.facts);
    renderOracleChart($("#oracle-chart"), oracleState.metric);
    renderOracleTable(oracleState.metric);
    updateOraclePills();
  }

  function updateOraclePills() {
    const d = DATA.oracle;
    if (!d) return;
    const metric = oracleState.metric;
    const last = d.radii.length - 1;
    const map = [
      ["#oracle-nav2-pill", "Nav2"],
      ["#oracle-alp-pill", "Alpamayo"],
      ["#oracle-shield-pill", "Alpamayo + shield"]
    ];
    map.forEach(([sel, key]) => {
      const el = $(sel);
      if (el) {
        el.textContent = d.data[key][metric][last].toFixed(1) + "% " + metric + " at 5.0 m";
      }
    });
  }

  /* ==========================================================================
     Scenario gallery
     ========================================================================== */

  const scenarioState = { env: "uni_mainfloor", scenario: "S0" };

  const scenarioCaptionLabel = {
    S0: "S0 clean (no unmapped obstacle)",
    S1: "S1 rotated seating",
    S2: "S2 chicane",
    S3: "S3 low or slim profile obstacle",
    S4: "S4 partial block detour"
  };

  const scenarioAssetCaptionLabel = {
    S1: "S1 rotated seating",
    S2: "S2 chicane",
    S3: "S3 low or slim profile",
    S4: "S4 partial block detour"
  };

  function renderScenarioStage() {
    const stage = $("#scenario-stage");
    const d = DATA;
    if (!stage) return;

    const scenario = (d.scenarios || []).find((s) => s.id === scenarioState.scenario) || d.scenarios[0];
    const env = d.environments[scenarioState.env];
    if (!scenario || !env) return;

    const imgs = scenario.images[scenarioState.env];
    const robotLabel = scenarioState.env === "uni_mainfloor" ? "G1" : "Go2";
    const topCaption =
      "Top-down evaluation scenario map for " + env.scenarioPrefix + " (" + robotLabel + "), " +
      (scenarioCaptionLabel[scenario.id] || scenario.id + " " + scenario.name.toLowerCase()) + ".";
    const assetCaption = imgs.asset
      ? "3D asset placement example for " + env.scenarioPrefix + ", scenario " + scenario.id +
        " (" + (scenarioAssetCaptionLabel[scenario.id] || scenario.id + " " + scenario.name.toLowerCase()) + ")."
      : "";

    const topFigure =
      '<figure class="scenario-figure" tabindex="0" role="button" ' +
      'data-zoom-src="' + esc(imgs.topdown) + '" ' +
      'data-zoom-title="' + esc(scenario.id + " · " + scenario.name + " — " + env.label + " top-down map") + '" ' +
      'data-zoom-caption="' + esc(topCaption) + '">' +
      '<div class="scenario-figure-img"><img src="' + esc(imgs.topdown) +
      '" width="1600" height="800" alt="' + esc(topCaption) + '" loading="lazy" /></div>' +
      '<figcaption><span>' + esc(topCaption) + '</span><span class="zoom-hint">Zoom</span></figcaption>' +
      "</figure>";

    const assetFigure = imgs.asset
      ? '<figure class="scenario-figure" tabindex="0" role="button" ' +
        'data-zoom-src="' + esc(imgs.asset) + '" ' +
        'data-zoom-title="' + esc(scenario.id + " · " + scenario.name + " — " + env.label + " 3D asset render") + '" ' +
        'data-zoom-caption="' + esc(assetCaption) + '">' +
        '<div class="scenario-figure-img"><img src="' + esc(imgs.asset) +
        '" width="1600" height="728" alt="' + esc(assetCaption) + '" loading="lazy" /></div>' +
        '<figcaption><span>' + esc(assetCaption) + '</span><span class="zoom-hint">Zoom</span></figcaption>' +
        "</figure>"
      : "";

    stage.innerHTML =
      '<div class="scenario-meta">' +
      '<span class="scenario-id">' + esc(scenario.id) + "</span>" +
      "<div><h3>" + esc(scenario.name) + " · " + esc(env.label) + "</h3>" +
      "<p>" + esc(scenario.configuration) + "</p></div></div>" +
      '<div class="scenario-figures' + (imgs.asset ? "" : " single") + '">' +
      topFigure + assetFigure +
      "</div>";
  }

  function renderScenarios() {
    const d = DATA;
    const envToggle = $("#scenario-env-toggle");
    const selector = $("#scenario-selector");
    if (!envToggle || !selector) return;

    envToggle.innerHTML = Object.keys(d.environments)
      .map(
        (key) =>
          '<button type="button" role="tab" aria-selected="' + (key === scenarioState.env) +
          '" data-scenario-env="' + esc(key) + '" class="' + (key === scenarioState.env ? "active" : "") + '">' +
          esc(d.environments[key].label) + "</button>"
      )
      .join("");

    selector.innerHTML = (d.scenarios || [])
      .map(
        (s) =>
          '<button type="button" role="tab" aria-selected="' + (s.id === scenarioState.scenario) +
          '" data-scenario-id="' + esc(s.id) + '" class="scenario-pill' +
          (s.id === scenarioState.scenario ? " active" : "") + '">' +
          '<span class="sp-code">' + esc(s.id) + "</span>" + esc(s.name) + "</button>"
      )
      .join("");

    function refresh() {
      $$("[data-scenario-env]", envToggle).forEach((b) => {
        const active = b.getAttribute("data-scenario-env") === scenarioState.env;
        b.classList.toggle("active", active);
        b.setAttribute("aria-selected", active ? "true" : "false");
      });
      $$("[data-scenario-id]", selector).forEach((b) => {
        const active = b.getAttribute("data-scenario-id") === scenarioState.scenario;
        b.classList.toggle("active", active);
        b.setAttribute("aria-selected", active ? "true" : "false");
      });
      renderScenarioStage();
    }

    envToggle.addEventListener("click", (ev) => {
      const btn = ev.target.closest("[data-scenario-env]");
      if (!btn) return;
      scenarioState.env = btn.getAttribute("data-scenario-env");
      refresh();
    });

    selector.addEventListener("click", (ev) => {
      const btn = ev.target.closest("[data-scenario-id]");
      if (!btn) return;
      scenarioState.scenario = btn.getAttribute("data-scenario-id");
      refresh();
    });

    refresh();

    // Routes grid
    const routesGrid = $("#routes-grid");
    if (routesGrid) {
      routesGrid.innerHTML = (d.routes || [])
        .map(
          (r) =>
            '<div class="route-card">' +
            '<span class="route-code">' + esc(r.id) + "</span>" +
            '<div class="route-info">' +
            '<div class="route-path" title="' + esc(r.start + " → " + r.goal) + '">' +
            esc(r.start) + " → " + esc(r.goal) + "</div>" +
            '<span class="route-env">' + esc(r.env) + " · " + esc(r.env === "uni_mainfloor" ? "G1" : "Go2") + "</span>" +
            "</div>" +
            '<span class="route-len">' + r.length_m.toFixed(1) + " m</span>" +
            "</div>"
        )
        .join("");
    }
  }

  /* ==========================================================================
     Replication & glossary
     ========================================================================== */

  function renderReplication() {
    const d = DATA.replication;
    if (!d) return;

    const stepsEl = $("#quickstart-steps");
    if (stepsEl) {
      stepsEl.innerHTML = d.steps
        .map(
          (step) =>
            '<article class="step-card">' +
            '<div class="step-head"><span class="step-number">' + esc(step.number) + "</span>" +
            "<h3>" + esc(step.title) + "</h3></div>" +
            "<p>" + esc(step.description) + "</p>" +
            '<div class="terminal">' +
            '<code class="terminal-command">' + esc(step.command) + "</code>" +
            '<button class="copy-icon-btn" type="button" data-command="' + esc(step.command) +
            '" aria-label="Copy command" title="Copy command">' + ICON_COPY + "</button>" +
            "</div></article>"
        )
        .join("");

      $$(".copy-icon-btn[data-command]", stepsEl).forEach((btn) => {
        bindCopyButton(btn, () => btn.getAttribute("data-command"));
      });
    }

    const factsEl = $("#replication-facts");
    if (factsEl) {
      factsEl.innerHTML = (d.facts || []).map((f) => "<li>" + esc(f) + "</li>").join("");
    }

    const repoLink = $("#replicate-repo-link");
    const repoUrl = (CONFIG.links && CONFIG.links.code) || d.repo;
    if (repoLink && repoUrl) repoLink.href = repoUrl;
  }

  function renderGlossary() {
    const el = $("#glossary-grid");
    if (!el) return;
    el.innerHTML = (DATA.metricsGlossary || [])
      .map(
        (item) =>
          '<div class="glossary-item"><span class="glossary-key">' + esc(item.key) +
          '</span><span class="glossary-text">' + esc(item.text) + "</span></div>"
      )
      .join("");
  }

  /* ==========================================================================
     Lightbox
     ========================================================================== */

  const lightbox = $("#lightbox");
  const lightboxImg = $("#lightbox-img");
  const lightboxTitle = $("#lightbox-title");
  const lightboxCaption = $("#lightbox-caption");
  let lastFocused = null;

  function openLightbox(src, title, caption, alt) {
    if (!lightbox || !lightboxImg) return;
    lastFocused = document.activeElement;
    lightboxImg.src = src;
    lightboxImg.alt = alt || title || "";
    if (lightboxTitle) lightboxTitle.textContent = title || "";
    if (lightboxCaption) lightboxCaption.textContent = caption || "";
    lightbox.hidden = false;
    document.body.classList.add("lightbox-open");
    const closeBtn = $("#lightbox-close");
    if (closeBtn) closeBtn.focus();
  }

  function closeLightbox() {
    if (!lightbox || lightbox.hidden) return;
    lightbox.hidden = true;
    document.body.classList.remove("lightbox-open");
    if (lightboxImg) lightboxImg.src = "";
    if (lastFocused && typeof lastFocused.focus === "function") {
      lastFocused.focus();
    }
  }

  function initLightbox() {
    document.addEventListener("click", (ev) => {
      const zoomable = ev.target.closest("[data-zoom-src]");
      if (zoomable && !ev.target.closest("#lightbox")) {
        ev.preventDefault();
        const img = zoomable.querySelector("img");
        openLightbox(
          zoomable.getAttribute("data-zoom-src"),
          zoomable.getAttribute("data-zoom-title"),
          zoomable.getAttribute("data-zoom-caption"),
          img ? img.alt : ""
        );
        return;
      }
      if (ev.target.closest("[data-lightbox-close]") || ev.target.closest("#lightbox-close")) {
        closeLightbox();
      }
    });

    document.addEventListener("keydown", (ev) => {
      if (ev.key === "Escape" && lightbox && !lightbox.hidden) {
        closeLightbox();
        return;
      }
      if ((ev.key === "Enter" || ev.key === " ") && document.activeElement) {
        const active = document.activeElement;
        if (active.matches && active.matches("[data-zoom-src]")) {
          ev.preventDefault();
          const img = active.querySelector("img");
          openLightbox(
            active.getAttribute("data-zoom-src"),
            active.getAttribute("data-zoom-title"),
            active.getAttribute("data-zoom-caption"),
            img ? img.alt : ""
          );
        }
      }
    });
  }

  /* ==========================================================================
     Navigation, scroll progress & mobile menu
     ========================================================================== */

  function initNavigation() {
    const toggle = $("#nav-toggle");
    const navLinks = $("#nav-links");
    if (toggle && navLinks) {
      toggle.addEventListener("click", () => {
        const open = navLinks.classList.toggle("open");
        toggle.setAttribute("aria-expanded", open ? "true" : "false");
      });
      $$("a", navLinks).forEach((a) => {
        a.addEventListener("click", () => {
          navLinks.classList.remove("open");
          toggle.setAttribute("aria-expanded", "false");
        });
      });
      document.addEventListener("click", (ev) => {
        if (!navLinks.classList.contains("open")) return;
        if (ev.target.closest(".site-nav")) return;
        navLinks.classList.remove("open");
        toggle.setAttribute("aria-expanded", "false");
      });
    }

    const progress = $("#reading-progress-bar");
    const sectionIds = ["overview", "setup", "results", "cameras", "oracle", "scenarios", "replicate", "cite"];
    const navAnchors = $$(".nav-links a");

    let ticking = false;
    function onScroll() {
      if (ticking) return;
      ticking = true;
      window.requestAnimationFrame(() => {
        const scrollTop = window.scrollY || document.documentElement.scrollTop || 0;
        const docH = document.documentElement.scrollHeight - window.innerHeight;
        if (progress) {
          const pct = docH > 0 ? Math.min(100, Math.max(0, (scrollTop / docH) * 100)) : 0;
          progress.style.width = pct + "%";
        }
        let current = "overview";
        sectionIds.forEach((id) => {
          const el = document.getElementById(id);
          if (el && el.offsetTop - 140 <= scrollTop) current = id;
        });
        navAnchors.forEach((a) => {
          a.classList.toggle("active", a.getAttribute("href") === "#" + current);
        });
        ticking = false;
      });
    }

    window.addEventListener("scroll", onScroll, { passive: true });
    window.addEventListener("resize", onScroll);
    onScroll();
  }

  /* ==========================================================================
     Boot
     ========================================================================== */

  function init() {
    renderMeta();
    renderAuthors();
    renderHeroActions();
    renderTakeaways();
    renderSetup();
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
    renderCitation();
    renderGlossary();

    initLightbox();
    initNavigation();
  }

  if (document.readyState === "loading") {
    document.addEventListener("DOMContentLoaded", init);
  } else {
    init();
  }
})();
