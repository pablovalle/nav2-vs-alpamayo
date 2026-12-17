/* ==========================================================================
   Nav2 vs. Alpamayo — Site Metadata Configuration
   --------------------------------------------------------------------------
   EDIT THIS FILE to update authors, affiliations, venue, links and BibTeX.
   No build step is required: reload index.html (or push to main) to update.
   ========================================================================== */

window.SITE_CONFIG = {
  /* ------------------------------------------------------------------------
     1. PAPER METADATA
     ------------------------------------------------------------------------ */
  paper: {
    title: "Can NVIDIA Alpamayo2-Edge-Robotics Replace Nav2?",
    subtitle: "Lessons from Testing a Vision-Language-Action Model for Indoor Navigation",
    // Full title used for citation / BibTeX / <title>
    fullTitle:
      "Can NVIDIA Alpamayo2-Edge-Robotics Replace Nav2? Lessons from Testing a Vision-Language-Action Model for Indoor Navigation",
    venue: "", // e.g. "Preprint" or "Submitted to IEEE RA-L". Leave empty to omit.
    year: 2026,
    version: "v1.0",
    pages: 24,
    dedication: "Empirical Robotics Study · 540 Simulation Runs · Unitree G1 & Go2"
  },

  /* ------------------------------------------------------------------------
     2. AUTHORS & AFFILIATIONS
     Leave both lists empty for an anonymized / author-less page.
     When authors are provided, each author can reference affiliation IDs:
       authors: [
         { name: "Ada Lovelace", affiliationIds: [1], url: "https://..." },
         { name: "Grace Hopper", affiliationIds: [1, 2] }
       ]
       affiliations: [
         { id: 1, name: "Department of Computer Science, Example University", url: "" },
         { id: 2, name: "Robotics Lab, Example Institute", url: "" }
       ]
     ------------------------------------------------------------------------ */
  authors: [],
  affiliations: [],

  /* ------------------------------------------------------------------------
     3. LINKS
     Empty string "" = button gracefully shows "Coming Soon" / fallback.
     ------------------------------------------------------------------------ */
  links: {
    paperPdf: "", // URL to paper PDF (e.g. "./assets/paper.pdf" or arXiv link)
    arxiv: "", // URL to arXiv abstract page
    code: "https://github.com/pablovalle/nav2-vs-alpamayo", // Replication package / GitHub
    dataset: "" // URL to the 540-run dataset archive (optional)
  },

  /* ------------------------------------------------------------------------
     4. CITATION / BIBTEX
     Leave `bibtex` empty ("") to auto-generate from the fields above.
     Paste a full BibTeX entry below to override it completely.
     ------------------------------------------------------------------------ */
  citationKey: "alpamayo_nav2_2026",
  bibtex: ""
};
