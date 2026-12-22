/* ==========================================================================
   Nav2 vs. Alpamayo · Site Metadata Configuration
   --------------------------------------------------------------------------
   Single source of truth for authors, affiliations, venue, links and BibTeX.
   No build step is required: reload index.html (or push to main) to update.
   ========================================================================== */

window.SITE_CONFIG = {
  /* ------------------------------------------------------------------------
     1. PAPER METADATA
     ------------------------------------------------------------------------ */
  paper: {
    title: "Can NVIDIA Alpamayo2-Edge-Robotics Replace Nav2?",
    subtitle: "Lessons from Testing a Vision-Language-Action Model for Indoor Navigation",
    // Full title used for <title>, metadata and auto-generated BibTeX.
    fullTitle:
      "Can NVIDIA Alpamayo2-Edge-Robotics Replace Nav2? Lessons from Testing a Vision-Language-Action Model for Indoor Navigation",
    venue: "arXiv:2612.31680", // Publication venue / identifier shown in metadata.
    year: 2026,
    version: "v1.0",
    pages: 24
  },

  /* ------------------------------------------------------------------------
     2. AUTHORS & AFFILIATIONS
     Each author references affiliation IDs and carries their contact email.
     ------------------------------------------------------------------------ */
  authors: [
    { name: "Pablo Valle", affiliationIds: [1], email: "pvalle@mondragon.edu" },
    { name: "Paola Roggero", affiliationIds: [1], email: "paola.roggero@alumni.mondragon.edu" },
    { name: "Julio Sebastian Zevallos", affiliationIds: [1], email: "juliosebastian.zeval@alumni.mondragon.edu" },
    { name: "Miren Illarramendi", affiliationIds: [1], email: "millarramendi@mondragon.edu" },
    { name: "Shaukat Ali", affiliationIds: [2], email: "shaukat@simula.no" },
    { name: "Aitor Arrieta", affiliationIds: [1], email: "aarrieta@mondragon.edu" }
  ],
  affiliations: [
    { id: 1, name: "Mondragon University, Spain", url: "" },
    { id: 2, name: "Simula Research Laboratory, Norway", url: "" }
  ],

  /* ------------------------------------------------------------------------
     3. LINKS
     Empty string "" = pill gracefully renders as disabled "Coming soon"
     (paperPdf, arxiv) or a safe local fallback (dataset).
     ------------------------------------------------------------------------ */
  links: {
    paperPdf: "https://arxiv.org/pdf/2612.31680", // URL to paper PDF
    arxiv: "https://arxiv.org/abs/2612.31680", // URL to arXiv abstract page
    code: "https://github.com/pablovalle/nav2-vs-alpamayo", // Replication package / GitHub
    dataset: "", // URL to the 540-run dataset archive (optional; falls back to code)
    // Zenodo DOI / record URL for the 540-run raw videos & telemetry archive.
    // Empty string falls back gracefully to data/ZENODO_ARCHIVE.md on GitHub.
    zenodoUrl: ""
  },

  /* ------------------------------------------------------------------------
     3b. ANALYTICS
     Active Google Tag Manager container. It loads GA4 G-G6QVQ32MDC itself
     via the GTM "Google Tag" (gtm.js), so do NOT add gtag('config', ...) here.
     ------------------------------------------------------------------------ */
  analytics: {
    gtmId: "GTM-54NV6Z55"
  },

  /* ------------------------------------------------------------------------
     4. CITATION / BIBTEX
     ------------------------------------------------------------------------ */
  citationKey: "valle2026alpamayo",
  bibtex:
    "@misc{valle2026alpamayo,\n" +
    "      title={Can NVIDIA Alpamayo2-Edge-Robotics Replace Nav2? Lessons from Testing a Vision-Language-Action Model for Indoor Navigation},\n" +
    "      author={Pablo Valle and Paola Roggero and Julio Sebastian Zevallos and Miren Illarramendi and Shaukat Ali and Aitor Arrieta},\n" +
    "      year={2026},\n" +
    "      eprint={2612.31680},\n" +
    "      archivePrefix={arXiv},\n" +
    "      primaryClass={cs.RO},\n" +
    "      url={https://arxiv.org/abs/2612.31680},\n" +
    "}"
};
