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
    venue: "", // e.g. "Preprint" or "Submitted to IEEE RA-L". Leave empty to omit.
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
    paperPdf: "", // URL to paper PDF (external link or hosted PDF)
    arxiv: "", // URL to arXiv abstract page
    code: "https://github.com/pablovalle/nav2-vs-alpamayo", // Replication package / GitHub
    dataset: "", // URL to the 540-run dataset archive (optional; falls back to code)
    // Zenodo DOI / record URL for the 540-run raw videos & telemetry archive.
    // Empty string falls back gracefully to data/ZENODO_ARCHIVE.md on GitHub.
    zenodoUrl: ""
  },

  /* ------------------------------------------------------------------------
     4. CITATION / BIBTEX
     ------------------------------------------------------------------------ */
  citationKey: "valle2026alpamayo",
  bibtex:
    "@misc{valle2026alpamayo,\n" +
    "  title = {Can NVIDIA Alpamayo2-Edge-Robotics Replace Nav2? Lessons from Testing a Vision-Language-Action Model for Indoor Navigation},\n" +
    "  author = {Valle, Pablo and Roggero, Paola and Zevallos, Julio Sebastian and Illarramendi, Miren and Ali, Shaukat and Arrieta, Aitor},\n" +
    "  year = {2026},\n" +
    "  note = {Preprint v1.0, 24 pages},\n" +
    "  url = {https://pablovalle.github.io/nav2-vs-alpamayo/}\n" +
    "}"
};
