# How to edit metadata (30 seconds)

All author names, affiliations, venue, paper PDF / arXiv / code / dataset links and BibTeX live in **`docs/site-config.js`**.
1. Open `docs/site-config.js` and edit `paper` (venue, year, version, pages) and `links` (`paperPdf`, `arxiv`, `code`, `dataset`).
2. Add entries to `authors` (e.g. `{ name: "Ada Lovelace", affiliationIds: [1] }`) and `affiliations` (e.g. `{ id: 1, name: "Lab, University" }`).
3. Leave `authors` and `affiliations` empty to keep the anonymized placeholder note in the hero.
4. Leave `bibtex: ""` to auto-generate BibTeX from the fields above, or paste a full custom entry to override it.
5. Reload `docs/index.html` (works offline via `file://` and on GitHub Pages) — hero, action buttons and citation update automatically.
