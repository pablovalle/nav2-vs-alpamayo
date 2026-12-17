# How to edit metadata (30 seconds)

All author names, affiliations, venue, paper PDF / arXiv / code / dataset links, and BibTeX live in **`docs/site-config.js`** — the single manual-edit file for the website. No author names, venues, years, or PDF URLs are hardcoded in `index.html` or `app.js`.

1. Open **`docs/site-config.js`**.
2. **Authors & affiliations** — add entries to `authors` and `affiliations`, for example:

   ```js
   authors: [
     { name: "Ada Lovelace", affiliationIds: [1], url: "https://..." }
   ],
   affiliations: [
     { id: 1, name: "Department of Computer Science, Example University", url: "" }
   ]
   ```

   Leave both arrays empty to keep the unobtrusive anonymized pill in the hero.

3. **Paper metadata** — edit `paper.title`, `paper.subtitle`, `paper.fullTitle`, `paper.venue`, `paper.year`, `paper.version`, and `paper.pages`.
4. **Links** — edit `links`:
   - `paperPdf`: URL to the paper PDF. Leave as `""` to render a clean disabled **`Paper · Coming soon`** pill.
   - `arxiv`: URL to the arXiv page. Leave as `""` to render a clean disabled **`arXiv · Coming soon`** pill.
   - `code`: replication package / GitHub URL (e.g. `https://github.com/pablovalle/nav2-vs-alpamayo`).
   - `dataset`: optional dataset archive URL; when empty, the **`Dataset · 540 Runs`** pill falls back to `code` (or `#replicate`).
5. **Citation** — leave `bibtex: ""` to auto-generate BibTeX from the fields above, or paste a full custom entry to override it completely. `citationKey` sets the `@misc{...}` key.
6. Reload `docs/index.html` (works offline via `file://` and on GitHub Pages) — hero, action pills, BibTeX, and footer update automatically.

> Scientific results and figures live in `docs/data.js` and are transcribed from the paper. The looping showcase clips live in `docs/assets/video/` (`g1_comparison.mp4`, `go2_corridors.mp4`, `go2_hall.mp4`) with their WebP posters.
