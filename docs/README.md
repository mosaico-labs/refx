# refx documentation

The documentation site for refx, built with [Docusaurus](https://docusaurus.io/) and published at <https://mosaico-labs.github.io/refx>.

The pages live in [`docs/`](docs); the sidebar is defined in [`sidebars.ts`](sidebars.ts).

## Local development

Requires Node.js 20 or later.

```bash
npm ci          # install dependencies
npm start       # live-reloading dev server
npm run build   # production build into build/; fails on broken links
npm run serve   # serve the production build
```

Pushes to `main` that touch `docs/` are built and deployed to GitHub Pages by [`.github/workflows/docs.yml`](../.github/workflows/docs.yml).
