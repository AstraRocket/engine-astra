# Contributing to AstraRocket

Code, bug reports, feature ideas, translations and docs are all welcome.

- **Report a bug or request a feature** - open a [GitHub issue](https://github.com/AstraRocket/engine-astra/issues/new/choose); the templates will guide you.
- **Build and run the project** - [Developer Guide](docs/DEVELOPER.md).
- **How it all fits together** - [Architecture & internals](docs/ARCHITECTURE.md).

AstraRocket is a **lightweight web UI over the real OpenRocket engine** - the physics is OpenRocket's, compiled to WebAssembly + JavaScript; the app around it is ours. Most contributions live in the web app.

By participating you agree to our **[Code of Conduct](CODE_OF_CONDUCT.md)** - be kind and constructive.

If you'd like to take an issue, **comment on it first** ("I'd like to work on this") so two people don't duplicate effort.

Building and running the project - project layout, install, the engine, the catalog tools, pull requests and tests - is the **[Developer Guide](https://github.com/AstraRocket/docs/DEVELOPER.md)**.

## Testing

### Reporting bugs

Open a GitHub issue with a short, specific title (prefix it with **[Bug]**). Please include:

- What you **expected** to happen, and what happened **instead**.
- The **steps** to reproduce it.
- Your **browser + OS** (e.g. "Chrome 120 on Windows 11") and the **AstraRocket version** (next to the title in the header, or under **Menu → About**).
- If it's tied to a specific design, attach the **`.ork` file** - usually the fastest path to a fix.

A screenshot or screen recording helps a lot.

### Suggesting new features

Open an issue prefixed with **[Feature Request]**. Explain the behavior you'd like and why it matters. 

```bash
cd website
npm install
npm start      # build both languages and serve them - the language toggle works
npm run dev    # English only, with hot reload (Docusaurus serves one locale at a time)
```

If your change affects behavior, or the architecture, that contributors or users should know about, update the relevant page in the same PR (or note it so a maintainer can). The build fails on a broken internal link. A broken anchor only prints a warning, so check the build output for one.

> When you translate a heading, pin it to the English anchor - `## Vuelo (tras una simulación) {#flight-after-a-simulation}`. Otherwise links from pages that are still English break.
