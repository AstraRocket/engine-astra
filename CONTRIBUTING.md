# Contributing to engine-astra

engine-astra is astra, AstraRocket's own flight engine: a Rust kernel built to `astra-kernel.wasm` and published in a GitHub release. Code, bug reports and measurements are welcome.

By participating you agree to our **[Code of Conduct](CODE_OF_CONDUCT.md)**. Contributions are licensed under the repo's [LICENSE](LICENSE) (GPL-3.0).

- **Report a bug or request a feature**: open a [GitHub issue](https://github.com/AstraRocket/engine-astra/issues/new/choose). For a wrong result, include the design (a `.ork` file or the design JSON), the flight options and what OpenRocket gives for the same flight.
- **Ask a question**: join our [Discord server](https://discord.gg/yKDnzj6XZV).
- **Found it in the AstraRocket app?** **Report a Bug** in the app's menu saves a bug report file with the engine's version. Attach it to the issue, with the design's `.ork` file, which it saves alongside unless you untick **Also save the open design (.ork)**.
- **Pull requests**: the pull request template lists what to check before you open one.
- **Take an issue**: comment on it first so two people don't duplicate effort.
- **Build, test and release**: [README.md](README.md#build), with the tests and goldens under [Tests and saved answers](README.md#tests-and-saved-answers).
- **Before a change counts as done**: [README.md](README.md#before-a-change-counts-as-done). `npm run check` must pass, and the goldens stay byte-identical unless the change is a documented result change.
- **Policies**: [README.md](README.md#policies). Follow the Java, operation order included; keep the math deterministic; never panic on input; record every measured difference.
- **Differences from OpenRocket**: each one goes in [DIVERGENCE.md](DIVERGENCE.md), with what it is, why, what it affects and its measured bound.
- **History of the front end's port to Rust**: [PORT.md](PORT.md).
