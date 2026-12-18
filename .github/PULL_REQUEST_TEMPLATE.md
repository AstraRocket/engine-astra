<!-- Keep this pull request to one bug or feature. -->

## What this changes

<!-- What changes in astra's results or behavior, in plain language. -->

<!-- "Fixes #123" closes that issue when this is merged. For an issue in another repository:
     Fixes AstraRocket/simulator#123 -->
Fixes #

## Why

<!-- What caused the problem, or what the change adds. For a port, the OpenRocket class and method it follows. -->

## How

<!-- How you fixed or built it. -->

## Testing

<!-- What you ran, and how the result compares with OpenRocket. -->

## What isn't tested yet

<!-- What you didn't or couldn't test. "Nothing" is a fine answer. -->

---

- [ ] `npm run check` passes (rustfmt, clippy and the tests)
- [ ] `npm run build` writes `dist/astra-kernel.wasm`
- [ ] The goldens are byte-identical, or this is a documented result change
- [ ] Ported code follows the Java, operation order included
- [ ] Any new difference from OpenRocket is in `DIVERGENCE.md`, with its bound and the test that measures it
