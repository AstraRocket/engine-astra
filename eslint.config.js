// ESLint lints a file with the config nearest to it, so engine-astra's TypeScript takes web's rules from here; the
// plugins and the TypeScript project are web's (web/eslint.config.js).
export { engineAstraConfig as default } from '../web/eslint.config.js';
