//! logging/WarningSet as the static analysis fills it: insertion order, and a warning already present (same kind, same
//! source parts) is not added again. The engine's translator is a bare DebugTranslator, so a warning's text is its key
//! in brackets, then the sources' names (Message.addSourcesToMessageText).
use crate::front::tree::{Id, Tree};

/// One warning: its key (DISCONTINUITY, THICK_FIN, ...) and its source parts. None is a warning added with no sources,
/// which differs from an empty list only in name.
#[derive(Clone, Debug, PartialEq)]
pub struct Warning {
    pub key: &'static str,
    pub sources: Option<Vec<Id>>,
}

/// Message.addSourcesToMessageText: the text, then the sources' names in quotes.
pub fn with_sources(t: &Tree, text: &str, sources: Option<&[Id]>) -> String {
    match sources {
        Some(s) if !s.is_empty() => {
            let names: Vec<String> = s
                .iter()
                .map(|&c| format!("\"{}\"", t.nodes[c].b.name))
                .collect();
            format!("{text}:  {}", names.join(", "))
        }
        _ => text.to_string(),
    }
}

impl Warning {
    /// A warning's toString: its key in brackets, then its sources.
    pub fn text(&self, t: &Tree) -> String {
        with_sources(
            t,
            &format!("[Warning.{}]", self.key),
            self.sources.as_deref(),
        )
    }

    /// The Warning constant's priority: SUPERSONIC's is NORMAL, every other one these keys name LOW.
    pub fn priority(&self) -> &'static str {
        if self.key == "SUPERSONIC" {
            "NORMAL"
        } else {
            "LOW"
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct WarningSet {
    items: Vec<Warning>,
}

impl WarningSet {
    pub fn add(&mut self, key: &'static str, sources: &[Id]) {
        self.add_warning(Warning {
            key,
            sources: Some(sources.to_vec()),
        });
    }

    /// add(E m) with no sources: PARALLEL_FINS and SUPERSONIC are added this way.
    pub fn add_unsourced(&mut self, key: &'static str) {
        self.add_warning(Warning { key, sources: None });
    }

    pub fn add_all(&mut self, other: &WarningSet) {
        for w in &other.items {
            self.add_warning(w.clone());
        }
    }

    fn add_warning(&mut self, w: Warning) {
        if !self.items.contains(&w) {
            self.items.push(w);
        }
    }

    pub fn len(&self) -> usize {
        self.items.len()
    }

    pub fn is_empty(&self) -> bool {
        self.items.is_empty()
    }

    /// The warnings in the order they were added.
    pub fn list(&self) -> &[Warning] {
        &self.items
    }

    pub fn texts(&self, t: &Tree) -> Vec<String> {
        self.items.iter().map(|w| w.text(t)).collect()
    }
}

/// Every distinct warning a flight's stage sets can raise, numbered for the kernel (ModelWarning.id).
#[derive(Clone, Debug, Default)]
pub struct FlightWarningList {
    items: Vec<Warning>,
}

impl FlightWarningList {
    /// The warning's row, added the first time it is seen.
    pub fn id(&mut self, w: &Warning) -> usize {
        if let Some(at) = self.items.iter().position(|have| have == w) {
            return at;
        }
        self.items.push(w.clone());
        self.items.len() - 1
    }

    pub fn at(&self, id: usize) -> Result<&Warning, String> {
        self.items
            .get(id)
            .ok_or_else(|| format!("no listed warning {id}"))
    }
}
