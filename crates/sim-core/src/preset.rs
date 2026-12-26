//! TOML presets with mandatory units.
//!
//! Every dimensional value is a string `"<number> <unit>"` parsed by [`crate::units::parse_quantity`];
//! a bare number is refused for a dimensional quantity. Dimensionless values (counts, ratios) are
//! plain TOML numbers. After parsing, everything is SI.

use crate::tf;
use crate::units::{parse_quantity, Dim, UnitError};
use serde::Deserialize;
use std::collections::BTreeMap;

/// Error while loading a preset.
#[derive(Debug, thiserror::Error)]
pub enum PresetError {
    /// TOML syntax or structure error.
    #[error("{}", tf!("TOML error: {e}", e = .0))]
    Toml(#[from] toml::de::Error),
    /// A key is missing.
    #[error("{}", tf!("missing key '{k}'", k = .0))]
    Missing(String),
    /// A value has the wrong type or unit.
    #[error("{}", tf!("key '{key}': {source}", key = .key, source = .source))]
    Unit {
        /// Full key path.
        key: String,
        /// Underlying unit error.
        source: UnitError,
    },
    /// Value of the wrong TOML type.
    #[error("{}", tf!("key '{k}': wrong value type", k = .0))]
    Type(String),
    /// Value outside its allowed range or invalid choice.
    #[error("{}", tf!("key '{key}': {msg}", key = .key, msg = .msg))]
    Invalid {
        /// Full key path.
        key: String,
        /// Explanation.
        msg: String,
    },
}

/// A parsed TOML table with unit-aware accessors.
#[derive(Debug, Clone, Deserialize)]
#[serde(transparent)]
pub struct Table(BTreeMap<String, toml::Value>);

impl Table {
    /// Parses a TOML document.
    pub fn parse(text: &str) -> Result<Self, PresetError> {
        Ok(toml::from_str(text)?)
    }

    fn get(&self, path: &str) -> Option<&toml::Value> {
        let mut parts = path.split('.');
        let mut cur = self.0.get(parts.next()?)?;
        for p in parts {
            cur = cur.get(p)?;
        }
        Some(cur)
    }

    /// True if the key exists.
    pub fn has(&self, path: &str) -> bool {
        self.get(path).is_some()
    }

    /// Dimensional value in SI units (`"86 mm"` → 0.086).
    pub fn quantity(&self, path: &str, dim: Dim) -> Result<f64, PresetError> {
        match self.get(path) {
            None => Err(PresetError::Missing(path.into())),
            Some(toml::Value::String(s)) => {
                parse_quantity(s, dim).map_err(|source| PresetError::Unit { key: path.into(), source })
            }
            Some(toml::Value::Float(x)) if dim == Dim::Ratio => Ok(*x),
            Some(toml::Value::Integer(i)) if dim == Dim::Ratio => Ok(*i as f64),
            Some(_) => Err(PresetError::Unit { key: path.into(), source: UnitError::Malformed(format!("{:?}", self.get(path))) }),
        }
    }

    /// Optional dimensional value with a default (already SI).
    pub fn quantity_or(&self, path: &str, dim: Dim, default_si: f64) -> Result<f64, PresetError> {
        if self.has(path) { self.quantity(path, dim) } else { Ok(default_si) }
    }

    /// Plain number (dimensionless).
    pub fn number(&self, path: &str) -> Result<f64, PresetError> {
        self.quantity(path, Dim::Ratio)
    }

    /// Optional plain number with a default.
    pub fn number_or(&self, path: &str, default: f64) -> Result<f64, PresetError> {
        if self.has(path) { self.number(path) } else { Ok(default) }
    }

    /// Non-negative integer count within `[min, max]`.
    pub fn count(&self, path: &str, min: usize, max: usize) -> Result<usize, PresetError> {
        match self.get(path) {
            None => Err(PresetError::Missing(path.into())),
            Some(toml::Value::Integer(i)) if *i >= min as i64 && *i <= max as i64 => Ok(*i as usize),
            Some(toml::Value::Integer(i)) => {
                Err(PresetError::Invalid { key: path.into(), msg: tf!("{i} outside [{min}, {max}]") })
            }
            Some(_) => Err(PresetError::Type(path.into())),
        }
    }

    /// String choice among `allowed`.
    pub fn choice(&self, path: &str, allowed: &[&str]) -> Result<String, PresetError> {
        match self.get(path) {
            None => Err(PresetError::Missing(path.into())),
            Some(toml::Value::String(s)) if allowed.contains(&s.as_str()) => Ok(s.clone()),
            Some(toml::Value::String(s)) => {
                Err(PresetError::Invalid { key: path.into(), msg: tf!("'{s}' is not one of {allowed:?}") })
            }
            Some(_) => Err(PresetError::Type(path.into())),
        }
    }

    /// Optional string choice with a default.
    pub fn choice_or(&self, path: &str, allowed: &[&str], default: &str) -> Result<String, PresetError> {
        if self.has(path) { self.choice(path, allowed) } else { Ok(default.into()) }
    }

    /// Boolean value.
    pub fn boolean(&self, path: &str) -> Result<bool, PresetError> {
        match self.get(path) {
            Some(toml::Value::Boolean(b)) => Ok(*b),
            None => Err(PresetError::Missing(path.into())),
            Some(_) => Err(PresetError::Type(path.into())),
        }
    }

    /// Array of tables (`[[name]]` sections); empty if the key is absent.
    pub fn tables(&self, path: &str) -> Result<Vec<Table>, PresetError> {
        match self.get(path) {
            None => Ok(Vec::new()),
            Some(toml::Value::Array(items)) => items
                .iter()
                .map(|v| match v {
                    toml::Value::Table(m) => Ok(Table(m.iter().map(|(k, v)| (k.clone(), v.clone())).collect())),
                    _ => Err(PresetError::Type(path.into())),
                })
                .collect(),
            Some(_) => Err(PresetError::Type(path.into())),
        }
    }

    /// Array of strings.
    pub fn strings(&self, path: &str) -> Result<Vec<String>, PresetError> {
        match self.get(path) {
            None => Err(PresetError::Missing(path.into())),
            Some(toml::Value::Array(items)) => items
                .iter()
                .map(|v| v.as_str().map(str::to_owned).ok_or_else(|| PresetError::Type(path.into())))
                .collect(),
            Some(_) => Err(PresetError::Type(path.into())),
        }
    }

    /// Array of numbers (integers accepted).
    pub fn numbers(&self, path: &str) -> Result<Vec<f64>, PresetError> {
        match self.get(path) {
            None => Err(PresetError::Missing(path.into())),
            Some(toml::Value::Array(items)) => items
                .iter()
                .map(|v| match v {
                    toml::Value::Integer(i) => Ok(*i as f64),
                    toml::Value::Float(x) => Ok(*x),
                    _ => Err(PresetError::Type(path.into())),
                })
                .collect(),
            Some(_) => Err(PresetError::Type(path.into())),
        }
    }

    /// Array of rows of numbers.
    pub fn rows(&self, path: &str) -> Result<Vec<Vec<f64>>, PresetError> {
        let number = |v: &toml::Value| match v {
            toml::Value::Integer(i) => Some(*i as f64),
            toml::Value::Float(x) => Some(*x),
            _ => None,
        };
        match self.get(path) {
            None => Err(PresetError::Missing(path.into())),
            Some(toml::Value::Array(rows)) => rows
                .iter()
                .map(|r| r.as_array().and_then(|r| r.iter().map(number).collect::<Option<Vec<f64>>>()).ok_or_else(|| PresetError::Type(path.into())))
                .collect(),
            Some(_) => Err(PresetError::Type(path.into())),
        }
    }

    /// Free string.
    pub fn string(&self, path: &str) -> Result<String, PresetError> {
        match self.get(path) {
            Some(toml::Value::String(s)) => Ok(s.clone()),
            None => Err(PresetError::Missing(path.into())),
            Some(_) => Err(PresetError::Type(path.into())),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn units_are_mandatory() {
        let t = Table::parse("[geometry]\nbore = \"86 mm\"\nstroke = 86\nn = 4\n").unwrap();
        assert!((t.quantity("geometry.bore", Dim::Length).unwrap() - 0.086).abs() < 1e-15);
        assert!(t.quantity("geometry.stroke", Dim::Length).is_err());
        assert_eq!(t.count("geometry.n", 1, 5).unwrap(), 4);
        assert!(t.count("geometry.n", 1, 3).is_err());
        assert!(matches!(t.quantity("geometry.rod", Dim::Length), Err(PresetError::Missing(_))));
    }
}
