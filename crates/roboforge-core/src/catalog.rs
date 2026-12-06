use crate::paths::Home;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};

pub const EMBEDDED: &str = include_str!("catalog.json");

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Conda {
    #[serde(default)]
    pub channels: Vec<String>,
    /// Always installed.
    #[serde(default)]
    pub specs: Vec<String>,
    /// Only when the environment holds a ROS 2 distro. `{ros_distro}` expands.
    #[serde(default)]
    pub with_ros2: Vec<String>,
    #[serde(default)]
    pub with_ros1: Vec<String>,
    /// Only when the environment holds no ROS at all.
    #[serde(default)]
    pub without_ros: Vec<String>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Source {
    pub git: String,
    #[serde(default)]
    pub rev: Option<String>,
    #[serde(default)]
    pub recursive: bool,
    /// Build commands, run once inside the checkout with the env active.
    #[serde(default)]
    pub post: Vec<String>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Component {
    pub id: String,
    pub name: String,
    pub category: String,
    pub version: String,
    #[serde(default)]
    pub summary: String,
    /// At most one component per group may share an environment.
    #[serde(default)]
    pub group: Option<String>,
    /// ROS distro name, set on ROS components only.
    #[serde(default)]
    pub distro: Option<String>,
    #[serde(default)]
    pub ros_version: Option<u8>,
    /// Components naming the same `own_env` share a dedicated environment
    /// instead of joining the project's main one.
    #[serde(default)]
    pub own_env: Option<String>,
    /// Python pin. Ignored when a ROS distro is in the same environment,
    /// because RoboStack decides the Python version there.
    #[serde(default)]
    pub python: Option<String>,
    #[serde(default)]
    pub conda: Option<Conda>,
    /// Each entry is one `pip install` argument list.
    #[serde(default)]
    pub pip: Vec<Vec<String>>,
    #[serde(default)]
    pub source: Option<Source>,
    /// Component ids, or `group:<name>` for "any one member of this group".
    #[serde(default)]
    pub requires: Vec<String>,
    /// Exported on activation. `{sdk}` expands to this component's checkout.
    #[serde(default)]
    pub env: BTreeMap<String, String>,
    #[serde(default)]
    pub notes: String,
    #[serde(default)]
    pub gpu: bool,
    /// Where this ROS distro is installed system-wide (`/opt/ros/<distro>`),
    /// found when the catalog is loaded. Not read from the catalog file.
    #[serde(default, skip_deserializing, skip_serializing_if = "Option::is_none")]
    pub system: Option<String>,
}

/// One ROS distro. A line in `ros_distros` is all a new distro needs: its
/// component, `ros<version>-<name>`, is built from the recipe for its ROS
/// version in `ros_recipes`. A component with that id in `components` wins,
/// for a distro that needs a recipe of its own.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct RosDistro {
    pub name: String,
    pub ros_version: u8,
    /// Shown in the summary; also preferred when picking a default.
    #[serde(default)]
    pub lts: bool,
    /// The distro new projects get when none is asked for and no ROS of
    /// this version is installed on the system.
    #[serde(default)]
    pub default: bool,
    /// Display name; `ROS <version> <Name>` when left out.
    #[serde(default)]
    pub title: Option<String>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Catalog {
    #[serde(default)]
    pub schema: u32,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub ros_distros: Vec<RosDistro>,
    /// Install recipe per ROS version (`"1"`, `"2"`); `{distro}` expands.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub ros_recipes: BTreeMap<String, Conda>,
    pub components: Vec<Component>,
}

/// Where system-wide ROS installs are looked for: `/opt/ros`, plus the
/// colon-separated folders in `ROBOFORGE_ROS_ROOTS` (each holding one folder
/// per distro, like `/opt/ros`).
pub fn system_ros_roots() -> Vec<PathBuf> {
    let mut roots: Vec<PathBuf> = std::env::var("ROBOFORGE_ROS_ROOTS")
        .unwrap_or_default()
        .split(':')
        .filter(|s| !s.is_empty())
        .map(PathBuf::from)
        .collect();
    roots.push(PathBuf::from("/opt/ros"));
    roots
}

/// The ROS version of an install prefix such as `/opt/ros/lyrical`, or None
/// when it is not one. Read from the `ros_environment` hook every distro
/// ships, falling back to telltale folders.
pub fn ros_version_at(prefix: &Path) -> Option<u8> {
    if !prefix.join("setup.bash").is_file() {
        return None;
    }
    let hook = prefix.join("share/ros_environment/environment/1.ros_version.sh");
    if let Ok(text) = std::fs::read_to_string(hook) {
        for line in text.lines() {
            if let Some(v) = line.trim().strip_prefix("export ROS_VERSION=") {
                if let Ok(v) = v.trim_matches(|c| c == '"' || c == '\'').parse() {
                    return Some(v);
                }
            }
        }
    }
    if prefix.join("share/ament_index").is_dir() {
        Some(2)
    } else if prefix.join("share/catkin").is_dir() {
        Some(1)
    } else {
        None
    }
}

fn capitalize(s: &str) -> String {
    let mut c = s.chars();
    c.next().map(|f| f.to_uppercase().chain(c).collect()).unwrap_or_default()
}

fn valid_distro(name: &str) -> bool {
    !name.is_empty() && name.chars().all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '_')
}

impl Catalog {
    /// The built-in catalog, without looking at the system. `load` is the
    /// one to use outside tests.
    pub fn embedded() -> Catalog {
        let mut cat: Catalog = serde_json::from_str(EMBEDDED).expect("embedded catalog is valid JSON");
        cat.expand_ros_distros();
        cat
    }

    /// `<home>/catalog.json` overrides the built-in catalog when present, so
    /// versions and recipes can be changed without rebuilding the IDE.
    pub fn load(home: &Home) -> Result<Catalog, String> {
        let p = home.catalog_override();
        let cat = if p.exists() {
            let text = std::fs::read_to_string(&p).map_err(|e| format!("{}: {e}", p.display()))?;
            serde_json::from_str(&text).map_err(|e| format!("{}: {e}", p.display()))?
        } else {
            Catalog::embedded()
        };
        let mut cat = cat;
        cat.expand_ros_distros();
        cat.detect_system_ros(&system_ros_roots());
        cat.validate()?;
        Ok(cat)
    }

    fn ros_component(&self, d: &RosDistro) -> Component {
        let v = d.ros_version;
        let title = d.title.clone().unwrap_or_else(|| format!("ROS {v} {}", capitalize(&d.name)));
        let conda = self.ros_recipes.get(&v.to_string()).map(|r| {
            let x = |l: &[String]| l.iter().map(|s| s.replace("{distro}", &d.name)).collect::<Vec<_>>();
            Conda { channels: x(&r.channels), specs: x(&r.specs), with_ros2: x(&r.with_ros2), with_ros1: x(&r.with_ros1), without_ros: x(&r.without_ros) }
        });
        Component {
            id: format!("ros{v}-{}", d.name),
            summary: format!("{title} desktop{} via RoboStack.", if d.lts { " (LTS)" } else { "" }),
            name: title,
            category: "ros".into(),
            version: d.name.clone(),
            group: Some("ros".into()),
            distro: Some(d.name.clone()),
            ros_version: Some(v),
            conda,
            ..Default::default()
        }
    }

    /// Turn `ros_distros` into components, placed before the first component
    /// that is not part of the framework itself. Idempotent.
    pub fn expand_ros_distros(&mut self) {
        let made: Vec<Component> = self
            .ros_distros
            .iter()
            .filter(|d| self.get(&format!("ros{}-{}", d.ros_version, d.name)).is_none())
            .map(|d| self.ros_component(d))
            .collect();
        let at = self.components.iter().position(|c| c.category != "framework").unwrap_or(self.components.len());
        self.components.splice(at..at, made);
    }

    /// Mark ROS distros installed under `roots` (see `system_ros_roots`).
    /// A distro the catalog does not know yet gets a component too, so a
    /// newer ROS works the day it is installed.
    pub fn detect_system_ros(&mut self, roots: &[PathBuf]) {
        for root in roots {
            let Ok(dir) = std::fs::read_dir(root) else { continue };
            let mut found: Vec<(String, PathBuf)> = dir
                .flatten()
                .map(|e| (e.file_name().to_string_lossy().to_string(), e.path()))
                .filter(|(n, _)| valid_distro(n))
                .collect();
            found.sort();
            for (name, path) in found {
                let Some(v) = ros_version_at(&path) else { continue };
                let at = path.to_string_lossy().to_string();
                if let Some(c) = self.components.iter_mut().find(|c| c.distro.as_deref() == Some(&name) && c.ros_version == Some(v)) {
                    c.system.get_or_insert(at);
                    continue;
                }
                let d = RosDistro { name: name.clone(), ros_version: v, ..Default::default() };
                let mut c = self.ros_component(&d);
                c.summary = format!("{} found at {at}. Not in the RoboForge catalog yet: the system install is used, and syncing tries RoboStack's robostack-{name} channel.", c.name);
                c.system = Some(at);
                let after = self.components.iter().rposition(|c| c.category == "ros").map_or(0, |i| i + 1);
                self.components.insert(after, c);
                self.ros_distros.push(d);
            }
        }
    }

    /// The ROS components of one ROS version, in catalog order.
    pub fn ros_components(&self, version: u8) -> impl Iterator<Item = &Component> {
        self.components.iter().filter(move |c| c.distro.is_some() && c.ros_version == Some(version))
    }

    /// The ROS distro a new project gets when none is named: the one in
    /// `$ROS_DISTRO` if that is this version, else one installed on the
    /// system (the catalog default if installed, else the newest LTS, else
    /// the newest that is not rolling), else the catalog default.
    pub fn default_ros(&self, version: u8) -> Option<&Component> {
        self.default_ros_with(version, std::env::var("ROS_DISTRO").ok().as_deref())
    }

    /// `default_ros`, with the sourced distro (`$ROS_DISTRO`) given.
    pub fn default_ros_with(&self, version: u8, sourced: Option<&str>) -> Option<&Component> {
        if let Some(d) = sourced {
            if let Some(c) = self.ros_components(version).find(|c| c.distro.as_deref() == Some(d)) {
                return Some(c);
            }
        }
        let flagged = |c: &&Component| {
            self.ros_distros.iter().any(|d| d.default && d.ros_version == version && c.distro.as_deref() == Some(d.name.as_str()))
        };
        let lts = |c: &&Component| self.ros_distros.iter().any(|d| d.lts && c.distro.as_deref() == Some(d.name.as_str()));
        let sys: Vec<&Component> = self.ros_components(version).filter(|c| c.system.is_some()).collect();
        sys.iter().copied().find(flagged)
            .or_else(|| sys.iter().copied().filter(lts).last())
            .or_else(|| sys.iter().copied().filter(|c| c.distro.as_deref() != Some("rolling")).last())
            .or_else(|| sys.first().copied())
            .or_else(|| self.ros_components(version).find(flagged))
            .or_else(|| self.ros_components(version).find(lts))
            .or_else(|| self.ros_components(version).next())
    }

    /// The component id for a ROS distro given as a component id
    /// (`ros2-lyrical`) or a distro name (`lyrical`).
    pub fn ros_id(&self, name: &str) -> Result<String, String> {
        let name = name.trim();
        self.components
            .iter()
            .find(|c| c.distro.is_some() && (c.id == name || c.distro.as_deref() == Some(name)))
            .map(|c| c.id.clone())
            .ok_or_else(|| {
                let known: Vec<&str> = self.components.iter().filter_map(|c| c.distro.as_deref()).collect();
                format!("unknown ROS distro {name:?}; known: {} (install one under /opt/ros, or add it to ros_distros in the catalog)", known.join(", "))
            })
    }

    pub fn get(&self, id: &str) -> Option<&Component> {
        self.components.iter().find(|c| c.id == id)
    }

    pub fn group_members(&self, group: &str) -> Vec<&Component> {
        self.components
            .iter()
            .filter(|c| c.group.as_deref() == Some(group))
            .collect()
    }

    pub fn validate(&self) -> Result<(), String> {
        for d in &self.ros_distros {
            if !valid_distro(&d.name) || !(1..=2).contains(&d.ros_version) {
                return Err(format!("catalog: invalid ROS distro {:?} (ROS {})", d.name, d.ros_version));
            }
        }
        let mut seen = BTreeSet::new();
        for c in &self.components {
            if c.id.is_empty()
                || !c
                    .id
                    .chars()
                    .all(|ch| ch.is_ascii_lowercase() || ch.is_ascii_digit() || "-._".contains(ch))
            {
                return Err(format!("catalog: invalid component id {:?}", c.id));
            }
            if !seen.insert(c.id.clone()) {
                return Err(format!("catalog: duplicate component id {}", c.id));
            }
        }
        for c in &self.components {
            for r in &c.requires {
                if let Some(g) = r.strip_prefix("group:") {
                    if self.group_members(g).is_empty() {
                        return Err(format!("catalog: {} requires empty group {g}", c.id));
                    }
                } else if !seen.contains(r) {
                    return Err(format!("catalog: {} requires unknown component {r}", c.id));
                }
            }
        }
        Ok(())
    }
}
