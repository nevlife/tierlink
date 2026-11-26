//! What the operator connects to, kept between runs in ~/.config/tierlink/operator.yaml: the
//! connect screen starts from it and Connect writes it back.

use std::path::PathBuf;

use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Settings {
    /// The server's host name or address.
    pub server: String,
    pub tcp_port: u16,
    pub udp_port: u16,
    pub prefix: String,
    pub robot: String,
    /// Acknowledge the monitor tier here, for a server without fleetd.
    pub ack_monitor: bool,
}

impl Default for Settings {
    fn default() -> Self {
        Settings {
            server: String::new(),
            tcp_port: 7447,
            udp_port: 7447,
            prefix: "scv/r01".into(),
            robot: "r01".into(),
            ack_monitor: false,
        }
    }
}

impl Settings {
    /// A router opens both: reliable messages take TCP and best-effort ones (video, motion) UDP.
    pub fn endpoints(&self) -> Vec<String> {
        vec![
            format!("tcp/{}:{}?rel=1", self.server, self.tcp_port),
            format!("udp/{}:{}?rel=0", self.server, self.udp_port),
        ]
    }

    pub fn path() -> PathBuf {
        let base = std::env::var_os("XDG_CONFIG_HOME")
            .map(PathBuf::from)
            .unwrap_or_else(|| PathBuf::from(std::env::var_os("HOME").unwrap_or_default()).join(".config"));
        base.join("tierlink/operator.yaml")
    }

    /// The saved settings, or the defaults on the first run.
    pub fn load() -> Self {
        std::fs::read_to_string(Self::path()).ok().and_then(|t| serde_yaml::from_str(&t).ok()).unwrap_or_default()
    }

    pub fn save(&self) -> anyhow::Result<()> {
        let path = Self::path();
        if let Some(dir) = path.parent() {
            std::fs::create_dir_all(dir)?;
        }
        std::fs::write(path, serde_yaml::to_string(self)?)?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trips_and_fills_missing_keys() {
        let s = Settings { server: "10.0.0.1".into(), tcp_port: 13437, udp_port: 13438, ..Default::default() };
        assert_eq!(serde_yaml::from_str::<Settings>(&serde_yaml::to_string(&s).unwrap()).unwrap(), s);
        let partial: Settings = serde_yaml::from_str("server: n1\n").unwrap();
        assert_eq!(partial.tcp_port, 7447);
        assert_eq!(s.endpoints(), ["tcp/10.0.0.1:13437?rel=1", "udp/10.0.0.1:13438?rel=0"]);
    }
}
