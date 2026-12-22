//! RF 50-ohm measurement unit conversions and TinySA-compatible formatting
//! (`dBm`, `dBmV`, `dBµV`, `Vrms`, `Vpp`, `Watt`, `RAW`).

use std::fmt;
use std::str::FromStr;

use crate::v1::LevelUnit;

/// Standard 50 Ω RF system reference impedance.
pub const Z0_OHMS: f64 = 50.0;

/// `30 + 10 * log10(50)` = `+46.98970004336019` (`0 dBm` into 50 Ω in `dBmV`).
pub const DBM_TO_DBMV_OFFSET: f64 = 46.989_700_043_360_19;

/// `90 + 10 * log10(50)` = `+106.98970004336019` (`0 dBm` into 50 Ω in `dBµV`).
pub const DBM_TO_DBUV_OFFSET: f64 = 106.989_700_043_360_19;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum DisplayUnit {
    #[default]
    Dbm,
    Dbmv,
    Dbuv,
    Vrms,
    Vpp,
    Watt,
    Raw,
}

impl DisplayUnit {
    pub const ALL: [DisplayUnit; 7] = [
        DisplayUnit::Dbm,
        DisplayUnit::Dbmv,
        DisplayUnit::Dbuv,
        DisplayUnit::Vrms,
        DisplayUnit::Vpp,
        DisplayUnit::Watt,
        DisplayUnit::Raw,
    ];

    /// Short UI/display label matching TinySA menus.
    pub fn label(self) -> &'static str {
        match self {
            Self::Dbm => "dBm",
            Self::Dbmv => "dBmV",
            Self::Dbuv => "dBµV",
            Self::Vrms => "Vrms",
            Self::Vpp => "Vpp",
            Self::Watt => "Watt",
            Self::Raw => "RAW",
        }
    }

    /// Exact command argument accepted by TinySA's `trace <unit>` console command.
    pub fn tinysa_trace_word(self) -> &'static str {
        match self {
            Self::Dbm => "dBm",
            Self::Dbmv => "dBmV",
            Self::Dbuv => "dBuV",
            Self::Vrms => "V",
            Self::Vpp => "Vpp",
            Self::Watt => "W",
            Self::Raw => "RAW",
        }
    }

    /// True if the unit represents a linear physical quantity (`Vrms`, `Vpp`, `Watt`)
    /// rather than a logarithmic dB scale.
    pub fn is_linear(self) -> bool {
        matches!(self, Self::Vrms | Self::Vpp | Self::Watt)
    }

    pub fn to_proto(self) -> LevelUnit {
        match self {
            Self::Dbm => LevelUnit::Dbm,
            Self::Dbmv => LevelUnit::Dbmv,
            Self::Dbuv => LevelUnit::Dbuv,
            Self::Vrms => LevelUnit::Vrms,
            Self::Vpp => LevelUnit::Vpp,
            Self::Watt => LevelUnit::Watt,
            Self::Raw => LevelUnit::Raw,
        }
    }

    pub fn from_proto(u: LevelUnit) -> Self {
        match u {
            LevelUnit::Unspecified | LevelUnit::Dbm => Self::Dbm,
            LevelUnit::Dbmv => Self::Dbmv,
            LevelUnit::Dbuv => Self::Dbuv,
            LevelUnit::Vrms => Self::Vrms,
            LevelUnit::Vpp => Self::Vpp,
            LevelUnit::Watt => Self::Watt,
            LevelUnit::Raw => Self::Raw,
        }
    }

    /// Convert a `dBm` value (or raw detector level when `self == Raw`) into this unit's base numeric value
    /// (`dBm`, `dBmV`, `dBµV`, Volts RMS, Volts peak-to-peak, Watts, or RAW).
    pub fn convert_from_dbm(self, dbm: f64) -> f64 {
        match self {
            Self::Dbm | Self::Raw => dbm,
            Self::Dbmv => dbm + DBM_TO_DBMV_OFFSET,
            Self::Dbuv => dbm + DBM_TO_DBUV_OFFSET,
            Self::Vrms => dbm_to_vrms(dbm),
            Self::Vpp => dbm_to_vpp(dbm),
            Self::Watt => dbm_to_watts(dbm),
        }
    }

    /// Convert a numeric value in this unit's base quantity back to `dBm`.
    pub fn convert_to_dbm(self, val: f64) -> f64 {
        match self {
            Self::Dbm | Self::Raw => val,
            Self::Dbmv => val - DBM_TO_DBMV_OFFSET,
            Self::Dbuv => val - DBM_TO_DBUV_OFFSET,
            Self::Vrms => {
                if val <= 0.0 {
                    -200.0
                } else {
                    20.0 * (val / Z0_OHMS.sqrt()).log10() + 30.0
                }
            }
            Self::Vpp => {
                let vrms = val / (2.0 * std::f64::consts::SQRT_2);
                Self::Vrms.convert_to_dbm(vrms)
            }
            Self::Watt => {
                if val <= 0.0 {
                    -200.0
                } else {
                    10.0 * (val * 1000.0).log10()
                }
            }
        }
    }

    /// Format a `dBm` value into a human-friendly readout with automatic SI prefixes for linear units.
    pub fn format_dbm(self, dbm: f64) -> String {
        match self {
            Self::Dbm => format!("{dbm:.2} dBm"),
            Self::Dbmv => format!("{:.2} dBmV", dbm + DBM_TO_DBMV_OFFSET),
            Self::Dbuv => format!("{:.2} dBµV", dbm + DBM_TO_DBUV_OFFSET),
            Self::Raw => format!("{dbm:.2} RAW"),
            Self::Vrms => format_si(dbm_to_vrms(dbm), "Vrms"),
            Self::Vpp => format_si(dbm_to_vpp(dbm), "Vpp"),
            Self::Watt => format_si_power(dbm_to_watts(dbm)),
        }
    }

    /// Choose an SI multiplier and Y-axis label for plotting traces so linear units display clean axis numbers
    /// (e.g. `(1e6, "Level (µVrms)")` or `(1e12, "Level (pW)")`).
    pub fn plot_axis_scaling(self, reference_peak_dbm: f64) -> (f64, String) {
        if !self.is_linear() {
            return (1.0, format!("Level ({})", self.label()));
        }

        let base_peak = self.convert_from_dbm(reference_peak_dbm).abs();
        match self {
            Self::Vrms | Self::Vpp => {
                let suffix = self.label();
                if base_peak >= 0.5 {
                    (1.0, format!("Level ({suffix})"))
                } else if base_peak >= 0.5e-3 {
                    (1e3, format!("Level (m{suffix})"))
                } else if base_peak >= 0.5e-6 {
                    (1e6, format!("Level (µ{suffix})"))
                } else {
                    (1e9, format!("Level (n{suffix})"))
                }
            }
            Self::Watt => {
                if base_peak >= 0.5 {
                    (1.0, "Level (W)".into())
                } else if base_peak >= 0.5e-3 {
                    (1e3, "Level (mW)".into())
                } else if base_peak >= 0.5e-6 {
                    (1e6, "Level (µW)".into())
                } else if base_peak >= 0.5e-9 {
                    (1e9, "Level (nW)".into())
                } else if base_peak >= 0.5e-12 {
                    (1e12, "Level (pW)".into())
                } else {
                    (1e15, "Level (fW)".into())
                }
            }
            _ => unreachable!(),
        }
    }
}

impl fmt::Display for DisplayUnit {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.label())
    }
}

impl FromStr for DisplayUnit {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        match s.trim().to_ascii_lowercase().as_str() {
            "dbm" => Ok(Self::Dbm),
            "dbmv" => Ok(Self::Dbmv),
            "dbuv" | "dbmuv" | "dbµv" => Ok(Self::Dbuv),
            "vrms" | "v" | "volt" | "volts" => Ok(Self::Vrms),
            "vpp" => Ok(Self::Vpp),
            "w" | "watt" | "watts" => Ok(Self::Watt),
            "raw" => Ok(Self::Raw),
            other => Err(format!(
                "unknown unit '{other}' (expected: dBm, dBmV, dBuV/dBmuV, Vrms, Vpp, Watt, RAW)"
            )),
        }
    }
}

pub fn dbm_to_watts(dbm: f64) -> f64 {
    10.0_f64.powf(dbm / 10.0) * 1e-3
}

pub fn watts_to_dbm(watts: f64) -> f64 {
    if watts <= 0.0 {
        -200.0
    } else {
        10.0 * (watts * 1e3).log10()
    }
}

pub fn dbm_to_vrms(dbm: f64) -> f64 {
    10.0_f64.powf((dbm - 30.0) / 20.0) * Z0_OHMS.sqrt()
}

pub fn dbm_to_vpp(dbm: f64) -> f64 {
    2.0 * std::f64::consts::SQRT_2 * dbm_to_vrms(dbm)
}

fn format_si(val: f64, unit_suffix: &str) -> String {
    let a = val.abs();
    if a >= 1.0 {
        format!("{val:.4} {unit_suffix}")
    } else if a >= 1e-3 {
        format!("{:.3} m{unit_suffix}", val * 1e3)
    } else if a >= 1e-6 {
        format!("{:.3} µ{unit_suffix}", val * 1e6)
    } else if a >= 1e-9 {
        format!("{:.3} n{unit_suffix}", val * 1e9)
    } else {
        format!("{:.3} p{unit_suffix}", val * 1e12)
    }
}

fn format_si_power(watts: f64) -> String {
    let a = watts.abs();
    if a >= 1.0 {
        format!("{watts:.4} W")
    } else if a >= 1e-3 {
        format!("{:.3} mW", watts * 1e3)
    } else if a >= 1e-6 {
        format!("{:.3} µW", watts * 1e6)
    } else if a >= 1e-9 {
        format!("{:.3} nW", watts * 1e9)
    } else if a >= 1e-12 {
        format!("{:.3} pW", watts * 1e12)
    } else {
        format!("{:.3} fW", watts * 1e15)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn verifies_50_ohm_rf_unit_conversions() {
        // 0 dBm = 1 mW = 223.6068 mVrms = 632.4555 mVpp = 46.9897 dBmV = 106.9897 dBµV
        assert!((DisplayUnit::Watt.convert_from_dbm(0.0) - 1e-3).abs() < 1e-12);
        assert!((DisplayUnit::Vrms.convert_from_dbm(0.0) - 0.223_606_797_7).abs() < 1e-7);
        assert!((DisplayUnit::Vpp.convert_from_dbm(0.0) - 0.632_455_532_0).abs() < 1e-7);
        assert!((DisplayUnit::Dbmv.convert_from_dbm(0.0) - 46.989_700).abs() < 1e-5);
        assert!((DisplayUnit::Dbuv.convert_from_dbm(0.0) - 106.989_700).abs() < 1e-5);

        // Amateur Radio S9 on HF (-73 dBm) ≈ 33.99 dBµV ≈ 50.06 µVrms
        let s9_vrms = DisplayUnit::Vrms.convert_from_dbm(-73.0);
        assert!((s9_vrms * 1e6 - 50.059).abs() < 0.05);

        // Roundtrip checks
        for u in DisplayUnit::ALL {
            let v = u.convert_from_dbm(-37.5);
            let back = u.convert_to_dbm(v);
            assert!((back - (-37.5)).abs() < 1e-6, "failed roundtrip for {u:?}");
        }
    }

    #[test]
    fn parses_all_unit_aliases() {
        assert_eq!("dBm".parse::<DisplayUnit>().unwrap(), DisplayUnit::Dbm);
        assert_eq!("dBmV".parse::<DisplayUnit>().unwrap(), DisplayUnit::Dbmv);
        assert_eq!("dBmuV".parse::<DisplayUnit>().unwrap(), DisplayUnit::Dbuv);
        assert_eq!("dBuV".parse::<DisplayUnit>().unwrap(), DisplayUnit::Dbuv);
        assert_eq!("Vrms".parse::<DisplayUnit>().unwrap(), DisplayUnit::Vrms);
        assert_eq!("Vpp".parse::<DisplayUnit>().unwrap(), DisplayUnit::Vpp);
        assert_eq!("Watt".parse::<DisplayUnit>().unwrap(), DisplayUnit::Watt);
        assert_eq!("RAW".parse::<DisplayUnit>().unwrap(), DisplayUnit::Raw);
    }
}
