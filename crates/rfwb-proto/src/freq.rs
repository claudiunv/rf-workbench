//! Human-friendly RF frequency parsing & formatting (`144M`, `146.52MHz`, `7.074m`, `500k`, `2.4G`).

use thiserror::Error;

#[derive(Debug, Error)]
pub enum FreqParseError {
    #[error("empty frequency value")]
    Empty,
    #[error("invalid frequency '{0}'")]
    Invalid(String),
}

pub fn parse_freq_hz(input: &str) -> Result<u64, FreqParseError> {
    let s = input.trim().replace('_', "");
    if s.is_empty() {
        return Err(FreqParseError::Empty);
    }

    let s_no_hz = s
        .strip_suffix("Hz")
        .or_else(|| s.strip_suffix("hz"))
        .or_else(|| s.strip_suffix("HZ"))
        .unwrap_or(&s)
        .trim();

    let (num_part, mult) = if let Some(v) = s_no_hz.strip_suffix(['G', 'g']) {
        (v, 1_000_000_000.0_f64)
    } else if let Some(v) = s_no_hz.strip_suffix(['M', 'm']) {
        (v, 1_000_000.0_f64)
    } else if let Some(v) = s_no_hz.strip_suffix(['K', 'k']) {
        (v, 1_000.0_f64)
    } else {
        (s_no_hz, 1.0_f64)
    };

    let val: f64 = num_part
        .trim()
        .parse()
        .map_err(|_| FreqParseError::Invalid(input.to_string()))?;

    if !val.is_finite() || val < 0.0 {
        return Err(FreqParseError::Invalid(input.to_string()));
    }

    Ok((val * mult).round() as u64)
}

pub fn format_freq_hz(hz: u64) -> String {
    if hz >= 1_000_000_000 {
        format!("{:.6} GHz", (hz as f64) / 1_000_000_000.0)
    } else if hz >= 1_000_000 {
        format!("{:.6} MHz", (hz as f64) / 1_000_000.0)
    } else if hz >= 1_000 {
        format!("{:.3} kHz", (hz as f64) / 1_000.0)
    } else {
        format!("{hz} Hz")
    }
}

/// Compact display string suitable for GUI input fields (e.g. `145.5M`, `14M`, `475k`).
pub fn format_freq_compact(hz: u64) -> String {
    if hz >= 1_000_000_000 && hz % 1_000 == 0 {
        let ghz = (hz as f64) / 1_000_000_000.0;
        format!("{}G", trim_float(ghz, 6))
    } else if hz >= 1_000_000 {
        let mhz = (hz as f64) / 1_000_000.0;
        format!("{}M", trim_float(mhz, 6))
    } else if hz >= 1_000 {
        let khz = (hz as f64) / 1_000.0;
        format!("{}k", trim_float(khz, 3))
    } else {
        format!("{hz}")
    }
}

fn trim_float(val: f64, decimals: usize) -> String {
    let s = format!("{val:.decimals$}");
    let s = s.trim_end_matches('0');
    let s = s.trim_end_matches('.');
    s.to_string()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_and_formats_ham_frequencies() {
        assert_eq!(parse_freq_hz("144M").unwrap(), 144_000_000);
        assert_eq!(parse_freq_hz("146.52MHz").unwrap(), 146_520_000);
        assert_eq!(parse_freq_hz("7.074m").unwrap(), 7_074_000);
        assert_eq!(parse_freq_hz("475.5k").unwrap(), 475_500);
        assert_eq!(parse_freq_hz("2.4G").unwrap(), 2_400_000_000);
        assert_eq!(format_freq_compact(145_500_000), "145.5M");
        assert_eq!(format_freq_compact(14_000_000), "14M");
    }
}
