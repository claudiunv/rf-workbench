//! Human-friendly RF frequency parsing & formatting (`144M`, `146.52MHz`, `7.074m`, `500k`, `2.4G`).

use anyhow::{bail, Result};

pub fn parse_freq_hz(input: &str) -> Result<u64> {
    let s = input.trim().replace('_', "");
    if s.is_empty() {
        bail!("empty frequency value");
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
        .map_err(|_| anyhow::anyhow!("invalid frequency '{input}'"))?;

    if !val.is_finite() || val < 0.0 {
        bail!("frequency must be a non-negative number: '{input}'");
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_ham_frequencies() {
        assert_eq!(parse_freq_hz("144M").unwrap(), 144_000_000);
        assert_eq!(parse_freq_hz("146.52MHz").unwrap(), 146_520_000);
        assert_eq!(parse_freq_hz("7.074m").unwrap(), 7_074_000);
        assert_eq!(parse_freq_hz("475.5k").unwrap(), 475_500);
        assert_eq!(parse_freq_hz("2.4G").unwrap(), 2_400_000_000);
        assert_eq!(parse_freq_hz("100_000").unwrap(), 100_000);
    }
}
