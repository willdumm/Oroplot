//! Times as files write them, `2026-07-04T18:03:22Z`, and as milliseconds since 1970.

const DAY: i64 = 86_400_000;

pub fn parse(text: &str) -> Option<i64> {
    let (date, clock) = text.trim().split_once(['T', 't', ' ']).unwrap_or((text.trim(), "0:0"));
    let mut numbers = date.splitn(3, '-').map(|n| n.parse::<i64>().ok());
    let (y, m, d) = (numbers.next()??, numbers.next()??, numbers.next()??);
    if !(0..=9999).contains(&y) || !(1..=12).contains(&m) || !(1..=31).contains(&d) {
        return None;
    }
    let (clock, zone) = match clock.find(['Z', 'z', '+', '-']) {
        Some(i) => (&clock[..i], clock[i..].trim_start_matches(['Z', 'z'])),
        None => (clock, ""),
    };
    // Without a zone it should be UTC too.
    let digits: String = zone.chars().filter(char::is_ascii_digit).collect();
    let part = |r: std::ops::Range<usize>| digits.get(r).map_or(Some(0), |n| n.parse::<i64>().ok());
    let ahead = (part(0..2)? * 60 + part(2..4)?) * if zone.starts_with('-') { -1 } else { 1 };
    let mut parts = clock.splitn(3, ':');
    let (h, min) = (parts.next()?.parse::<i64>().ok()?, parts.next()?.parse::<i64>().ok()?);
    let s = parts.next().map_or(Some(0.0), |s| s.parse::<f64>().ok())?;
    if !(0..=24).contains(&h) || !(0..60).contains(&min) || !(0.0..61.0).contains(&s) {
        return None;
    }
    // Days by Howard Hinnant's method: years from March on, in cycles of 400.
    let (year, month) = (if m > 2 { y } else { y - 1 }, (m + 9) % 12);
    let (cycle, of) = (year.div_euclid(400), year.rem_euclid(400));
    let days = cycle * 146_097 + of * 365 + of / 4 - of / 100 + (153 * month + 2) / 5 + d - 1 - 719_468;
    Some(days * DAY + (h * 60 + min - ahead) * 60_000 + (s * 1000.0).round() as i64)
}

pub fn text(ms: i64) -> String {
    let (days, rest) = (ms.div_euclid(DAY) + 719_468, ms.rem_euclid(DAY));
    let (cycle, of) = (days.div_euclid(146_097), days.rem_euclid(146_097));
    let year = (of - of / 1460 + of / 36_524 - of / 146_096) / 365;
    let day = of - (365 * year + year / 4 - year / 100);
    let month = (5 * day + 2) / 153;
    let (d, m) = (day - (153 * month + 2) / 5 + 1, (month + 2) % 12 + 1);
    let y = cycle * 400 + year + i64::from(m <= 2);
    let (s, part) = (rest / 1000, rest % 1000);
    let part = if part == 0 { String::new() } else { format!(".{part:03}") };
    format!("{y:04}-{m:02}-{d:02}T{:02}:{:02}:{:02}{part}Z", s / 3600, s / 60 % 60, s % 60)
}
