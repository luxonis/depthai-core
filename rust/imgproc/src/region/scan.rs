const ONES: u64 = 0x0101_0101_0101_0101;

#[inline(always)]
fn word(row: &[u8], at: usize, v: u8) -> u64 {
    u64::from_le_bytes(row[at..at + 8].try_into().unwrap()) ^ (ONES * v as u64)
}

#[inline(always)]
pub fn find_eq(row: &[u8], mut from: usize, v: u8) -> usize {
    while from + 8 <= row.len() {
        let x = word(row, from, v);
        let zero = x.wrapping_sub(ONES) & !x & (ONES << 7);
        if zero != 0 {
            return from + (zero.trailing_zeros() / 8) as usize;
        }
        from += 8;
    }
    row[from..].iter().position(|&p| p == v).map_or(row.len(), |i| from + i)
}

#[inline(always)]
pub fn find_ne(row: &[u8], mut from: usize, v: u8) -> usize {
    while from + 8 <= row.len() {
        let x = word(row, from, v);
        if x != 0 {
            return from + (x.trailing_zeros() / 8) as usize;
        }
        from += 8;
    }
    while from < row.len() && row[from] == v {
        from += 1;
    }
    from
}

#[inline(always)]
pub fn run_left(row: &[u8], to: usize, v: u8) -> usize {
    let mut n = 0;
    while n + 8 <= to {
        let x = word(row, to - n - 8, v);
        if x != 0 {
            return n + (x.leading_zeros() / 8) as usize;
        }
        n += 8;
    }
    n + row[..to - n].iter().rev().take_while(|&&p| p == v).count()
}

#[inline(always)]
pub fn nonzero_runs(row: &[u8]) -> impl Iterator<Item = (usize, usize)> + '_ {
    let mut x = 0;
    std::iter::from_fn(move || {
        x = find_ne(row, x, 0);
        (x < row.len()).then(|| {
            let start = x;
            x = find_eq(row, x, 0);
            (start, x)
        })
    })
}
