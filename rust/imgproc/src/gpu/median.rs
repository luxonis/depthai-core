use super::memory::{Bound, Dir};
use super::runtime::{Arg, Ctx, Family};
use super::{gpu_call, test_view, with_chain};
use crate::abi::{export, header, no_overlap, require, DaiImage, Elem, Error, Result};

const LANES: i32 = 4;
const ROWS: usize = 8;

pub static FAMILY: Family = Family::new(
    "median",
    concat!(
        "#define CAT_(a, b) a##b\n#define CAT(a, b) CAT_(a, b)\n#define T ushort\n#define R 8\n",
        "#define TV ushort4\n#define TW ushort8\n#define V 4\n#define NAME med_inner\n",
        include_str!("cl/median.cl"),
        "#undef TV\n#undef V\n#undef NAME\n#define TV ushort\n#define V 1\n#define NAME med_edge\n",
        include_str!("cl/median.cl")
    ),
    probe,
);

fn interior(w: i32) -> (i32, i32) {
    let last = w - 1 - 5;
    if last < LANES {
        (0, 0)
    } else {
        (LANES, (last - LANES) / LANES + 1)
    }
}

pub fn enqueue(c: &mut Ctx, sb: Bound, db: Bound, (w, h): (i32, i32), ksize: i32) -> Result {
    let (inner, edge) = if ksize == 3 { ("med_inner_3", "med_edge_3") } else { ("med_inner_5", "med_edge_5") };
    let (xs, n) = interior(w);
    let (xa, xc) = if n > 0 { (xs, xs + n * LANES) } else { (w, w) };
    let nb = xa + (w - xc);
    let rows = (h as usize).div_ceil(ROWS);
    let args = |xs: i32, n: i32, xc: i32| {
        [
            Arg::Mem(sb.mem),
            Arg::I32(sb.off),
            Arg::I32(sb.stride),
            Arg::Mem(db.mem),
            Arg::I32(db.off),
            Arg::I32(db.stride),
            Arg::I32(w),
            Arg::I32(h),
            Arg::I32(xs),
            Arg::I32(n),
            Arg::I32(xc),
        ]
    };
    if n > 0 {
        c.run(&FAMILY, inner, &args(xs, n, 0), [n as usize, rows])?;
    }
    if nb > 0 {
        c.run(&FAMILY, edge, &args(xa, nb, xc), [nb as usize, rows])?;
    }
    Ok(())
}

fn median(c: &mut Ctx, s: &DaiImage, sbuf: u64, d: &DaiImage, dbuf: u64, ksize: i32) -> Result {
    with_chain(c, &FAMILY, |c, ch| {
        let (sb, db) = (ch.bind(c, s, sbuf, Dir::Read)?, ch.bind(c, d, dbuf, Dir::Write)?);
        enqueue(c, sb, db, (d.width, d.height), ksize)
    })
}

export! {
    fn dai_gpu_median(src_img: *const DaiImage, src_buf: u64, dst_img: *const DaiImage, dst_buf: u64, ksize: i32) {
        let (s, d) = (header(src_img)?, header(dst_img)?);
        if s.elem != Elem::U16 as u8 {
            return Err(Error::Gpu);
        }
        require(d.elem == s.elem && s.channels == 1 && d.channels == 1 && (ksize == 3 || ksize == 5))?;
        require(s.width == d.width && s.height == d.height && s.width > 0 && s.height > 0)?;
        let range = |i: &DaiImage| {
            let a = i.data as *const u8;
            (a, a.wrapping_add(i.stride.unsigned_abs() as usize * (i.height as usize - 1) + 2 * i.width as usize))
        };
        no_overlap(&[range(&d)], &[range(&s)])?;
        gpu_call(|c| median(c, &s, src_buf, &d, dst_buf, ksize))
    }
}

extern "C" {
    fn dai_filter_median(src_img: *const DaiImage, dst_img: *const DaiImage, ksize: i32) -> i32;
}

fn probe(c: &mut Ctx) -> Result<bool> {
    let mut good = true;
    for (w, h) in [(37usize, 11usize), (5, 3)] {
        let mut s: Vec<u16> = (0..w * h).map(|i| ((i as u32).wrapping_mul(2654435761) >> 9) as u16).collect();
        let sv = test_view(&mut s, w, h, Elem::U16, 1);
        for k in [3, 5] {
            let (mut cpu, mut gpu) = (vec![0u16; w * h], vec![0u16; w * h]);
            let (cv, gv) = (test_view(&mut cpu, w, h, Elem::U16, 1), test_view(&mut gpu, w, h, Elem::U16, 1));
            let cpu_status = unsafe { dai_filter_median(&sv, &cv, k) };
            good &= cpu_status == 0 && median(c, &sv, 0, &gv, 0, k).is_ok() && cpu == gpu;
        }
    }
    Ok(good)
}
