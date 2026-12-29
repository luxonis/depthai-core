use super::memory::{Chain, Dir};
use super::planes::FAMILY;
use super::remap::plane_pair;
use super::runtime::{Arg, Ctx};
use super::with_chain;
use crate::abi::{require, DaiImage, Elem, Error, Result};
use crate::resize::dai_resize_run;
use crate::resize::plan::{Config, Interp, Method, PlanRef};

pub fn check_resize<'a>(s: &DaiImage, d: &DaiImage, words: &'a [u32], ox: i32, oy: i32) -> Result<(PlanRef<'a>, &'static str, [usize; 2])> {
    let p = PlanRef::new(words)?;
    let cn = p.channels();
    require(s.channels as usize == cn && d.channels as usize == cn && s.elem == p.elem() as u8 && d.elem == s.elem)?;
    require(s.width as usize == p.sw && s.height as usize == p.sh)?;
    require(ox >= 0 && oy >= 0 && ox as usize + p.dw <= d.width as usize && oy as usize + p.dh <= d.height as usize)?;
    let (kernel, tile) = match (p.elem(), p.method) {
        (Elem::U8, Method::LinearFixed) => (["resize_linear_u8_c1", "resize_linear_u8_c2", "resize_linear_u8_c3"][cn - 1], [[4, 4], [2, 4], [2, 4]][cn - 1]),
        (Elem::U8, Method::AreaFast) if p.p[..2] == [2, 2] => {
            (["resize_area2_u8_c1", "resize_area2_u8_c2", "resize_area2_u8_c3"][cn - 1], [[4, 2], [2, 2], [2, 2]][cn - 1])
        }
        (Elem::U8, Method::Copy) => (["resize_copy_u8_c1", "resize_copy_u8_c2", "resize_copy_u8_c3"][cn - 1], [[4, 4], [2, 4], [2, 4]][cn - 1]),
        (Elem::U16, Method::LinearFloat) => ("resize_linear_u16_c1", [4, 4]),
        (Elem::U16, Method::AreaFast) if p.p[..2] == [2, 2] => ("resize_area2_u16_c1", [4, 2]),
        (Elem::U16, Method::Copy) => ("resize_copy_u16_c1", [4, 4]),
        _ => return Err(Error::Type),
    };
    plane_pair(s, d)?;
    Ok((p, kernel, tile))
}

#[allow(clippy::too_many_arguments, reason = "one view and one handle per image")]
pub fn enqueue_resize(
    c: &mut Ctx,
    ch: &mut Chain,
    s: &DaiImage,
    sbuf: u64,
    d: &DaiImage,
    dbuf: u64,
    words: &[u32],
    pbuf: u64,
    ox: i32,
    oy: i32,
    bval: u32,
) -> Result {
    let (p, kernel, tile) = check_resize(s, d, words, ox, oy)?;
    enqueue_resize_checked(c, ch, s, sbuf, d, dbuf, words, pbuf, ox, oy, bval, p, kernel, tile)
}

#[allow(clippy::too_many_arguments, reason = "one view and one handle per image")]
pub fn enqueue_resize_checked(
    c: &mut Ctx,
    ch: &mut Chain,
    s: &DaiImage,
    sbuf: u64,
    d: &DaiImage,
    dbuf: u64,
    words: &[u32],
    pbuf: u64,
    ox: i32,
    oy: i32,
    bval: u32,
    p: PlanRef<'_>,
    kernel: &'static str,
    tile: [usize; 2],
) -> Result {
    let sb = ch.bind(c, s, sbuf, Dir::Read)?;
    let db = ch.bind(c, d, dbuf, Dir::Write)?;
    let grid = [(d.width as usize).div_ceil(tile[0]), (d.height as usize).div_ceil(tile[1])];
    if p.method == Method::AreaFast || p.method == Method::Copy {
        let args = [
            Arg::Mem(sb.mem),
            Arg::I32(sb.off),
            Arg::I32(sb.stride),
            Arg::Mem(db.mem),
            Arg::I32(db.off),
            Arg::I32(db.stride),
            Arg::I32(d.width),
            Arg::I32(d.height),
            Arg::I32(ox),
            Arg::I32(oy),
            Arg::I32(p.dw as i32),
            Arg::I32(p.dh as i32),
            Arg::U32(bval),
        ];
        return c.run(&FAMILY, kernel, &args, grid);
    }
    let t = ch.table(c, unsafe { std::slice::from_raw_parts(words.as_ptr() as *const u8, std::mem::size_of_val(words)) }, pbuf)?;
    let (xo, n) = (words.len() - p.t.len(), if p.method == Method::LinearFixed { 1 } else { 2 });
    let args = [
        Arg::Mem(sb.mem),
        Arg::I32(sb.off),
        Arg::I32(sb.stride),
        Arg::Mem(t),
        Arg::I32(xo as i32),
        Arg::I32((xo + p.dw) as i32),
        Arg::I32((xo + (1 + n) * p.dw) as i32),
        Arg::Mem(db.mem),
        Arg::I32(db.off),
        Arg::I32(db.stride),
        Arg::I32(d.width),
        Arg::I32(d.height),
        Arg::I32(ox),
        Arg::I32(oy),
        Arg::I32(p.dw as i32),
        Arg::I32(p.dh as i32),
        Arg::I32(p.p[0] as i32),
        Arg::U32(bval),
    ];
    c.run(&FAMILY, kernel, &args, grid)
}

fn plan_words(sw: usize, sh: usize, dw: usize, dh: usize, elem: Elem, cn: usize) -> Result<Vec<u32>> {
    let c = Config::new(sw as i32, sh as i32, dw as i32, dh as i32, 0.0, 0.0, elem as i32, cn as i32, Interp::Linear as i32)?;
    let mut w = vec![0; c.words()];
    c.init(&mut w);
    Ok(w)
}

struct Case {
    words: Vec<u32>,
    bufs: [Vec<u8>; 3],
    views: [DaiImage; 3],
    ox: i32,
    oy: i32,
    bval: u32,
    cpu_roi: DaiImage,
}

impl Case {
    fn new(size: [usize; 4], dst: [usize; 4], elem: Elem, cn: usize, pad: usize, bval: u32, seed: usize) -> Result<Case> {
        let [sw, sh, cw, ch] = size;
        let [fw, fh, ox, oy] = dst;
        let es = elem.size();
        let (ss, ds) = ((sw * cn + pad) * es, (fw * cn + pad) * es);
        let mut cpu_buf = vec![0u8; ds * fh];
        for y in 0..fh {
            for x in 0..fw {
                if x >= ox && x < ox + cw && y >= oy && y < oy + ch {
                    continue;
                }
                let pos = y * ds + x * cn * es;
                if elem == Elem::U16 {
                    cpu_buf[pos..pos + 2].copy_from_slice(&(bval as u16).to_ne_bytes());
                } else {
                    for k in 0..cn {
                        cpu_buf[pos + k] = ((bval >> (8 * k)) & 0xFF) as u8;
                    }
                }
            }
        }
        let mut bufs = [(0..ss * sh).map(|k| ((k * 2654435761 + seed) >> 7) as u8).collect(), cpu_buf, vec![0u8; ds * fh]];
        let view = |d: &mut Vec<u8>, byte_off: usize, w: usize, h: usize, stride: usize| DaiImage {
            data: unsafe { d.as_mut_ptr().add(byte_off) },
            stride: stride as i64,
            width: w as i32,
            height: h as i32,
            elem: elem as u8,
            channels: cn as u8,
            reserved: [0; 6],
        };
        let cpu_roi = view(&mut bufs[1], oy * ds + ox * cn * es, cw, ch, ds);
        let views = [view(&mut bufs[0], 0, sw, sh, ss), view(&mut bufs[1], 0, fw, fh, ds), view(&mut bufs[2], 0, fw, fh, ds)];
        Ok(Case { words: plan_words(sw, sh, cw, ch, elem, cn)?, bufs, views, ox: ox as i32, oy: oy as i32, bval, cpu_roi })
    }
}

fn same_as_cpu(c: &mut Ctx, cases: &[Case]) -> Result<Vec<bool>> {
    let cpu: Vec<bool> = cases.iter().map(|k| unsafe { dai_resize_run(k.words.as_ptr(), k.words.len() as u32, &k.views[0], &k.cpu_roi) } == 0).collect();
    with_chain(c, &FAMILY, |c, ch| cases.iter().try_for_each(|k| enqueue_resize(c, ch, &k.views[0], 0, &k.views[2], 0, &k.words, 0, k.ox, k.oy, k.bval)))?;
    Ok(cases.iter().zip(cpu).map(|(k, ok)| ok && k.bufs[1] == k.bufs[2]).collect())
}

pub fn probe(c: &mut Ctx) -> Result<bool> {
    let shapes = [
        ([7, 5, 4, 3], [4, 3, 0, 0], Elem::U8, 1, 0u32),
        ([7, 5, 11, 9], [15, 13, 2, 2], Elem::U8, 3, 0x0011_2233u32),
        ([8, 6, 4, 3], [6, 5, 1, 1], Elem::U8, 2, 0x0000_8040u32),
        ([5, 4, 5, 4], [9, 8, 2, 2], Elem::U8, 1, 0x0000_0055u32),
        ([7, 5, 4, 3], [8, 7, 2, 2], Elem::U16, 1, 0x0000_1234u32),
        ([8, 6, 4, 3], [4, 3, 0, 0], Elem::U16, 1, 0u32),
    ];
    let cases = shapes.iter().enumerate().map(|(i, &(size, dst, elem, cn, bval))| Case::new(size, dst, elem, cn, 1, bval, i)).collect::<Result<Vec<_>>>()?;
    Ok(same_as_cpu(c, &cases)?.into_iter().all(|ok| ok))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rng::Rng;

    #[test]
    fn gpu_resize_gives_the_cpu_bytes() {
        let Ok(rt) = super::super::runtime::get() else {
            return eprintln!("no OpenCL device: GPU resize test skipped");
        };
        let mut c = rt.lock();
        assert!(c.ensure(&FAMILY));
        let mut g = Rng::new(7);
        for batch in 0..30 {
            let mut cases = Vec::new();
            let mut names = Vec::new();
            for i in 0..20 {
                let (sw, sh) = (1 + g.uniform(700) as usize, 1 + g.uniform(500) as usize);
                let (cw, ch) = match i % 5 {
                    0 => (sw.div_ceil(2), sh.div_ceil(2)),
                    1 => (2 * sw.div_ceil(2) / 2, 2 * sh.div_ceil(2) / 2),
                    2 => (sw, sh),
                    _ => (1 + g.uniform(900) as usize, 1 + g.uniform(700) as usize),
                };
                let (sw, sh) = if i % 5 == 1 { (2 * cw.max(1), 2 * ch.max(1)) } else { (sw, sh) };
                let (cw, ch) = (cw.max(1), ch.max(1));
                let (ox, oy, fw, fh) = if i % 3 == 0 {
                    let ox = g.uniform(19) as usize;
                    let oy = g.uniform(19) as usize;
                    (ox, oy, cw + ox + g.uniform(19) as usize, ch + oy + g.uniform(19) as usize)
                } else {
                    (0, 0, cw, ch)
                };
                let (elem, cn) = if i % 5 == 4 { (Elem::U16, 1) } else { (Elem::U8, 1 + g.uniform(3) as usize) };
                let pad = g.uniform(9) as usize;
                let bval = g.uniform(1 << 24) as u32;
                names.push(format!("batch {batch} case {i}: {sw}x{sh} -> {cw}x{ch} in {fw}x{fh} at ({ox},{oy}), {elem:?} x{cn}, pad {pad}"));
                cases.push(Case::new([sw, sh, cw, ch], [fw, fh, ox, oy], elem, cn, pad, bval, g.uniform(1 << 30) as usize).unwrap());
            }
            for (ok, name) in same_as_cpu(&mut c, &cases).unwrap().into_iter().zip(names) {
                assert!(ok, "{name}");
            }
        }
    }
}
