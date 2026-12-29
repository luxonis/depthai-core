use super::memory::{Chain, Dir};
use super::planes::FAMILY;
use super::remap::plane_pair;
use super::runtime::{Arg, Ctx};
use super::with_chain;
use crate::abi::{require, DaiImage, Elem, Error, Result};
use crate::resize::dai_resize_run;
use crate::resize::plan::{Config, Interp, Method, PlanRef};

pub fn check_resize<'a>(s: &DaiImage, d: &DaiImage, words: &'a [u32]) -> Result<(PlanRef<'a>, &'static str)> {
    let p = PlanRef::new(words)?;
    let cn = p.channels();
    require(s.channels as usize == cn && d.channels as usize == cn && s.elem == p.elem() as u8 && d.elem == s.elem)?;
    require(s.width as usize == p.sw && s.height as usize == p.sh && d.width as usize == p.dw && d.height as usize == p.dh)?;
    let kernel = match (p.elem(), p.method) {
        (Elem::U8, Method::LinearFixed) => ["resize_linear_u8_c1", "resize_linear_u8_c2", "resize_linear_u8_c3"][cn - 1],
        (Elem::U8, Method::AreaFast) if p.p[..2] == [2, 2] => "resize_area2_u8",
        (Elem::U16, Method::LinearFloat) => "resize_linear_u16_c1",
        (Elem::U16, Method::AreaFast) if p.p[..2] == [2, 2] => "resize_area2_u16_c1",
        _ => return Err(Error::Type),
    };
    plane_pair(s, d)?;
    Ok((p, kernel))
}

#[allow(clippy::too_many_arguments, reason = "one view and one handle per image")]
pub fn enqueue_resize(c: &mut Ctx, ch: &mut Chain, s: &DaiImage, sbuf: u64, d: &DaiImage, dbuf: u64, words: &[u32], pbuf: u64) -> Result {
    let (p, kernel) = check_resize(s, d, words)?;
    let sb = ch.bind(c, s, sbuf, Dir::Read)?;
    let db = ch.bind(c, d, dbuf, Dir::Write)?;
    let mut args = vec![Arg::Mem(sb.mem), Arg::I32(sb.off), Arg::I32(sb.stride)];
    if p.method != Method::AreaFast {
        let t = ch.table(c, unsafe { std::slice::from_raw_parts(words.as_ptr() as *const u8, std::mem::size_of_val(words)) }, pbuf)?;
        let (xo, n) = (words.len() - p.t.len(), if p.method == Method::LinearFixed { 1 } else { 2 });
        args.extend([Arg::Mem(t), Arg::I32(xo as i32), Arg::I32((xo + p.dw) as i32), Arg::I32((xo + (1 + n) * p.dw) as i32)]);
    }
    args.extend([Arg::Mem(db.mem), Arg::I32(db.off), Arg::I32(db.stride), Arg::I32(d.width), Arg::I32(d.height)]);
    if p.method != Method::AreaFast {
        args.push(Arg::I32(p.p[0] as i32));
    }
    if p.elem() == Elem::U8 && p.method == Method::AreaFast {
        args.push(Arg::I32(p.channels() as i32));
    }
    c.run(&FAMILY, kernel, &args, [d.width as usize, d.height as usize])
}

fn plan_words(sw: usize, sh: usize, dw: usize, dh: usize, elem: Elem, cn: usize) -> Result<Vec<u32>> {
    let c = Config::new(sw as i32, sh as i32, dw as i32, dh as i32, 0.0, 0.0, 0.0, 0.0, elem as i32, cn as i32, Interp::Linear as i32)?;
    let mut w = vec![0; c.words()];
    c.init(&mut w);
    Ok(w)
}

struct Case {
    words: Vec<u32>,
    bufs: [Vec<u8>; 3],
    views: [DaiImage; 3],
}

impl Case {
    fn new(size: [usize; 4], elem: Elem, cn: usize, pad: usize, seed: usize) -> Result<Case> {
        let [sw, sh, dw, dh] = size;
        let es = elem.size();
        let (ss, ds) = ((sw * cn + pad) * es, (dw * cn + pad) * es);
        let mut bufs = [(0..ss * sh).map(|k| ((k * 2654435761 + seed) >> 7) as u8).collect(), vec![0u8; ds * dh], vec![0u8; ds * dh]];
        let view = |d: &mut Vec<u8>, w: usize, h: usize, stride: usize| DaiImage {
            data: d.as_mut_ptr(),
            stride: stride as i64,
            width: w as i32,
            height: h as i32,
            elem: elem as u8,
            channels: cn as u8,
            reserved: [0; 6],
        };
        let views = [view(&mut bufs[0], sw, sh, ss), view(&mut bufs[1], dw, dh, ds), view(&mut bufs[2], dw, dh, ds)];
        Ok(Case { words: plan_words(sw, sh, dw, dh, elem, cn)?, bufs, views })
    }
}

fn same_as_cpu(c: &mut Ctx, cases: &[Case]) -> Result<Vec<bool>> {
    let cpu: Vec<bool> = cases.iter().map(|k| unsafe { dai_resize_run(k.words.as_ptr(), k.words.len() as u32, &k.views[0], &k.views[1]) } == 0).collect();
    with_chain(c, &FAMILY, |c, ch| cases.iter().try_for_each(|k| enqueue_resize(c, ch, &k.views[0], 0, &k.views[2], 0, &k.words, 0)))?;
    Ok(cases.iter().zip(cpu).map(|(k, ok)| ok && k.bufs[1] == k.bufs[2]).collect())
}

pub fn probe(c: &mut Ctx) -> Result<bool> {
    let shapes = [
        ([7, 5, 4, 3], Elem::U8, 1),
        ([7, 5, 11, 9], Elem::U8, 3),
        ([8, 6, 4, 3], Elem::U8, 2),
        ([1, 1, 3, 2], Elem::U8, 1),
        ([7, 5, 4, 3], Elem::U16, 1),
        ([8, 6, 4, 3], Elem::U16, 1),
    ];
    let cases = shapes.iter().enumerate().map(|(i, &(size, elem, cn))| Case::new(size, elem, cn, 1, i)).collect::<Result<Vec<_>>>()?;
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
                let (dw, dh) = match i % 4 {
                    0 => (sw.div_ceil(2), sh.div_ceil(2)),
                    1 => (2 * sw.div_ceil(2) / 2, 2 * sh.div_ceil(2) / 2),
                    _ => (1 + g.uniform(900) as usize, 1 + g.uniform(700) as usize),
                };
                let (sw, sh) = if i % 4 == 1 { (2 * dw.max(1), 2 * dh.max(1)) } else { (sw, sh) };
                let (elem, cn) = if i % 5 == 4 { (Elem::U16, 1) } else { (Elem::U8, 1 + g.uniform(3) as usize) };
                let pad = g.uniform(9) as usize;
                names.push(format!("batch {batch} case {i}: {sw}x{sh} -> {dw}x{dh}, {elem:?} x{cn}, pad {pad}"));
                cases.push(Case::new([sw, sh, dw.max(1), dh.max(1)], elem, cn, pad, g.uniform(1 << 30) as usize).unwrap());
            }
            for (ok, name) in same_as_cpu(&mut c, &cases).unwrap().into_iter().zip(names) {
                assert!(ok, "{name}");
            }
        }
    }
}
