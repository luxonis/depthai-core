// Ported from OpenCV 4.11.0 modules/imgproc/src/resize.cpp, license: notices/opencv-derived-LICENSE

use std::ops::Range;

use super::{area, exact, linear, nearest};
use crate::abi::{Elem, Error, Pixel, Result};
use crate::num::{cv_ceil, cv_floor, cv_floor_f32, cv_round, cv_round_f32};
use crate::par;
use crate::plane::{Plane, PlaneMut};

const MAGIC: u32 = 0x5A53_5244;
const HEADER: usize = 12;
const READ_NS_PER_BYTE: f64 = 0.15;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Interp {
    Nearest = 0,
    Linear = 1,
    Area = 3,
    LinearExact = 5,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Method {
    Copy = 1,
    Nearest = 2,
    LinearFixed = 3,
    LinearFloat = 4,
    AreaFast = 5,
    Area = 6,
    Exact = 7,
}

impl Method {
    fn from_u32(v: u32) -> Option<Method> {
        use Method::*;
        [Copy, Nearest, LinearFixed, LinearFloat, AreaFast, Area, Exact].into_iter().find(|m| *m as u32 == v)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Config {
    sw: usize,
    sh: usize,
    dw: usize,
    dh: usize,
    elem: Elem,
    cn: usize,
    method: Method,
    area_mode: bool,
    kx: usize,
    ky: usize,
    inv_x: f64,
    inv_y: f64,
    ox: f64,
    oy: f64,
}

impl Config {
    /// The parameters of cv::resize. A destination size together with fx, fy or a start ox, oy gives a mapped linear
    /// resize: destination pixel x reads the source at (x + 0.5) / fx - 0.5 + ox.
    #[allow(clippy::too_many_arguments, reason = "the parameters of cv::resize")]
    pub fn new(sw: i32, sh: i32, dw: i32, dh: i32, fx: f64, fy: f64, ox: f64, oy: f64, elem: i32, cn: i32, interp: i32) -> Result<Config> {
        if sw <= 0 || sh <= 0 {
            return Err(Error::Size);
        }
        let mapped = (dw != 0 || dh != 0) && (fx > 0.0 || fy > 0.0 || ox != 0.0 || oy != 0.0);
        let (dw, dh, inv_x, inv_y) = if mapped {
            if !(fx > 0.0 && fy > 0.0 && [fx, fy, ox, oy].iter().all(|v| v.is_finite())) || interp != Interp::Linear as i32 {
                return Err(Error::Arg);
            }
            (dw, dh, fx, fy)
        } else if dw != 0 || dh != 0 {
            (dw, dh, dw as f64 / sw as f64, dh as f64 / sh as f64)
        } else if ox != 0.0 || oy != 0.0 {
            return Err(Error::Arg);
        } else if fx > 0.0 && fy > 0.0 {
            (cv_round(sw as f64 * fx), cv_round(sh as f64 * fy), fx, fy)
        } else {
            return Err(Error::Arg);
        };
        if dw <= 0 || dh <= 0 || cn <= 0 {
            return Err(Error::Size);
        }
        let elem = u8::try_from(elem).ok().and_then(Elem::from_u8).ok_or(Error::Type)?;
        let interp = match interp {
            0 => Interp::Nearest,
            1 => Interp::Linear,
            3 => Interp::Area,
            5 => Interp::LinearExact,
            _ => return Err(Error::Arg),
        };
        let ok = match (interp, elem) {
            (Interp::Nearest | Interp::Linear | Interp::Area, Elem::U8) => cn <= 3,
            (Interp::Linear, Elem::U16 | Elem::F32) => cn == 1,
            (Interp::LinearExact, Elem::U8) => cn == 1 || cn == 3,
            _ => false,
        };
        if !ok {
            return Err(Error::Type);
        }
        let (sw, sh, dw, dh, cn) = (sw as usize, sh as usize, dw as usize, dh as usize, cn as usize);
        let mut c = Config { sw, sh, dw, dh, elem, cn, method: Method::Copy, area_mode: false, kx: 0, ky: 0, inv_x, inv_y, ox, oy };
        if mapped {
            c.method = if elem == Elem::U8 { Method::LinearFixed } else { Method::LinearFloat };
            return Ok(c);
        }
        if sw == dw && sh == dh {
            return Ok(c);
        }
        let (scale_x, scale_y) = (1.0 / inv_x, 1.0 / inv_y);
        let (ix, iy) = (cv_round(scale_x), cv_round(scale_y));
        let area_fast = (scale_x - ix as f64).abs() < f64::EPSILON && (scale_y - iy as f64).abs() < f64::EPSILON;
        let interp = match interp {
            Interp::Linear | Interp::LinearExact if area_fast && ix == 2 && iy == 2 => Interp::Area,
            Interp::LinearExact => {
                c.method = Method::Exact;
                return Ok(c);
            }
            Interp::Nearest => {
                c.method = Method::Nearest;
                return Ok(c);
            }
            other => other,
        };
        if interp == Interp::Area && scale_x >= 1.0 && scale_y >= 1.0 {
            (c.kx, c.ky) = (ix as usize, iy as usize);
            c.method = if area_fast { Method::AreaFast } else { Method::Area };
            return Ok(c);
        }
        c.area_mode = interp == Interp::Area;
        c.method = if elem == Elem::U8 { Method::LinearFixed } else { Method::LinearFloat };
        Ok(c)
    }

    pub fn dst_size(&self) -> (usize, usize) {
        (self.dw, self.dh)
    }

    pub fn words(&self) -> usize {
        HEADER + table_words(self.method, self.sw, self.sh, self.dw, self.dh)
    }

    pub fn init(&self, buf: &mut [u32]) {
        assert_eq!(buf.len(), self.words());
        let (h, t) = buf.split_at_mut(HEADER);
        h[..8].copy_from_slice(&[MAGIC, self.method as u32, self.elem as u32, self.cn as u32, self.sw as u32, self.sh as u32, self.dw as u32, self.dh as u32]);
        let p = &mut h[8..];
        let (dw, dh) = (self.dw, self.dh);
        let (inv_x, inv_y) = (self.inv_x, self.inv_y);
        match self.method {
            Method::Copy => {}
            Method::Nearest => {
                let (x, y) = t.split_at_mut(dw);
                nearest_axis(inv_x, self.sw, x);
                nearest_axis(inv_y, self.sh, y);
            }
            Method::LinearFixed | Method::LinearFloat => {
                let fixed = self.method == Method::LinearFixed;
                let n = if fixed { 1 } else { 2 };
                let (xofs, t) = t.split_at_mut(dw);
                let (alpha, t) = t.split_at_mut(n * dw);
                let (y0, t) = t.split_at_mut(dh);
                let (y1, beta) = t.split_at_mut(dh);
                p[0] = linear_x(self, inv_x, xofs, alpha, fixed) as u32;
                linear_y(self, inv_y, y0, y1, beta, fixed);
            }
            Method::AreaFast => p[..2].copy_from_slice(&[self.kx as u32, self.ky as u32]),
            Method::Area => {
                let (x, y) = t.split_at_mut(6 * self.sw);
                let (y, tabofs) = y.split_at_mut(6 * self.sh);
                p[0] = area_tab(self.sw, dw, self.cn, 1.0 / inv_x, x) as u32;
                p[1] = area_tab(self.sh, dh, 1, 1.0 / inv_y, y) as u32;
                let mut row = 0;
                for k in 0..p[1] as usize {
                    if k == 0 || y[3 * k + 1] != y[3 * k - 2] {
                        tabofs[row] = k as u32;
                        row += 1;
                    }
                }
                tabofs[dh] = p[1];
            }
            Method::Exact => {
                let (xofs, t) = t.split_at_mut(dw);
                let (xc, t) = t.split_at_mut(dw);
                let (yofs, yc) = t.split_at_mut(dh);
                (p[0], p[1]) = exact_axis(inv_x, self.sw, xofs, xc);
                (p[2], p[3]) = exact_axis(inv_y, self.sh, yofs, yc);
            }
        }
    }
}

fn table_words(m: Method, sw: usize, sh: usize, dw: usize, dh: usize) -> usize {
    match m {
        Method::Copy | Method::AreaFast => 0,
        Method::Nearest => dw + dh,
        Method::LinearFixed => 2 * dw + 3 * dh,
        Method::LinearFloat => 3 * dw + 4 * dh,
        Method::Area => 6 * sw + 6 * sh + dh + 1,
        Method::Exact => 2 * dw + 2 * dh,
    }
}

fn nearest_axis(inv: f64, size: usize, ofs: &mut [u32]) {
    let ifx = 1.0 / inv;
    for (x, o) in ofs.iter_mut().enumerate() {
        *o = (cv_floor(x as f64 * ifx) as usize).min(size - 1) as u32;
    }
}

fn linear_pos(d: usize, scale: f64, inv: f64, start: f64, area_mode: bool) -> (i32, f32) {
    if !area_mode {
        let f = ((d as f64 + 0.5) * scale - 0.5 + start) as f32;
        let s = cv_floor_f32(f);
        (s, f - s as f32)
    } else {
        let s = cv_floor(d as f64 * scale);
        let f = ((d + 1) as f64 - (s + 1) as f64 * inv) as f32;
        (s, if f <= 0.0 { 0.0 } else { f - cv_floor_f32(f) as f32 })
    }
}

fn linear_x(c: &Config, inv: f64, xofs: &mut [u32], alpha: &mut [u32], fixed: bool) -> usize {
    let scale = 1.0 / inv;
    let mut xmax = c.dw;
    for (dx, ofs) in xofs.iter_mut().enumerate() {
        let (mut sx, mut fx) = linear_pos(dx, scale, inv, c.ox, c.area_mode);
        if sx < 0 {
            (fx, sx) = (0.0, 0);
        }
        if sx as usize + 1 >= c.sw {
            xmax = xmax.min(dx);
            (fx, sx) = (0.0, c.sw as i32 - 1);
        }
        *ofs = sx as u32;
        write_coef(alpha, dx, 1.0 - fx, fx, fixed);
    }
    xmax
}

fn linear_y(c: &Config, inv: f64, y0: &mut [u32], y1: &mut [u32], beta: &mut [u32], fixed: bool) {
    let scale = 1.0 / inv;
    let clip = |y: i32| y.clamp(0, c.sh as i32 - 1) as u32;
    for dy in 0..c.dh {
        let (sy, fy) = linear_pos(dy, scale, inv, c.oy, c.area_mode);
        (y0[dy], y1[dy]) = (clip(sy), clip(sy + 1));
        write_coef(beta, dy, 1.0 - fy, fy, fixed);
    }
}

fn write_coef(t: &mut [u32], i: usize, c0: f32, c1: f32, fixed: bool) {
    if fixed {
        let q = |c: f32| (cv_round_f32(c * linear::COEF_SCALE as f32) as i16 as u16) as u32;
        t[i] = q(c0) | q(c1) << 16;
    } else {
        (t[2 * i], t[2 * i + 1]) = (c0.to_bits(), c1.to_bits());
    }
}

fn area_tab(ssize: usize, dsize: usize, cn: usize, scale: f64, tab: &mut [u32]) -> usize {
    let mut k = 0;
    let mut put = |si: i64, di: usize, alpha: f32| {
        tab[3 * k..3 * k + 3].copy_from_slice(&[(si as usize * cn) as u32, (di * cn) as u32, alpha.to_bits()]);
        k += 1;
    };
    for dx in 0..dsize {
        let fsx1 = dx as f64 * scale;
        let fsx2 = fsx1 + scale;
        let cell = scale.min(ssize as f64 - fsx1);
        let sx2 = (cv_floor(fsx2) as i64).min(ssize as i64 - 1);
        let sx1 = (cv_ceil(fsx1) as i64).min(sx2);
        if sx1 as f64 - fsx1 > 1e-3 {
            put(sx1 - 1, dx, ((sx1 as f64 - fsx1) / cell) as f32);
        }
        for sx in sx1..sx2 {
            put(sx, dx, (1.0 / cell) as f32);
        }
        if fsx2 - sx2 as f64 > 1e-3 {
            put(sx2, dx, ((fsx2 - sx2 as f64).min(1.0).min(cell) / cell) as f32);
        }
    }
    k
}

fn exact_axis(inv: f64, ssize: usize, ofs: &mut [u32], coef: &mut [u32]) -> (u32, u32) {
    let scale = 1.0 / inv;
    let (mut lo, mut hi) = (0, ofs.len());
    for val in 0..ofs.len() {
        let f = scale * (val as f64 + 0.5) - 0.5;
        let i = cv_floor(f);
        if i >= 0 && ssize > 1 {
            if (i as usize) < ssize - 1 {
                let c1 = cv_round((f - i as f64) * 256.0) as u32;
                (ofs[val], coef[val]) = (i as u32, 256u32.saturating_sub(c1) | c1 << 16);
            } else {
                hi = hi.min(val);
            }
        } else {
            lo = lo.max(val + 1);
        }
    }
    (lo as u32, hi as u32)
}

#[derive(Clone, Copy)]
pub struct PlanRef<'a> {
    pub(crate) method: Method,
    elem: Elem,
    cn: usize,
    pub(crate) sw: usize,
    pub(crate) sh: usize,
    pub(crate) dw: usize,
    pub(crate) dh: usize,
    pub(crate) p: [u32; 4],
    pub(crate) t: &'a [u32],
}

impl<'a> PlanRef<'a> {
    pub fn new(w: &'a [u32]) -> Result<PlanRef<'a>> {
        if w.len() < HEADER || w[0] != MAGIC {
            return Err(Error::Arg);
        }
        let method = Method::from_u32(w[1]).ok_or(Error::Arg)?;
        let elem = u8::try_from(w[2]).ok().and_then(Elem::from_u8).ok_or(Error::Arg)?;
        let [cn, sw, sh, dw, dh] = [w[3], w[4], w[5], w[6], w[7]].map(|v| v as usize);
        if cn == 0 || cn > 3 || [sw, sh, dw, dh].iter().any(|&v| v == 0 || v > i32::MAX as usize) {
            return Err(Error::Arg);
        }
        if w.len() != HEADER + table_words(method, sw, sh, dw, dh) {
            return Err(Error::Size);
        }
        let mut p = [0; 4];
        p.copy_from_slice(&w[8..HEADER]);
        Ok(PlanRef { method, elem, cn, sw, sh, dw, dh, p, t: &w[HEADER..] })
    }

    pub fn elem(&self) -> Elem {
        self.elem
    }

    pub fn channels(&self) -> usize {
        self.cn
    }

    pub fn check<T: Resizable>(&self, sw: usize, sh: usize, cn: usize, dw: usize, dh: usize) -> Result {
        if T::ELEM != self.elem || cn != self.cn || !T::has(self.method) {
            return Err(Error::Type);
        }
        if sw != self.sw || sh != self.sh || dw != self.dw || dh != self.dh {
            return Err(Error::Size);
        }
        Ok(())
    }

    pub fn work_ns(&self) -> f64 {
        let elems = (self.dw * self.dh * self.cn) as f64;
        let ns = match self.method {
            Method::Copy | Method::Nearest => 0.9,
            Method::AreaFast => 0.35 * self.p[0] as f64 * self.p[1] as f64,
            Method::Area => (self.sw * self.sh) as f64 / (self.dw * self.dh) as f64,
            Method::Exact => 0.4,
            Method::LinearFixed | Method::LinearFloat => 0.8,
        };
        let read = match self.method {
            Method::LinearFixed | Method::LinearFloat | Method::Exact => (2 * self.dh).min(self.sh) * self.sw * self.cn * self.elem.size(),
            _ => 0,
        };
        elems * ns + read as f64 * READ_NS_PER_BYTE
    }

    pub fn run_typed<T: Resizable>(&self, s: Plane<T>, d: &mut PlaneMut<T>) -> Result {
        self.check::<T>(s.width(), s.height(), s.channels(), d.width(), d.height())?;
        par::rows_mut(d, 1, self.work_ns(), |mut band, r| T::band(self, &s, &mut band, r));
        Ok(())
    }
}

pub trait Rows<T> {
    fn row(&mut self, j: usize) -> &mut [T];
}

impl<T> Rows<T> for PlaneMut<'_, T> {
    #[inline(always)]
    fn row(&mut self, j: usize) -> &mut [T] {
        self.row_mut(j)
    }
}

pub struct Scratch<T> {
    pub v: Vec<T>,
    pub n: usize,
}

impl<T: Copy + Default> Scratch<T> {
    pub fn new(n: usize, rows: usize) -> Self {
        Scratch { v: vec![T::default(); n * rows], n }
    }
    pub fn get(&self, j: usize) -> &[T] {
        &self.v[j * self.n..(j + 1) * self.n]
    }
}

impl<T> Rows<T> for Scratch<T> {
    #[inline(always)]
    fn row(&mut self, j: usize) -> &mut [T] {
        &mut self.v[j * self.n..(j + 1) * self.n]
    }
}

pub trait Resizable: Pixel + Default {
    fn has(m: Method) -> bool;
    fn band(p: &PlanRef, s: &Plane<Self>, out: &mut impl Rows<Self>, r: Range<usize>);
}

fn copy<T: Pixel>(s: &Plane<T>, out: &mut impl Rows<T>, r: Range<usize>) {
    for (j, y) in r.enumerate() {
        out.row(j).copy_from_slice(s.row(y));
    }
}

impl Resizable for u8 {
    fn has(m: Method) -> bool {
        m != Method::LinearFloat
    }
    fn band(p: &PlanRef, s: &Plane<u8>, out: &mut impl Rows<u8>, r: Range<usize>) {
        match p.method {
            Method::Copy => copy(s, out, r),
            Method::Nearest => nearest::band(p, s, out, r),
            Method::LinearFixed => linear::band_fixed(p, s, out, r),
            Method::AreaFast => area::band_fast_u8(p, s, out, r),
            Method::Area => area::band_u8(p, s, out, r),
            Method::Exact => exact::band(p, s, out, r),
            Method::LinearFloat => unreachable!("checked by has()"),
        }
    }
}

impl Resizable for u16 {
    fn has(m: Method) -> bool {
        matches!(m, Method::Copy | Method::LinearFloat | Method::AreaFast)
    }
    fn band(p: &PlanRef, s: &Plane<u16>, out: &mut impl Rows<u16>, r: Range<usize>) {
        match p.method {
            Method::Copy => copy(s, out, r),
            Method::LinearFloat => linear::band_float(p, s, out, r),
            Method::AreaFast => area::band_fast2_u16(s, out, r),
            _ => unreachable!("checked by has()"),
        }
    }
}

impl Resizable for f32 {
    fn has(m: Method) -> bool {
        matches!(m, Method::Copy | Method::LinearFloat | Method::AreaFast)
    }
    fn band(p: &PlanRef, s: &Plane<f32>, out: &mut impl Rows<f32>, r: Range<usize>) {
        match p.method {
            Method::Copy => copy(s, out, r),
            Method::LinearFloat => linear::band_float(p, s, out, r),
            Method::AreaFast => area::band_fast2_f32(s, out, r),
            _ => unreachable!("checked by has()"),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_changed_header_is_rejected() {
        let c = Config::new(37, 21, 13, 8, 0.0, 0.0, 0.0, 0.0, Elem::U8 as i32, 1, Interp::Linear as i32).unwrap();
        let mut w = vec![0; c.words()];
        c.init(&mut w);
        assert!(PlanRef::new(&w).is_ok());
        assert_eq!(PlanRef::new(&w[..w.len() - 1]).err(), Some(Error::Size));
        w[0] ^= 1;
        assert_eq!(PlanRef::new(&w).err(), Some(Error::Arg));
    }
}
