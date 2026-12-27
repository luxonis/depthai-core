// Ported from OpenCV 4.11.0 modules/imgproc/src/hershey_fonts.cpp, modules/imgproc/src/drawing.cpp, license: notices/opencv-derived-LICENSE

use super::fill::{clip_line, hline, XY_ONE, XY_SHIFT};
use crate::abi::{array, channels, dst, elem, export, values, DaiImage, Elem, Error, Pixel, Result};
use crate::num::{cv_round, SaturateCast, F16};
use crate::plane::PlaneMut;

const BASE_LINE: i64 = 9;

#[rustfmt::skip]
const SIMPLEX: [&[u8]; 95] = [
    b"JZ",
    b"MWRFRT RYQZR[SZRY",
    b"JZNFNM VFVM",
    b"G]OFOb UFUb JQZQ JWZW",
    b"H\\PBP_ TBT_ YIWGTFPFMGKIKKLMMNOOUQWRXSYUYXWZT[P[MZKX",
    b"F^[FYGVHSHPGNFLFJGIIIKKMMMOLPJPHNF [FI[ YTWTUUTWTYV[X[ZZ[X[VYT",
    b"E_\\O\\N[MZMYNXPVUTXRZP[L[JZIYHWHUISJRQNRMSKSIRGPFNGMIMKNNPQUXWZY[[[\\Z\\Y",
    b"NVRFRM",
    b"KYVBTDRGPKOPOTPYR]T`Vb",
    b"KYNBPDRGTKUPUTTYR]P`Nb",
    b"JZRLRX MOWU WOMU",
    b"E_RIR[ IR[R",
    b"MWSZR[QZRYSZS\\R^Q_",
    b"E_IR[R",
    b"MWRYQZR[SZRY",
    b"G][BIb",
    b"H\\QFNGLJKOKRLWNZQ[S[VZXWYRYOXJVGSFQF",
    b"H\\NJPISFS[",
    b"H\\LKLJMHNGPFTFVGWHXJXLWNUQK[Y[",
    b"H\\MFXFRNUNWOXPYSYUXXVZS[P[MZLYKW",
    b"H\\UFKTZT UFU[",
    b"H\\WFMFLOMNPMSMVNXPYSYUXXVZS[P[MZLYKW",
    b"H\\XIWGTFRFOGMJLOLTMXOZR[S[VZXXYUYTXQVOSNRNOOMQLT",
    b"H\\YFO[ KFYF",
    b"H\\PFMGLILKMMONSOVPXRYTYWXYWZT[P[MZLYKWKTLRNPQOUNWMXKXIWGTFPF",
    b"H\\XMWPURRSQSNRLPKMKLLINGQFRFUGWIXMXRWWUZR[P[MZLX",
    b"MWRMQNROSNRM RYQZR[SZRY",
    b"MWRMQNROSNRM SZR[QZRYSZS\\R^Q_",
    b"F^ZIJRZ[",
    b"E_IO[O IU[U",
    b"F^JIZRJ[",
    b"I[LKLJMHNGPFTFVGWHXJXLWNVORQRT RYQZR[SZRY",
    b"DaWNVLTKQKOLNMMOMRNTOUQVTVVUWS WKWSXUYV[V\\U]S]O\\L[JYHWGTFQFNGLHJJILHOHRIUJWLYNZQ[T[WZYY",
    b"I[RFJ[ RFZ[ MTWT",
    b"G\\KFK[ KFTFWGXHYJYLXNWOTP KPTPWQXRYTYWXYWZT[K[",
    b"H]ZKYIWGUFQFOGMILKKNKSLVMXOZQ[U[WZYXZV",
    b"G\\KFK[ KFRFUGWIXKYNYSXVWXUZR[K[",
    b"H[LFL[ LFYF LPTP L[Y[",
    b"HZLFL[ LFYF LPTP",
    b"H]ZKYIWGUFQFOGMILKKNKSLVMXOZQ[U[WZYXZVZS USZS",
    b"G]KFK[ YFY[ KPYP",
    b"NVRFR[",
    b"JZVFVVUYTZR[P[NZMYLVLT",
    b"G\\KFK[ YFKT POY[",
    b"HYLFL[ L[X[",
    b"F^JFJ[ JFR[ ZFR[ ZFZ[",
    b"G]KFK[ KFY[ YFY[",
    b"G]PFNGLIKKJNJSKVLXNZP[T[VZXXYVZSZNYKXIVGTFPF",
    b"G\\KFK[ KFTFWGXHYJYMXOWPTQKQ",
    b"G]PFNGLIKKJNJSKVLXNZP[T[VZXXYVZSZNYKXIVGTFPF SWY]",
    b"G\\KFK[ KFTFWGXHYJYLXNWOTPKP RPY[",
    b"H\\YIWGTFPFMGKIKKLMMNOOUQWRXSYUYXWZT[P[MZKX",
    b"JZRFR[ KFYF",
    b"G]KFKULXNZQ[S[VZXXYUYF",
    b"I[JFR[ ZFR[",
    b"F^HFM[ RFM[ RFW[ \\FW[",
    b"H\\KFY[ YFK[",
    b"I[JFRPR[ ZFRP",
    b"H\\YFK[ KFYF K[Y[",
    b"KYOBOb OBVB ObVb",
    b"G]IL[b",
    b"KYUBUb NBUB NbUb",
    b"G]JTROZT JTRPZT",
    b"I[J[Z[",
    b"LXPFUL PFOGUL",
    b"I\\XMX[ XPVNTMQMONMPLSLUMXOZQ[T[VZXX",
    b"H[LFL[ LPNNPMSMUNWPXSXUWXUZS[P[NZLX",
    b"I[XPVNTMQMONMPLSLUMXOZQ[T[VZXX",
    b"I\\XFX[ XPVNTMQMONMPLSLUMXOZQ[T[VZXX",
    b"I[LSXSXQWOVNTMQMONMPLSLUMXOZQ[T[VZXX",
    b"MYWFUFSGRJR[ OMVM",
    b"I\\XMX]W`VaTbQbOa XPVNTMQMONMPLSLUMXOZQ[T[VZXX",
    b"I\\MFM[ MQPNRMUMWNXQX[",
    b"NVQFRGSFREQF RMR[",
    b"MWRFSGTFSERF SMS^RaPbNb",
    b"IZMFM[ WMMW QSX[",
    b"NVRFR[",
    b"CaGMG[ GQJNLMOMQNRQR[ RQUNWMZM\\N]Q][",
    b"I\\MMM[ MQPNRMUMWNXQX[",
    b"I\\QMONMPLSLUMXOZQ[T[VZXXYUYSXPVNTMQM",
    b"H[LMLb LPNNPMSMUNWPXSXUWXUZS[P[NZLX",
    b"I\\XMXb XPVNTMQMONMPLSLUMXOZQ[T[VZXX",
    b"KXOMO[ OSPPRNTMWM",
    b"J[XPWNTMQMNNMPNRPSUTWUXWXXWZT[Q[NZMX",
    b"MYRFRWSZU[W[ OMVM",
    b"I\\MMMWNZP[S[UZXW XMX[",
    b"JZLMR[ XMR[",
    b"G]JMN[ RMN[ RMV[ ZMV[",
    b"J[MMX[ XMM[",
    b"JZLMR[ XMR[P_NaLbKb",
    b"J[XMM[ MMXM M[X[",
    b"KYTBQEPHPJQMSOSPORSTSUQWPZP\\Q_Tb",
    b"NVRBRb",
    b"KYPBSETHTJSMQOQPURQTQUSWTZT\\S_Pb",
    b"F^IUISJPLONOPPTSVTXTZS[Q ISJQLPNPPQTTVUXUZT[Q[O",
];

export! {
    fn dai_contour_put_text(img: *const DaiImage, text: *const u8, len: i32, x: i32, y: i32, color: *const f64) {
        if !(0..=65536).contains(&len) || x.unsigned_abs() >= 1 << 20 || y.unsigned_abs() >= 1 << 20 {
            return Err(Error::Arg);
        }
        let (text, color, elem) = (values(text, len as usize)?, array::<f64, 4>(color)?, elem(img)? as u8);
        let t = Text { text, org: [x as i64, y as i64] };
        match (elem, channels(img)?) {
            (e, 1) if e == Elem::U8 as u8 => t.draw::<u8, 1>(img, color),
            (e, 3) if e == Elem::U8 as u8 => t.draw::<u8, 3>(img, color),
            (e, 1) if e == Elem::U16 as u8 => t.draw::<u16, 1>(img, color),
            (e, 3) if e == Elem::U16 as u8 => t.draw::<u16, 3>(img, color),
            (e, 1) if e == Elem::F16 as u8 => t.draw::<F16, 1>(img, color),
            (e, 3) if e == Elem::F16 as u8 => t.draw::<F16, 3>(img, color),
            (e, 1) if e == Elem::S32 as u8 => t.draw::<i32, 1>(img, color),
            _ => Err(Error::Type),
        }
    }
}

struct Text<'a> {
    text: &'a [u8],
    org: [i64; 2],
}

impl Text<'_> {
    fn draw<E: Pixel, const C: usize>(&self, img: *const DaiImage, color: [f64; 4]) -> Result
    where
        f64: SaturateCast<E>,
    {
        let mut d = dst::<E>(img, C)?;
        let px: [E; C] = std::array::from_fn(|i| color[i].sat());
        put_text(&mut d, self.text, self.org, &px)
    }
}

fn put_text<E: Copy, const C: usize>(img: &mut PlaneMut<E>, text: &[u8], org: [i64; 2], color: &[E; C]) -> Result {
    let coord = |b: u8| b as i64 - b'R' as i64;
    let (mut x0, y0) = (org[0], org[1] - BASE_LINE);
    for &c in text {
        let glyph = SIMPLEX[if (32..127).contains(&c) { c - 32 } else { b'?' - 32 } as usize];
        x0 -= coord(glyph[0]);
        for stroke in glyph[2..].split(|&b| b == b' ') {
            let pts: Vec<[i64; 2]> = stroke.chunks_exact(2).map(|p| [coord(p[0]) + x0, coord(p[1]) + y0]).collect();
            for s in pts.windows(2) {
                thick_line(img, s[0], s[1], color)?;
            }
            for p in pts.iter().filter(|_| pts.len() > 1) {
                for (dx, dy) in [(0, 0), (1, 0), (-1, 0), (0, 1), (0, -1)] {
                    put(img, p[0] + dx, p[1] + dy, color);
                }
            }
        }
        x0 += coord(glyph[1]);
    }
    Ok(())
}

fn thick_line<E: Copy, const C: usize>(img: &mut PlaneMut<E>, p0: [i64; 2], p1: [i64; 2], color: &[E; C]) -> Result {
    let (dx, dy) = ((p0[0] - p1[0]) as f64, (p1[1] - p0[1]) as f64);
    if (dx, dy) == (0.0, 0.0) {
        return Ok(());
    }
    let r = XY_ONE as f64 / (dx * dx + dy * dy).sqrt();
    let (ox, oy) = (cv_round(dy * r) as i64, cv_round(dx * r) as i64);
    let ([ax, ay], [bx, by]) = (p0.map(|v| v << XY_SHIFT), p1.map(|v| v << XY_SHIFT));
    fill_convex_poly(img, &[[ax + ox, ay + oy], [ax - ox, ay - oy], [bx - ox, by - oy], [bx + ox, by + oy]], color)
}

#[inline(always)]
fn put<E: Copy, const C: usize>(img: &mut PlaneMut<E>, x: i64, y: i64, color: &[E; C]) {
    if 0 <= x && x < img.width() as i64 && 0 <= y && y < img.height() as i64 {
        img.row_mut(y as usize).as_chunks_mut::<C>().0[x as usize] = *color;
    }
}

fn line2<E: Copy, const C: usize>(img: &mut PlaneMut<E>, mut p1: [i64; 2], mut p2: [i64; 2], color: &[E; C]) -> Result {
    let (w, h) = ((img.width() as i64) << XY_SHIFT, (img.height() as i64) << XY_SHIFT);
    if !clip_line(w, h, &mut p1, &mut p2)? {
        return Ok(());
    }
    let (dx, dy) = (p2[0] - p1[0], p2[1] - p1[1]);
    let (ax, ay) = (dx.abs(), dy.abs());
    let x_major = ax > ay;
    let flip = if x_major { dx < 0 } else { dy < 0 };
    if flip {
        std::mem::swap(&mut p1, &mut p2);
    }
    let (step, ecount) = if x_major {
        let dy = if dx < 0 { -dy } else { dy };
        (dy * XY_ONE / (ax | 1), (p2[0] - p1[0]) >> XY_SHIFT)
    } else {
        let dx = if dy < 0 { -dx } else { dx };
        (dx * XY_ONE / (ay | 1), (p2[1] - p1[1]) >> XY_SHIFT)
    };
    let (mut x, mut y) = (p1[0] + (XY_ONE >> 1), p1[1] + (XY_ONE >> 1));
    put(img, (p2[0] + (XY_ONE >> 1)) >> XY_SHIFT, (p2[1] + (XY_ONE >> 1)) >> XY_SHIFT, color);
    if x_major {
        x >>= XY_SHIFT;
        for _ in 0..=ecount as i32 {
            put(img, x, y >> XY_SHIFT, color);
            x += 1;
            y += step;
        }
    } else {
        y >>= XY_SHIFT;
        for _ in 0..=ecount as i32 {
            put(img, x >> XY_SHIFT, y, color);
            x += step;
            y += 1;
        }
    }
    Ok(())
}

fn fill_convex_poly<E: Copy, const C: usize>(img: &mut PlaneMut<E>, v: &[[i64; 2]; 4], color: &[E; C]) -> Result {
    let n = v.len();
    let delta = XY_ONE >> 1;
    let (w, h) = (img.width() as i64, img.height() as i64);
    let (mut xmin, mut xmax, mut ymin, mut ymax) = (v[0][0], v[0][0], v[0][1], v[0][1]);
    let mut imin = 0;
    let mut p0 = v[n - 1];
    for (i, &p) in v.iter().enumerate() {
        if p[1] < ymin {
            ymin = p[1];
            imin = i;
        }
        ymax = ymax.max(p[1]);
        xmax = xmax.max(p[0]);
        xmin = xmin.min(p[0]);
        line2(img, p0, p, color)?;
        p0 = p;
    }
    let [xmin, xmax, ymin, ymax] = [xmin, xmax, ymin, ymax].map(|v| (v + delta) >> XY_SHIFT);
    if (xmax as i32) < 0 || (ymax as i32) < 0 || (xmin as i32) as i64 >= w || (ymin as i32) as i64 >= h {
        return Ok(());
    }
    let ymax = ymax.min(h - 1) as i32;
    let mut edges = n as i64;
    let mut idx = [imin; 2];
    let di = [1, n - 1];
    let mut ye = [ymin as i32; 2];
    let mut ex = [-XY_ONE; 2];
    let mut edx = [0i64; 2];
    let mut y = ymin as i32;
    loop {
        for i in 0..2 {
            if y >= ye[i] {
                let mut idx0 = idx[i];
                let mut k = (idx0 + di[i]) % n;
                loop {
                    let more = edges > 0;
                    edges -= 1;
                    if !more {
                        break;
                    }
                    let ty = ((v[k][1] + delta) >> XY_SHIFT) as i32;
                    if ty > y {
                        let (xs, xe) = (v[idx0][0], v[k][0]);
                        let span = ty as i64 - y as i64;
                        ye[i] = ty;
                        edx[i] = ((xe - xs) * 2 + span) / (2 * span);
                        ex[i] = xs;
                        idx[i] = k;
                        break;
                    }
                    idx0 = k;
                    k = (k + di[i]) % n;
                }
            }
        }
        if edges < 0 {
            break;
        }
        if y >= 0 {
            let (left, right) = if ex[0] > ex[1] { (1, 0) } else { (0, 1) };
            let xx1 = ((ex[left] + delta) >> XY_SHIFT) as i32;
            let xx2 = ((ex[right] + delta) >> XY_SHIFT) as i32;
            hline(img, y as i64, xx1.max(0) as i64, (xx2 as i64).min(w - 1), color);
        }
        ex[0] += edx[0];
        ex[1] += edx[1];
        y += 1;
        if y > ymax {
            break;
        }
    }
    Ok(())
}
