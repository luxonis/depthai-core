// Ported from OpenCV 4.11.0 modules/imgproc/src/resize.cpp, license: notices/opencv-derived-LICENSE

mod area;
mod exact;
mod fused;
pub(crate) mod hgather;
mod linear;
mod nearest;
pub(crate) mod plan;

use plan::{PlanRef, Resizable};

use crate::abi::{dst, export, no_overlap, require, src, values, values_mut, DaiImage, Elem, Error, Result};

export! {
    fn dai_resize_plan_words(src_w: i32, src_h: i32, dst_w: i32, dst_h: i32, fx: f64, fy: f64, ox: f64, oy: f64, elem: i32, channels: i32, interp: i32,
                             words: *mut u32, dst_size: *mut i32) {
        let c = plan::Config::new(src_w, src_h, dst_w, dst_h, fx, fy, ox, oy, elem, channels, interp)?;
        let (dw, dh) = c.dst_size();
        values_mut(words, 1)?[0] = u32::try_from(c.words()).map_err(|_| Error::Size)?;
        values_mut(dst_size, 2)?.copy_from_slice(&[dw as i32, dh as i32]);
        Ok(())
    }

    fn dai_resize_plan_init(plan: *mut u32, words: u32, src_w: i32, src_h: i32, dst_w: i32, dst_h: i32, fx: f64, fy: f64, ox: f64, oy: f64, elem: i32,
                            channels: i32, interp: i32) {
        let c = plan::Config::new(src_w, src_h, dst_w, dst_h, fx, fy, ox, oy, elem, channels, interp)?;
        require(words as usize == c.words())?;
        c.init(values_mut(plan, words as usize)?);
        Ok(())
    }

    fn dai_resize_run(plan: *const u32, words: u32, src_img: *const DaiImage, dst_img: *const DaiImage) {
        let p = PlanRef::new(values(plan, words as usize)?)?;
        match p.elem() {
            Elem::U8 => run::<u8>(&p, src_img, dst_img),
            Elem::U16 => run::<u16>(&p, src_img, dst_img),
            Elem::F32 => run::<f32>(&p, src_img, dst_img),
            _ => Err(Error::Type),
        }
    }

    fn dai_resize_mask_paint(plan: *const u32, words: u32, prob: *const DaiImage, mask: *const DaiImage, unassigned: i32, value: i32) {
        let p = PlanRef::new(values(plan, words as usize)?)?;
        let s = src::<f32>(prob, 1)?;
        let mut m = dst::<u8>(mask, 1)?;
        no_overlap(&[m.byte_range()], &[s.byte_range()])?;
        let (Ok(un), Ok(val)) = (u8::try_from(unassigned), u8::try_from(value)) else { return Err(Error::Arg) };
        fused::mask_paint(&p, s, &mut m, un, val)
    }
}

fn run<T: Resizable>(p: &PlanRef, s: *const DaiImage, d: *const DaiImage) -> Result {
    let (s, mut d) = (src::<T>(s, p.channels())?, dst::<T>(d, p.channels())?);
    no_overlap(&[d.byte_range()], &[s.byte_range()])?;
    p.run_typed(s, &mut d)
}
