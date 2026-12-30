// Ported from OpenCV 4.11.0 modules/core/include/opencv2/core.hpp, license: notices/opencv-derived-LICENSE

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rng {
    pub state: u64,
}

impl Rng {
    pub fn new(state: u64) -> Rng {
        Rng { state: if state == 0 { 0xffff_ffff } else { state } }
    }
    pub fn next_u32(&mut self) -> u32 {
        self.state = (self.state as u32 as u64).wrapping_mul(4_164_903_690).wrapping_add(self.state >> 32);
        self.state as u32
    }
    pub fn uniform(&mut self, end: i32) -> i32 {
        (self.next_u32() % end as u32) as i32
    }
    pub fn shuffle<T>(&mut self, v: &mut [T]) {
        for i in 0..v.len() {
            let j = self.next_u32() as usize % v.len();
            v.swap(i, j);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn known_sequence() {
        let mut r = Rng::new(0);
        assert_eq!([r.next_u32(), r.next_u32(), r.next_u32()], KNOWN_DEFAULT);
        let mut r = Rng::new(u64::MAX);
        assert_eq!([r.next_u32(), r.next_u32(), r.next_u32()], KNOWN_ALL_ONES);
        let mut v: Vec<i32> = (0..8).collect();
        Rng::new(0x1234_5678).shuffle(&mut v);
        assert_eq!(v, KNOWN_SHUFFLE);
    }

    const KNOWN_DEFAULT: [u32; 3] = [130063606, 3003295397, 3870020839];
    const KNOWN_ALL_ONES: [u32; 3] = [130063605, 3133359004, 2578348940];
    const KNOWN_SHUFFLE: [i32; 8] = [3, 0, 7, 5, 4, 6, 2, 1];
}
