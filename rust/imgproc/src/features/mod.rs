mod dot_match;
mod fast;
mod lsh;
mod orb;
mod pattern;

struct Shared<T>(*mut T);
unsafe impl<T> Sync for Shared<T> {}
