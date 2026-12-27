//! Parallel iteration: rayon with the `parallel` feature, plain serial iterators otherwise.

#[cfg(feature = "parallel")]
pub use rayon::prelude::*;

#[cfg(not(feature = "parallel"))]
pub use serial::*;

#[cfg(not(feature = "parallel"))]
mod serial {
    /// Serial stand-in for rayon's slice adaptors.
    pub trait ParallelSlices<T> {
        fn par_iter(&self) -> std::slice::Iter<'_, T>;
        fn par_iter_mut(&mut self) -> std::slice::IterMut<'_, T>;
        fn par_chunks(&self, n: usize) -> std::slice::Chunks<'_, T>;
        fn par_chunks_mut(&mut self, n: usize) -> std::slice::ChunksMut<'_, T>;
    }
    impl<T> ParallelSlices<T> for [T] {
        fn par_iter(&self) -> std::slice::Iter<'_, T> {
            self.iter()
        }
        fn par_iter_mut(&mut self) -> std::slice::IterMut<'_, T> {
            self.iter_mut()
        }
        fn par_chunks(&self, n: usize) -> std::slice::Chunks<'_, T> {
            self.chunks(n)
        }
        fn par_chunks_mut(&mut self, n: usize) -> std::slice::ChunksMut<'_, T> {
            self.chunks_mut(n)
        }
    }

    pub trait IntoParallel: IntoIterator + Sized {
        fn into_par_iter(self) -> Self::IntoIter {
            self.into_iter()
        }
    }
    impl<I: IntoIterator> IntoParallel for I {}

    /// Serial stand-in for the adaptors that only rayon's iterators have.
    pub trait ParallelAdaptors: Iterator + Sized {
        fn map_init<S, R>(
            self,
            init: impl Fn() -> S,
            f: impl Fn(&mut S, Self::Item) -> R,
        ) -> impl Iterator<Item = R> {
            let mut s = init();
            self.map(move |x| f(&mut s, x))
        }
        fn for_each_init<S>(self, init: impl Fn() -> S, f: impl Fn(&mut S, Self::Item)) {
            let mut s = init();
            self.for_each(|x| f(&mut s, x));
        }
        fn flat_map_iter<U: IntoIterator>(
            self,
            f: impl Fn(Self::Item) -> U,
        ) -> impl Iterator<Item = U::Item> {
            self.flat_map(f)
        }
    }
    impl<I: Iterator> ParallelAdaptors for I {}
}
