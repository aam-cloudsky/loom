//! Three-component vectors with the operations the physics uses.
//!
//! Sums run in the order x, y, z, as NumPy computes them for 3-vectors.

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct V3(pub f64, pub f64, pub f64);

impl V3 {
    pub const ZERO: V3 = V3(0.0, 0.0, 0.0);

    pub fn from_slice(s: &[f64]) -> V3 {
        V3(s[0], s[1], s[2])
    }

    pub fn dot(self, o: V3) -> f64 {
        self.0 * o.0 + self.1 * o.1 + self.2 * o.2
    }

    pub fn norm(self) -> f64 {
        self.dot(self).sqrt()
    }

    pub fn scale(self, k: f64) -> V3 {
        V3(self.0 * k, self.1 * k, self.2 * k)
    }
}

impl std::ops::Add for V3 {
    type Output = V3;
    fn add(self, o: V3) -> V3 {
        V3(self.0 + o.0, self.1 + o.1, self.2 + o.2)
    }
}

impl std::ops::Sub for V3 {
    type Output = V3;
    fn sub(self, o: V3) -> V3 {
        V3(self.0 - o.0, self.1 - o.1, self.2 - o.2)
    }
}

impl std::ops::Div<f64> for V3 {
    type Output = V3;
    fn div(self, k: f64) -> V3 {
        V3(self.0 / k, self.1 / k, self.2 / k)
    }
}

/// `x ** y` as Python computes it for floats: the C library `pow`.
///
/// The compiler rewrites `powf(2.0)` as `x * x`, which differs from the C `pow` in the
/// last bit for rare arguments. The Python engine wrote `x ** 2` (and `** 4`), so the
/// kernel calls the same function; `black_box` keeps the exponent opaque to the compiler.
pub fn pow(x: f64, y: f64) -> f64 {
    extern "C" {
        fn pow(x: f64, y: f64) -> f64;
    }
    // SAFETY: `pow` of the C library is a pure function of two doubles.
    unsafe { pow(x, std::hint::black_box(y)) }
}
