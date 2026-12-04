//! util/LinearInterpolator and util/PolyInterpolator, as the fin terms use them.

/// LinearInterpolator: points kept sorted and keyed the way its TreeMap<Double, Double> is (Double.compare order,
/// so a later point with the same x replaces the earlier one).
#[derive(Clone, Debug, Default)]
pub struct Linear {
    xs: Vec<f64>,
    ys: Vec<f64>,
}

impl Linear {
    pub fn new(xs: &[f64], ys: &[f64]) -> Self {
        let mut l = Self::default();
        for (&x, &y) in xs.iter().zip(ys.iter()) {
            l.add_point(x, y);
        }
        l
    }

    /// LinearInterpolator.addPoint.
    pub fn add_point(&mut self, x: f64, y: f64) {
        match self.xs.binary_search_by(|k| k.total_cmp(&x)) {
            Ok(i) => self.ys[i] = y,
            Err(i) => {
                self.xs.insert(i, x);
                self.ys.insert(i, y);
            }
        }
    }

    /// getXPoints, ascending.
    pub fn x_points(&self) -> &[f64] {
        &self.xs
    }

    /// LinearInterpolator.getValue: a key's own value, the end values outside the range, and a straight line between.
    pub fn value(&self, x: f64) -> f64 {
        let at = self.xs.binary_search_by(|k| k.total_cmp(&x));
        let i = match at {
            Ok(i) => return self.ys[i],
            Err(i) => i,
        };
        assert!(
            !self.xs.is_empty(),
            "No points added yet to the interpolator."
        );
        if x < self.xs[0] {
            return self.ys[0];
        }
        // floorKey: the largest key below x; ceilKey: the smallest above it, if any.
        let (x1, y1) = (self.xs[i - 1], self.ys[i - 1]);
        if i == self.xs.len() {
            return y1;
        }
        let (x2, y2) = (self.xs[i], self.ys[i]);
        (x - x1) / (x2 - x1) * (y2 - y1) + y1
    }
}

/// PolyInterpolator: a polynomial through values and derivatives at given points, from the inverted system.
pub struct Poly {
    count: usize,
    matrix: Vec<Vec<f64>>,
}

impl Poly {
    pub fn new(points: &[&[f64]]) -> Self {
        let count: usize = points.iter().map(|p| p.len()).sum();
        assert!(count > 0, "No interpolation points defined.");
        let mut mul = vec![1_i64; count];
        let mut matrix = vec![vec![0.0; count]; count];
        let mut row = 0;
        for (j, point) in points.iter().enumerate() {
            for &p in point.iter() {
                let mut x = 1.0;
                let mut col = count as i64 - 1 - j as i64;
                while col >= 0 {
                    matrix[row][col as usize] = x * mul[col as usize] as f64;
                    x *= p;
                    col -= 1;
                }
                row += 1;
            }
            for (i, m) in mul.iter_mut().enumerate() {
                *m *= count as i64 - i as i64 - j as i64 - 1;
            }
        }
        Self {
            count,
            matrix: inverse(matrix),
        }
    }

    /// PolyInterpolator.interpolate: the coefficients for these values, evaluated at x.
    pub fn interpolate(&self, x: f64, values: &[f64]) -> f64 {
        eval(x, &self.interpolator(values))
    }

    /// PolyInterpolator.interpolator: the polynomial's coefficients for these values, highest power first.
    pub fn interpolator(&self, values: &[f64]) -> Vec<f64> {
        assert_eq!(values.len(), self.count);
        let mut coefficients = vec![0.0; self.count];
        for (j, c) in coefficients.iter_mut().enumerate() {
            for (i, v) in values.iter().enumerate() {
                *c += self.matrix[j][i] * v;
            }
        }
        coefficients
    }
}

/// PolyInterpolator.eval: Horner-free, as the Java sums it.
pub fn eval(x: f64, coefficients: &[f64]) -> f64 {
    let mut v = 1.0;
    let mut result = 0.0;
    for c in coefficients.iter().rev() {
        result += c * v;
        v *= x;
    }
    result
}

// Indexed loops, as PolyInterpolator writes them: the pivot order is what makes the result bit-exact.
#[allow(clippy::needless_range_loop)]
fn inverse(mut matrix: Vec<Vec<f64>>) -> Vec<Vec<f64>> {
    let n = matrix.len();
    let mut x = vec![vec![0.0; n]; n];
    let mut b = vec![vec![0.0; n]; n];
    let mut index = vec![0usize; n];
    for (i, row) in b.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    gaussian(&mut matrix, &mut index);
    for i in 0..n.saturating_sub(1) {
        for j in i + 1..n {
            for k in 0..n {
                let d = matrix[index[j]][i] * b[index[i]][k];
                b[index[j]][k] -= d;
            }
        }
    }
    for i in 0..n {
        x[n - 1][i] = b[index[n - 1]][i] / matrix[index[n - 1]][n - 1];
        for j in (0..n.saturating_sub(1)).rev() {
            x[j][i] = b[index[j]][i];
            for k in j + 1..n {
                let d = matrix[index[j]][k] * x[k][i];
                x[j][i] -= d;
            }
            x[j][i] /= matrix[index[j]][j];
        }
    }
    x
}

/// Partial pivoting with scaling, as PolyInterpolator.gaussian.
#[allow(clippy::needless_range_loop)]
fn gaussian(a: &mut [Vec<f64>], index: &mut [usize]) {
    let n = index.len();
    let mut c = vec![0.0; n];
    for (i, slot) in index.iter_mut().enumerate() {
        *slot = i;
    }
    for i in 0..n {
        let mut c1: f64 = 0.0;
        for j in 0..n {
            let c0 = a[i][j].abs();
            if c0 > c1 {
                c1 = c0;
            }
        }
        c[i] = c1;
    }
    let mut k = 0;
    for j in 0..n.saturating_sub(1) {
        let mut pi1 = 0.0;
        for i in j..n {
            let mut pi0 = a[index[i]][j].abs();
            pi0 /= c[index[i]];
            if pi0 > pi1 {
                pi1 = pi0;
                k = i;
            }
        }
        index.swap(j, k);
        for i in j + 1..n {
            let pj = a[index[i]][j] / a[index[j]][j];
            a[index[i]][j] = pj;
            for l in j + 1..n {
                let d = pj * a[index[j]][l];
                a[index[i]][l] -= d;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn linear_returns_keys_clamps_ends_and_interpolates() {
        let l = Linear::new(&[2.0, 1.0, 3.0], &[20.0, 10.0, 40.0]);
        assert_eq!(l.value(2.0), 20.0);
        assert_eq!(l.value(0.0), 10.0);
        assert_eq!(l.value(9.0), 40.0);
        assert_eq!(l.value(2.5), 30.0);
        assert_eq!(l.value(f64::NAN), 40.0);
    }

    #[test]
    fn poly_meets_its_values_and_slopes() {
        // Values at 0.9 and 1.5, slopes at 0.9 and 1.5, curvature zero at 0.9: FinSetCalc's transonic bridge.
        let p = Poly::new(&[&[0.9, 1.5], &[0.9, 1.5], &[0.9]]);
        let at = |x: f64| p.interpolate(x, &[2.0, 1.0, -0.5, -0.25, 0.0]);
        assert!((at(0.9) - 2.0).abs() < 1e-12);
        assert!((at(1.5) - 1.0).abs() < 1e-12);
        let h = 1e-6;
        assert!(((at(0.9 + h) - at(0.9 - h)) / (2.0 * h) + 0.5).abs() < 1e-6);
    }
}
